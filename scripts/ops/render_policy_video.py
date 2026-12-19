#!/usr/bin/env python3
"""Headless 50 fps multi-terrain parkour video renderer for PROOF checkpoints.

1. Runs an exact ovphysx rollout of a PROOF checkpoint across selected parkour
   terrains (e.g. gap, climb, hurdle, stairs_inv_high_straight).
2. Selects the cleanest traversal per terrain type and crops its exact local
   trimesh terrain geometry.
3. Renders each rollout at 50 fps via MuJoCo EGL using the exact Go2 URDF
   visual meshes (including the 30-deg head-mounted RealSense D435i) and tiles
   them into a 1280x720 H.264 MP4 with HUD telemetry.
"""

from __future__ import annotations

import argparse
import os
import pathlib
import sys
import xml.etree.ElementTree as ET

# Keep CPU threads bounded on high-core servers
os.environ.setdefault("OMP_NUM_THREADS", "4")
os.environ.setdefault("MKL_NUM_THREADS", "4")
os.environ.setdefault("MUJOCO_GL", "egl")


def parse_args():
    p = argparse.ArgumentParser(description="Render 2x2 parkour rollout MP4 for a PROOF checkpoint.")
    p.add_argument("--task", type=str, default="Proof-Heightmap-Parkour-PPO-Go2-Play")
    p.add_argument("--checkpoint", type=str, required=True, help="Absolute path to model_*.pt")
    p.add_argument(
        "--terrains",
        type=str,
        nargs="+",
        default=["gap", "climb", "hurdle", "stairs_inv_high_straight"],
        help="Up to 4 sub-terrain names to showcase.",
    )
    p.add_argument("--steps", type=int, default=400, help="Rollout steps at 50 Hz (400 = 8s).")
    p.add_argument("--num_envs", type=int, default=24, help="Parallel play envs to pick best per terrain.")
    p.add_argument("--level_min", type=int, default=3, help="Min terrain difficulty row (0..9).")
    p.add_argument("--level_max", type=int, default=6, help="Max terrain difficulty row (0..9).")
    p.add_argument("--ood_step", type=int, default=-1, help="Optional step (>=0) to inject full depth blackout demo.")
    p.add_argument("--output", type=str, required=True, help="Output MP4 path.")
    p.add_argument("--physics", type=str, default="ovphysx")
    p.add_argument("--device", type=str, default="cuda:0")
    p.add_argument("--seed", type=int, default=42)
    return p.parse_args()


def rpy_to_wxyz(rpy: list[float]) -> str:
    from scipy.spatial.transform import Rotation

    # URDF rpy is extrinsic XYZ (= intrinsic ZYX); scipy lowercase "xyz" is extrinsic XYZ
    xyzw = Rotation.from_euler("xyz", rpy, degrees=False).as_quat()
    return f"{xyzw[3]:.7f} {xyzw[0]:.7f} {xyzw[1]:.7f} {xyzw[2]:.7f}"


def ensure_stl_mesh(src_path: pathlib.Path, cache_dir: pathlib.Path) -> pathlib.Path:
    import trimesh

    cache_dir.mkdir(parents=True, exist_ok=True)
    dst = cache_dir / (src_path.stem + ".stl")
    if dst.exists() and dst.stat().st_size > 0:
        return dst
    loaded = trimesh.load(str(src_path), force="mesh")
    if isinstance(loaded, trimesh.Scene):
        loaded = loaded.dump(concatenate=True)
    loaded.export(str(dst))
    return dst


def build_go2_mujoco_xml(
    urdf_path: pathlib.Path,
    terrain_stl: pathlib.Path,
    mesh_cache_dir: pathlib.Path,
    xml_out_path: pathlib.Path,
) -> pathlib.Path:
    """Parse exact Go2 URDF links/joints/visuals + add 30-deg D435i & terrain STL."""
    pkg_root = urdf_path.parent.parent  # .../go2_description
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    links: dict[str, list[tuple[pathlib.Path, str, str, str]]] = {}
    mesh_assets: dict[str, pathlib.Path] = {"terrain_mesh": terrain_stl}

    def color_for(link_name: str, mesh_stem: str) -> str:
        ln = link_name.lower()
        if "realsense_camera" in ln or "d435" in mesh_stem.lower():
            return "0.18 0.55 0.90 1"
        if "mount" in ln or "rack" in mesh_stem.lower():
            return "0.18 0.20 0.24 1"
        if "foot" in ln:
            return "0.12 0.12 0.14 1"
        if "calf" in ln:
            return "0.22 0.24 0.28 1"
        if "thigh" in ln:
            return "0.82 0.84 0.88 1"
        if "hip" in ln:
            return "0.30 0.33 0.38 1"
        return "0.86 0.88 0.91 1"

    for link_el in root.findall("link"):
        lname = link_el.attrib["name"]
        visuals = []
        for vis in link_el.findall("visual"):
            geom = vis.find("geometry")
            if geom is None:
                continue
            mesh_el = geom.find("mesh")
            if mesh_el is None:
                continue
            fn = mesh_el.attrib["filename"]
            if fn.startswith("package://go2_description/"):
                rel = fn[len("package://go2_description/") :]
                src = pkg_root / rel
            else:
                src = urdf_path.parent / fn
            if not src.exists():
                continue
            stl = ensure_stl_mesh(src, mesh_cache_dir)
            mname = f"m_{stl.stem}"
            mesh_assets[mname] = stl
            org = vis.find("origin")
            xyz = org.attrib.get("xyz", "0 0 0") if org is not None else "0 0 0"
            rpy = [float(x) for x in (org.attrib.get("rpy", "0 0 0") if org is not None else "0 0 0").split()]
            visuals.append((stl, mname, xyz, rpy_to_wxyz(rpy)))
        links[lname] = visuals

    # Explicitly include RealSense D435i visual on realsense_camera_link (commented out in URDF)
    d435_src = pkg_root / "meshes" / "realsense_d435i.stl"
    if d435_src.exists() and "realsense_camera_link" in links and not links["realsense_camera_link"]:
        stl = ensure_stl_mesh(d435_src, mesh_cache_dir)
        mesh_assets["m_realsense_d435i"] = stl
        links["realsense_camera_link"] = [(stl, "m_realsense_d435i", "0 0 0", rpy_to_wxyz([1.570796327, 0.0, 1.570796327]))]

    children_of: dict[str, list[dict]] = {}
    for j_el in root.findall("joint"):
        jname = j_el.attrib["name"]
        jtype = j_el.attrib["type"]
        parent = j_el.find("parent").attrib["link"]
        child = j_el.find("child").attrib["link"]
        org = j_el.find("origin")
        xyz = org.attrib.get("xyz", "0 0 0") if org is not None else "0 0 0"
        rpy = [float(x) for x in (org.attrib.get("rpy", "0 0 0") if org is not None else "0 0 0").split()]
        axis_el = j_el.find("axis")
        axis = axis_el.attrib.get("xyz", "0 0 1") if axis_el is not None else "0 0 1"
        children_of.setdefault(parent, []).append(
            {"name": jname, "type": jtype, "child": child, "xyz": xyz, "quat": rpy_to_wxyz(rpy), "axis": axis}
        )

    lines = [
        '<mujoco model="go2_proof_viz">',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <visual>',
        '    <headlight diffuse="0.55 0.55 0.58" ambient="0.32 0.33 0.36" specular="0.15 0.15 0.15"/>',
        '    <rgba haze="0.12 0.16 0.22 1"/>',
        '    <global offwidth="1280" offheight="720"/>',
        '  </visual>',
        '  <asset>',
        '    <texture type="skybox" builtin="gradient" rgb1="0.84 0.90 0.96" rgb2="0.48 0.62 0.78" width="512" height="512"/>',
        '    <texture name="grid_tex" type="2d" builtin="checker" rgb1="0.78 0.76 0.72" rgb2="0.69 0.67 0.63" width="256" height="256" mark="edge" markrgb="0.55 0.55 0.58"/>',
        '    <material name="terrain_mat" texture="grid_tex" texrepeat="1 1" texuniform="true" reflectance="0.06" specular="0.12" shininess="0.25"/>',
    ]
    for mname, mpath in sorted(mesh_assets.items()):
        lines.append(f'    <mesh name="{mname}" file="{mpath}"/>')
    lines.append("  </asset>")
    lines.append("  <worldbody>")
    lines.append('    <light pos="0 0 8" dir="0.25 0.35 -1" diffuse="0.85 0.85 0.82" specular="0.25 0.25 0.25" directional="true" castshadow="true"/>')
    lines.append('    <light pos="0 0 6" dir="-0.4 -0.2 -1" diffuse="0.35 0.38 0.45" directional="true" castshadow="false"/>')
    lines.append('    <geom name="terrain_geom" type="mesh" mesh="terrain_mesh" material="terrain_mat" contype="0" conaffinity="0"/>')

    def emit_body(link_name: str, pos: str, quat: str, joint_spec: dict | None, indent: int):
        sp = " " * indent
        lines.append(f'{sp}<body name="{link_name}" pos="{pos}" quat="{quat}">')
        lines.append(f'{sp}  <inertial pos="0 0 0" mass="0.1" diaginertia="0.001 0.001 0.001"/>')
        if joint_spec is None:
            lines.append(f'{sp}  <freejoint name="root_free"/>')
        elif joint_spec["type"] == "revolute":
            lines.append(f'{sp}  <joint name="{joint_spec["name"]}" type="hinge" axis="{joint_spec["axis"]}"/>')
        for idx, (stl, mname, vxyz, vquat) in enumerate(links.get(link_name, [])):
            rgba = color_for(link_name, stl.stem)
            lines.append(
                f'{sp}  <geom name="{link_name}_v{idx}" type="mesh" mesh="{mname}" '
                f'pos="{vxyz}" quat="{vquat}" rgba="{rgba}" contype="0" conaffinity="0"/>'
            )
        if "foot" in link_name.lower() and not links.get(link_name):
            lines.append(f'{sp}  <geom name="{link_name}_sph" type="sphere" size="0.022" rgba="0.12 0.12 0.14 1" contype="0" conaffinity="0"/>')
        for ch in children_of.get(link_name, []):
            emit_body(ch["child"], ch["xyz"], ch["quat"], ch, indent + 2)
        lines.append(f"{sp}</body>")

    emit_body("base", "0 0 0.4", "1 0 0 0", None, 4)
    lines.append("  </worldbody>")
    lines.append("</mujoco>")
    xml_out_path.write_text("\n".join(lines), encoding="utf-8")
    return xml_out_path


def crop_terrain_mesh(full_mesh, traj_xyz, margin: float = 3.5):
    import numpy as np

    verts = full_mesh.vertices
    faces = full_mesh.faces
    xmin, ymin = traj_xyz[:, 0].min() - margin, traj_xyz[:, 1].min() - margin
    xmax, ymax = traj_xyz[:, 0].max() + margin, traj_xyz[:, 1].max() + margin
    f_verts = verts[faces]  # (F, 3, 3)
    in_x = (f_verts[:, :, 0] >= xmin) & (f_verts[:, :, 0] <= xmax)
    in_y = (f_verts[:, :, 1] >= ymin) & (f_verts[:, :, 1] <= ymax)
    keep = np.any(in_x & in_y, axis=1)
    sub = full_mesh.submesh([np.nonzero(keep)[0]], append=True)
    return sub


def main():
    args = parse_args()
    # Clear CLI args before Hydra's resolve_task_config inspects sys.argv
    sys.argv = [sys.argv[0]]

    # Run ovphysx rollout first
    import numpy as np
    import torch

    from isaaclab.app import add_launcher_args, launch_simulation
    from isaaclab_tasks.utils.hydra import resolve_task_config
    from locolab.utils.mdp_backend import apply_mdp_backend, make_mdp_env, wrap_z_rl_env
    from z_rl.runners import DistillationRunner, OnPolicyRunner
    import proof_parkour.tasks  # noqa: F401

    # Build minimal launcher Namespace
    lparser = argparse.ArgumentParser()
    add_launcher_args(lparser)
    launch_args, _ = lparser.parse_known_args(["--physics", args.physics, "--device", args.device])

    env_cfg, agent_cfg = resolve_task_config(args.task, "z_rl_cfg_entry_point")
    env_cfg = apply_mdp_backend(env_cfg, "torch")
    from locolab.utils.physics import LocomotionPhysicsCfg

    _preset = LocomotionPhysicsCfg()
    if hasattr(_preset, args.physics):
        env_cfg.sim.physics = getattr(_preset, args.physics).replace(gpu_max_rigid_patch_count=10 * 2**15)
    env_cfg.seed = args.seed
    env_cfg.sim.device = args.device
    env_cfg.scene.num_envs = args.num_envs

    # Configure terrain generator to showcase the requested parkour terrains cleanly
    gen = env_cfg.scene.terrain.terrain_generator
    selected = [t for t in args.terrains if t in gen.sub_terrains]
    if not selected:
        raise ValueError(f"None of {args.terrains} found in {list(gen.sub_terrains.keys())}")
    selected = selected[:4]
    gen.sub_terrains = {k: gen.sub_terrains[k] for k in selected}
    for k in selected:
        gen.sub_terrains[k].proportion = 1.0 / len(selected)
    gen.num_rows = 10
    gen.num_cols = max(len(selected), 4)
    env_cfg.scene.terrain.max_init_terrain_level = args.level_max
    env_cfg.scene.terrain.retain_mesh = True
    # Turn off debug vis markers for headless speed
    env_cfg.scene.height_scanner.debug_vis = False
    if hasattr(env_cfg.scene, "depth_camera") and env_cfg.scene.depth_camera is not None:
        env_cfg.scene.depth_camera.debug_vis = False
        np_cfg = getattr(env_cfg.scene.depth_camera, "noise_pipeline", None)
        if isinstance(np_cfg, dict) and "depth_corruption" in np_cfg:
            np_cfg["depth_corruption"].enabled = False
    if hasattr(env_cfg.events, "enable_depth_dropout_on_non_parkour"):
        env_cfg.events.enable_depth_dropout_on_non_parkour = None
    if hasattr(env_cfg.scene, "feet_volume_points") and env_cfg.scene.feet_volume_points is not None:
        env_cfg.scene.feet_volume_points.debug_vis = False
    if hasattr(env_cfg.scene.terrain, "virtual_obstacles") and env_cfg.scene.terrain.virtual_obstacles:
        for vo in env_cfg.scene.terrain.virtual_obstacles.values():
            vo.debug_vis = False
    # Disable random velocity pushes so showcase reflects nominal parkour skill
    if hasattr(env_cfg.events, "push_robot_by_setting_velocity"):
        env_cfg.events.push_robot_by_setting_velocity = None

    is_student = False
    with launch_simulation(env_cfg, launch_args):
        env = make_mdp_env(args.task, env_cfg, "torch")
        env = wrap_z_rl_env(env, clip_actions=agent_cfg.clip_actions)

        if agent_cfg.class_name == "OnPolicyRunner":
            runner = OnPolicyRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
        else:
            runner = DistillationRunner(env, agent_cfg.to_dict(), log_dir=None, device=agent_cfg.device)
            is_student = True
        runner.load(args.checkpoint)
        policy = runner.get_inference_policy(device=env.unwrapped.device)
        student_ctx_mod = None
        if is_student:
            cand = policy if hasattr(policy, "forward_with_context") else getattr(runner.alg, "student", None)
            if cand is not None and hasattr(cand, "forward_with_context"):
                student_ctx_mod = cand
                student_ctx_mod.eval()

        # Assign envs evenly across selected terrains & mid-high levels (level_min..level_max)
        terrain = env.unwrapped.scene.terrain
        num_envs = env.unwrapped.num_envs
        env_cols = torch.arange(num_envs, device=env.unwrapped.device) % len(selected)
        levels = torch.linspace(args.level_min, args.level_max, steps=max(num_envs // len(selected), 1), device=env.unwrapped.device).round().long()
        env_levels = levels[torch.arange(num_envs, device=env.unwrapped.device) // len(selected)]
        terrain.terrain_types[:] = env_cols
        terrain.terrain_levels[:] = env_levels
        terrain.env_origins[:] = terrain.terrain_origins[terrain.terrain_levels, terrain.terrain_types]

        # Force reset so robots spawn cleanly at assigned origins & levels
        env.unwrapped.reset()
        terrain.terrain_types[:] = env_cols
        terrain.terrain_levels[:] = env_levels
        terrain.env_origins[:] = terrain.terrain_origins[terrain.terrain_levels, terrain.terrain_types]
        env.unwrapped.reset()
        if student_ctx_mod is not None:
            student_ctx_mod.reset()
        else:
            policy.reset()
        obs = env.get_observations()

        robot = env.unwrapped.scene["robot"]
        joint_names = list(robot.joint_names)
        cmd_mgr = env.unwrapped.command_manager

        root_pos_hist = np.zeros((args.steps, num_envs, 3), dtype=np.float32)
        root_quat_hist = np.zeros((args.steps, num_envs, 4), dtype=np.float32)
        joint_pos_hist = np.zeros((args.steps, num_envs, len(joint_names)), dtype=np.float32)
        vel_x_hist = np.zeros((args.steps, num_envs), dtype=np.float32)
        cmd_x_hist = np.zeros((args.steps, num_envs), dtype=np.float32)
        has_depth = "depth_image" in obs
        def _latest_depth_2d(dt):
            d = dt[:, -1]
            if d.ndim == 4 and d.shape[-1] == 1:
                d = d.squeeze(-1)
            elif d.ndim == 4 and d.shape[1] == 1:
                d = d.squeeze(1)
            return d

        depth_shape = tuple(_latest_depth_2d(obs["depth_image"]).shape[-2:]) if has_depth else (23, 44)
        depth_hist = np.zeros((args.steps, num_envs, depth_shape[0], depth_shape[1]), dtype=np.float32) if has_depth else None
        gate_hist = np.ones((args.steps, num_envs), dtype=np.float32) if student_ctx_mod is not None else None
        raw_gate_hist = np.ones((args.steps, num_envs), dtype=np.float32) if student_ctx_mod is not None else None
        std_hist = np.zeros((args.steps, num_envs), dtype=np.float32) if student_ctx_mod is not None else None
        first_fail_step = np.full(num_envs, args.steps, dtype=np.int32)
        done_hist = np.zeros((args.steps, num_envs), dtype=bool)

        with torch.no_grad():
            for t in range(args.steps):
                if has_depth and args.ood_step >= 0 and t >= args.ood_step:
                    obs = obs.clone()
                    obs["depth_image"] = torch.zeros_like(obs["depth_image"])

                root_pos_hist[t] = robot.data.root_pos_w.torch.detach().cpu().numpy()
                root_quat_hist[t] = robot.data.root_quat_w.torch.detach().cpu().numpy()  # xyzw
                joint_pos_hist[t] = robot.data.joint_pos.torch.detach().cpu().numpy()
                vel_x_hist[t] = robot.data.root_lin_vel_b.torch[:, 0].detach().cpu().numpy()
                cmd_x_hist[t] = cmd_mgr.get_command("base_velocity")[:, 0].detach().cpu().numpy()
                if has_depth:
                    depth_hist[t] = _latest_depth_2d(obs["depth_image"]).detach().cpu().numpy()

                if student_ctx_mod is not None:
                    actions, ctx = student_ctx_mod.forward_with_context(obs)
                    gate_hist[t] = ctx["gate"].reshape(-1).detach().cpu().numpy()
                    raw_gate_hist[t] = ctx["raw_gate"].reshape(-1).detach().cpu().numpy()
                    std_hist[t] = torch.exp(0.5 * ctx["log_var"]).mean(dim=-1).detach().cpu().numpy()
                else:
                    actions = policy(obs)

                obs, _, dones, _ = env.step(actions)
                dones_np = dones.detach().cpu().numpy().astype(bool)
                done_hist[t] = dones_np
                # Record first failure step (ignore timeout / out-of-bounds which are successes)
                term_mgr = env.unwrapped.termination_manager
                bad = np.zeros(num_envs, dtype=bool)
                for bname in ("illegal_contact", "bad_orientation"):
                    if bname in term_mgr.active_terms:
                        bad |= term_mgr.get_term(bname).detach().cpu().numpy().astype(bool)
                newly_failed = bad & (first_fail_step == args.steps)
                first_fail_step[newly_failed] = t
                if student_ctx_mod is not None:
                    student_ctx_mod.reset(dones)
                else:
                    policy.reset(dones)

        full_mesh = terrain.terrain_mesh.copy()
        env_types_np = env_cols.cpu().numpy()
        env_levels_np = env_levels.cpu().numpy()
        env.close()

    # Pick the best env per terrain: maximize survival duration then forward distance
    chosen = []
    for col_idx, tname in enumerate(selected):
        cands = [i for i in range(num_envs) if env_types_np[i] == col_idx]
        best_i = None
        best_score = (-1, -1.0)
        for i in cands:
            end_t = int(first_fail_step[i])
            # Also clip right before any reset jump so trajectory is continuous
            resets = np.nonzero(done_hist[:end_t, i])[0]
            cont_end = int(resets[0]) if len(resets) > 0 else end_t
            dist = float(np.linalg.norm(root_pos_hist[max(cont_end - 1, 0), i, :2] - root_pos_hist[0, i, :2]))
            score = (cont_end >= int(args.steps * 0.75), cont_end * 0.02 + dist + 0.15 * float(env_levels_np[i]))
            if score > best_score:
                best_score = score
                best_i = i
        chosen.append((tname, best_i, int(env_levels_np[best_i]), int(first_fail_step[best_i])))
        print(
            f"[PICK] terrain={tname:25s} env={best_i:2d} level={env_levels_np[best_i]} "
            f"surv_steps={first_fail_step[best_i]}/{args.steps} "
            f"dist={np.linalg.norm(root_pos_hist[min(first_fail_step[best_i]-1, args.steps-1), best_i, :2] - root_pos_hist[0, best_i, :2]):.2f}m"
        )

    # Render each chosen trajectory in MuJoCo EGL (640x360 per tile -> 1280x720 grid)
    import cv2
    import imageio.v2 as imageio
    import mujoco

    tmp_dir = pathlib.Path(os.environ.get("TMPDIR", "/tmp")) / "proof_video_render"
    mesh_cache_dir = tmp_dir / "go2_stl"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    urdf_path = (
        pathlib.Path(__file__).resolve().parents[2]
        / "source/proof_parkour/proof_parkour/assets/robots/unitree/Go2/urdf/go2_description/urdf/"
        "go2_description_with_camera_30_bottom_collision_iit_inertia.urdf"
    )

    tile_w, tile_h = 640, 360
    tiles_frames: list[list[np.ndarray]] = []
    ckpt_label = pathlib.Path(args.checkpoint).name
    pretty_names = {
        "gap": "GAP LEAP",
        "climb": "HIGH PLATFORM CLIMB",
        "hurdle": "HURDLE JUMP",
        "stairs_inv_high_straight": "HIGH STAIRS",
        "stairs_30_straight": "UP STAIRS 30 DEG",
        "stairs_30_inv_straight": "DOWN STAIRS 30 DEG",
        "stairs_30": "PYRAMID STAIRS 30",
        "stairs_30_inv": "INV PYRAMID STAIRS",
        "slope": "STEEP SLOPE",
        "slope_inv": "DOWN SLOPE",
        "discrete": "ROUGH DISCRETE BLOCKS",
    }

    for tname, env_idx, lvl, surv in chosen:
        traj_pos = root_pos_hist[:, env_idx, :]
        traj_quat = root_quat_hist[:, env_idx, :]
        traj_jpos = joint_pos_hist[:, env_idx, :]
        # Crop local terrain mesh around this robot's trajectory
        sub_mesh = crop_terrain_mesh(full_mesh, traj_pos, margin=4.0)
        terr_stl = tmp_dir / f"terrain_{tname}.stl"
        sub_mesh.export(str(terr_stl))
        xml_path = build_go2_mujoco_xml(urdf_path, terr_stl, mesh_cache_dir, tmp_dir / f"scene_{tname}.xml")

        model = mujoco.MjModel.from_xml_path(str(xml_path))
        data = mujoco.MjData(model)
        renderer = mujoco.Renderer(model, height=tile_h, width=tile_w)
        cam = mujoco.MjvCamera()
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.distance = 2.35
        cam.elevation = -22.0
        cam.azimuth = 128.0

        # Precompute joint name -> qpos address mapping
        j_qadr = []
        for jn in joint_names:
            jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jn)
            if jid < 0:
                raise RuntimeError(f"Joint {jn} not found in generated MuJoCo XML")
            j_qadr.append(int(model.jnt_qposadr[jid]))

        smooth_look = traj_pos[0].copy()
        frames = []
        for t in range(args.steps):
            # Snap camera smoothly (and immediately if env reset)
            if t > 0 and done_hist[t - 1, env_idx]:
                smooth_look = traj_pos[t].copy()
            else:
                smooth_look = 0.85 * smooth_look + 0.15 * traj_pos[t]

            data.qpos[0:3] = traj_pos[t]
            q = traj_quat[t]  # xyzw -> wxyz
            data.qpos[3:7] = [q[3], q[0], q[1], q[2]]
            for src_i, qadr in enumerate(j_qadr):
                data.qpos[qadr] = traj_jpos[t, src_i]
            mujoco.mj_forward(model, data)

            cam.lookat[:] = [smooth_look[0] + 0.25, smooth_look[1], smooth_look[2] + 0.05]
            renderer.update_scene(data, camera=cam)
            rgb = renderer.render()

            # Add clean semi-transparent HUD bar
            img = rgb.copy()
            overlay = img.copy()
            cv2.rectangle(overlay, (0, 0), (tile_w, 34), (16, 20, 28), -1)
            cv2.addWeighted(overlay, 0.72, img, 0.28, 0, img)
            label = pretty_names.get(tname, tname.upper())
            hud = (
                f"{label} (Lv.{lvl})  |  v={vel_x_hist[t, env_idx]:+.2f}/{cmd_x_hist[t, env_idx]:.2f} m/s  "
                f"z={traj_pos[t, 2]:.2f}m  t={t * 0.02:4.1f}s"
            )
            cv2.putText(img, hud, (10, 23), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (240, 245, 255), 1, cv2.LINE_AA)

            # Live 30-deg D435i depth camera inset (bottom-right) + PROOF Gate pill (bottom-left)
            if depth_hist is not None:
                pip_w, pip_h = 176, 92
                x1, y1 = tile_w - pip_w - 10, tile_h - pip_h - 10
                is_blackout = args.ood_step >= 0 and t >= args.ood_step
                cv2.rectangle(img, (x1 - 2, y1 - 18), (x1 + pip_w + 2, y1 + pip_h + 2), (16, 20, 28), -1)
                if is_blackout:
                    img[y1 : y1 + pip_h, x1 : x1 + pip_w] = (14, 14, 18)
                    cv2.rectangle(img, (x1 - 1, y1 - 1), (x1 + pip_w, y1 + pip_h), (210, 60, 60), 2)
                    cv2.putText(img, "NO VISION", (x1 + 42, y1 + 42), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 80, 80), 1, cv2.LINE_AA)
                    cv2.putText(img, "DEPTH = 0.0", (x1 + 40, y1 + 66), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (190, 195, 205), 1, cv2.LINE_AA)
                    pip_hdr = "D435i OCCLUDED (0.0)"
                    pip_hdr_col = (240, 120, 120)
                else:
                    d_frame = np.clip(depth_hist[t, env_idx], 0.0, 1.0)
                    # Invert so near obstacles glow warm (red/yellow) and far space is cool blue
                    d_u8 = np.uint8(np.round((1.0 - d_frame) * 255.0))
                    d_bgr = cv2.applyColorMap(d_u8, cv2.COLORMAP_TURBO)
                    d_rgb = cv2.cvtColor(d_bgr, cv2.COLOR_BGR2RGB)
                    d_up = cv2.resize(d_rgb, (pip_w, pip_h), interpolation=cv2.INTER_NEAREST)
                    img[y1 : y1 + pip_h, x1 : x1 + pip_w] = d_up
                    cv2.rectangle(img, (x1 - 1, y1 - 1), (x1 + pip_w, y1 + pip_h), (180, 210, 245), 1)
                    pip_hdr = "D435i 30deg (44x23)"
                    pip_hdr_col = (220, 235, 255)
                cv2.putText(
                    img,
                    pip_hdr,
                    (x1 + 4, y1 - 5),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.38,
                    pip_hdr_col,
                    1,
                    cv2.LINE_AA,
                )

            if gate_hist is not None:
                g_open = gate_hist[t, env_idx] >= 0.5
                rg = raw_gate_hist[t, env_idx]
                sd = std_hist[t, env_idx]
                pill_bg = (22, 118, 64) if g_open else (175, 42, 42)
                pill_txt = (
                    f"VISION GATE: OPEN ({rg:.2f}) | std={sd:.3f}"
                    if g_open
                    else f"OOD FALLBACK: CLOSED ({rg:.2f}) | std={sd:.3f}"
                )
                ov2 = img.copy()
                cv2.rectangle(ov2, (8, tile_h - 32), (325, tile_h - 8), pill_bg, -1)
                cv2.addWeighted(ov2, 0.80, img, 0.20, 0, img)
                cv2.putText(img, pill_txt, (14, tile_h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (250, 252, 255), 1, cv2.LINE_AA)

            frames.append(img)

        renderer.close()
        tiles_frames.append(frames)

    # Pad to 4 tiles if fewer than 4 terrains selected
    while len(tiles_frames) < 4:
        tiles_frames.append([np.zeros((tile_h, tile_w, 3), dtype=np.uint8) for _ in range(args.steps)])

    out_path = pathlib.Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    writer = imageio.get_writer(
        str(out_path),
        fps=50,
        codec="libx264",
        quality=7,
        pixelformat="yuv420p",
        macro_block_size=16,
        ffmpeg_params=["-threads", "4", "-preset", "fast", "-movflags", "+faststart"],
    )
    banner_h = 32
    for t in range(args.steps):
        top = np.concatenate([tiles_frames[0][t], tiles_frames[1][t]], axis=1)
        bot = np.concatenate([tiles_frames[2][t], tiles_frames[3][t]], axis=1)
        grid = np.concatenate([top, bot], axis=0)
        banner = np.full((banner_h, grid.shape[1], 3), (12, 16, 24), dtype=np.uint8)
        role_label = "RSSM Vision Student" if is_student and "rssm" in args.task.lower() else ("Vision Student" if is_student else "Teacher")
        if args.ood_step == 0:
            mode_label = "100% BLIND FALLBACK (No Vision / Depth=0)"
        elif args.ood_step > 0:
            mode_label = f"OOD Blackout @ t={args.ood_step * 0.02:.1f}s"
        else:
            mode_label = "30-deg Head D435i"
        title = f"PROOF Go2 {role_label} ({ckpt_label}) | {mode_label} | ovphysx 50Hz"
        cv2.putText(banner, title, (14, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (235, 242, 255), 1, cv2.LINE_AA)
        frame = np.concatenate([banner, grid], axis=0)
        # Ensure height divisible by 16 for clean H.264
        pad_h = (16 - (frame.shape[0] % 16)) % 16
        if pad_h:
            frame = np.pad(frame, ((0, pad_h), (0, 0), (0, 0)), mode="constant")
        writer.append_data(frame)
    writer.close()
    print(f"[DONE] Saved parkour video to {out_path} ({out_path.stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
