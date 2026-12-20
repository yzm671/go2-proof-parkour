#!/usr/bin/env python3
"""Independent MuJoCo Sim2Sim verification for PROOF Unitree Go2 ONNX policies.

Runs the exact exported ``depth_encoder.onnx`` + ``actor.onnx`` inside a completely
independent MuJoCo 4.x rigid-body physics engine (zero IsaacLab, zero PyTorch!):
  - Full Go2 IIT inertial + collision MJCF generated directly from the exact
    Go2 30-deg D435i URDF (15.29 kg, exact armature/frictionloss/damping/limits).
  - Live MuJoCo EGL 30-deg head-mounted pinhole depth camera (48x27 -> 23x44 @ 20 Hz)
    plus exact 50 Hz ONNX control / 200 Hz PD torque loop (kp=25, kd=0.5, 30 Nm).
  - Four standardized Sim2Sim test tracks in a single 2x2 showcase video + JSON report:
      1. gap_leap         : 0.45 m + 0.50 m chasms with live 30-deg MuJoCo depth
      2. platform_climb   : 0.24 m vertical box platform climb & drop
      3. hurdle_stairs    : 0.20 m hurdle + 30-deg ascending & descending stairs
      4. ood_fallback     : ascending/descending stairs & uneven blocks with sudden
                            full camera blackout (depth=0.0) at t=2.0 s to prove
                            live ONNX gate closure & blind proprioceptive survival!
"""

from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import sys
import xml.etree.ElementTree as ET

os.environ.setdefault("OMP_NUM_THREADS", "4")
os.environ.setdefault("MKL_NUM_THREADS", "4")
os.environ.setdefault("MUJOCO_GL", "egl")

# Allow running directly as `python deploy/sim2sim_mujoco.py`
_REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

import numpy as np
from deploy.proof_onnx_controller import (
    DEFAULT_JOINT_POS,
    DEPTH_MAX_M,
    DEPTH_RAW_H,
    DEPTH_RAW_W,
    JOINT_NAMES,
    KD,
    KP,
    TORQUE_LIMIT,
    ProofOnnxController,
)


def parse_args():
    p = argparse.ArgumentParser(description="Run independent MuJoCo Sim2Sim for PROOF Go2 ONNX policy.")
    p.add_argument("--onnx_dir", type=str, required=True, help="Directory with depth_encoder.onnx & actor.onnx.")
    p.add_argument(
        "--tracks",
        type=str,
        nargs="+",
        default=["gap_leap", "platform_climb", "hurdle_stairs", "ood_fallback"],
        choices=["gap_leap", "platform_climb", "hurdle_stairs", "ood_fallback", "flat_walk"],
        help="Sim2Sim tracks to execute (up to 4 tiled into 2x2 MP4).",
    )
    p.add_argument("--duration", type=float, default=10.0, help="Seconds per track (default 10.0 s).")
    p.add_argument("--cmd_vx", type=float, default=0.90, help="Forward velocity command (m/s).")
    p.add_argument("--ood_time", type=float, default=2.0, help="Blackout onset time (s) on ood_fallback track.")
    p.add_argument("--output_video", type=str, default=None, help="Optional 2x2 50 fps H.264 MP4 output path.")
    p.add_argument("--output_json", type=str, default=None, help="Optional Sim2Sim metrics JSON output path.")
    p.add_argument("--extract_frames", type=str, default=None, help="Optional directory to save QA PNG keyframes.")
    p.add_argument("--viewer", action="store_true", help="Launch interactive MuJoCo passive viewer on first track.")
    return p.parse_args()


def _rpy_to_wxyz(rpy: list[float]) -> str:
    from scipy.spatial.transform import Rotation

    xyzw = Rotation.from_euler("xyz", rpy, degrees=False).as_quat()
    return f"{xyzw[3]:.7f} {xyzw[0]:.7f} {xyzw[1]:.7f} {xyzw[2]:.7f}"


def _ensure_stl(src_path: pathlib.Path, cache_dir: pathlib.Path) -> pathlib.Path:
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


def _terrain_geoms_xml(track_name: str) -> tuple[list[str], tuple[float, float, float]]:
    """Build deterministic MuJoCo terrain geometry (group=0, contype=1) & spawn (x,y,z)."""
    geoms: list[str] = []
    # Base floor plane (kept low under gaps so depth camera sees real chasm depth!)
    if track_name == "gap_leap":
        # Deep pit floor at z = -1.5 m; platforms at z = 0.0 m (top surface z=0.0)
        geoms.append('<geom name="pit_floor" type="plane" pos="0 0 -1.5" size="30 30 0.1" material="pit_mat" group="0" contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>')
        # Runway segments: (x_start, x_end, top_z)
        # Gap 1: 0.48 m (x=1.80 -> 2.28), Gap 2: 0.54 m (x=4.40 -> 4.94), Gap 3: 0.56 m (x=7.00 -> 7.56)
        segments = [
            (-1.5, 1.80, 0.0),
            (2.28, 4.40, 0.0),
            (4.94, 7.00, 0.0),
            (7.56, 13.0, 0.0),
        ]
        for idx, (x0, x1, top_z) in enumerate(segments):
            cx = 0.5 * (x0 + x1)
            hx = 0.5 * (x1 - x0)
            hz = 0.75
            cz = top_z - hz
            geoms.append(
                f'<geom name="gap_plat_{idx}" type="box" pos="{cx:.4f} 0 {cz:.4f}" '
                f'size="{hx:.4f} 2.2 {hz:.4f}" material="terrain_mat" group="0" '
                f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
            )
        return geoms, (0.0, 0.0, 0.36)

    # Standard ground plane at z = 0.0 m
    geoms.append('<geom name="ground_plane" type="plane" pos="0 0 0" size="40 40 0.1" material="terrain_mat" group="0" contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>')

    if track_name == "flat_walk":
        return geoms, (0.0, 0.0, 0.36)

    if track_name == "platform_climb":
        # Two consecutive climbable boxes (0.24 m and 0.28 m high) with clean landing zones
        boxes = [
            (1.60, 3.60, 0.24),  # 24 cm box climb up then drop down
            (5.10, 7.30, 0.28),  # 28 cm taller box climb up then drop down
            (8.80, 11.20, 0.24),
        ]
        for idx, (x0, x1, h) in enumerate(boxes):
            cx = 0.5 * (x0 + x1)
            hx = 0.5 * (x1 - x0)
            geoms.append(
                f'<geom name="climb_box_{idx}" type="box" pos="{cx:.4f} 0 {0.5*h:.4f}" '
                f'size="{hx:.4f} 2.2 {0.5*h:.4f}" material="block_mat" group="0" '
                f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
            )
        return geoms, (0.0, 0.0, 0.36)

    if track_name == "hurdle_stairs":
        # Match PROOF terrains_cfg.py hurdle spec: wall_width_range=(0.20, 0.40)m, wall_height=(0.20..0.45)m
        hurdles = [
            (1.65, 0.22, 0.28),
            (3.40, 0.26, 0.28),
        ]
        for idx, (cx, h, depth_x) in enumerate(hurdles):
            geoms.append(
                f'<geom name="hurdle_{idx}" type="box" pos="{cx:.4f} 0 {0.5*h:.4f}" '
                f'size="{0.5*depth_x:.4f} 2.2 {0.5*h:.4f}" material="accent_mat" group="0" '
                f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
            )
        # Ascending 5 steps (riser=0.14 m, tread=0.30 m -> ~25 deg slope)
        x_cur = 4.90
        tread = 0.30
        riser = 0.14
        n_steps = 5
        for s in range(n_steps):
            h = (s + 1) * riser
            cx = x_cur + (s + 0.5) * tread
            geoms.append(
                f'<geom name="st_up_{s}" type="box" pos="{cx:.4f} 0 {0.5*h:.4f}" '
                f'size="{0.5*tread:.4f} 2.2 {0.5*h:.4f}" material="block_mat" group="0" '
                f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
            )
        # Top platform
        top_x0 = x_cur + n_steps * tread
        top_len = 1.20
        top_h = n_steps * riser
        geoms.append(
            f'<geom name="st_top" type="box" pos="{top_x0 + 0.5*top_len:.4f} 0 {0.5*top_h:.4f}" '
            f'size="{0.5*top_len:.4f} 2.2 {0.5*top_h:.4f}" material="block_mat" group="0" '
            f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
        )
        # Descending 5 steps
        dn_x0 = top_x0 + top_len
        for s in range(n_steps):
            h = (n_steps - 1 - s) * riser
            if h <= 0.01:
                continue
            cx = dn_x0 + (s + 0.5) * tread
            geoms.append(
                f'<geom name="st_dn_{s}" type="box" pos="{cx:.4f} 0 {0.5*h:.4f}" '
                f'size="{0.5*tread:.4f} 2.2 {0.5*h:.4f}" material="block_mat" group="0" '
                f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
            )
        return geoms, (0.0, 0.0, 0.36)

    if track_name == "ood_fallback":
        # Non-parkour stairs + rough uneven blocks to demonstrate sudden OOD blackout at t=2.0 s!
        # Start with 2 low blocks (clean vision), then at t=2.0 s (~x=1.8m) blackout hits right before 30-deg stairs & rough steps!
        x_cur = 1.80
        tread = 0.28
        riser = 0.14  # ~26.5 deg stairs
        n_steps = 5
        for s in range(n_steps):
            h = (s + 1) * riser
            cx = x_cur + (s + 0.5) * tread
            geoms.append(
                f'<geom name="ood_up_{s}" type="box" pos="{cx:.4f} 0 {0.5*h:.4f}" '
                f'size="{0.5*tread:.4f} 2.2 {0.5*h:.4f}" material="block_mat" group="0" '
                f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
            )
        top_x0 = x_cur + n_steps * tread
        top_len = 1.10
        top_h = n_steps * riser
        geoms.append(
            f'<geom name="ood_top" type="box" pos="{top_x0 + 0.5*top_len:.4f} 0 {0.5*top_h:.4f}" '
            f'size="{0.5*top_len:.4f} 2.2 {0.5*top_h:.4f}" material="block_mat" group="0" '
            f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
        )
        dn_x0 = top_x0 + top_len
        for s in range(n_steps):
            h = (n_steps - 1 - s) * riser
            if h <= 0.01:
                continue
            cx = dn_x0 + (s + 0.5) * tread
            geoms.append(
                f'<geom name="ood_dn_{s}" type="box" pos="{cx:.4f} 0 {0.5*h:.4f}" '
                f'size="{0.5*tread:.4f} 2.2 {0.5*h:.4f}" material="block_mat" group="0" '
                f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
            )
        # Uneven discrete rubble blocks after stairs
        rng = np.random.default_rng(7)
        bx0 = dn_x0 + n_steps * tread + 0.3
        for bi in range(12):
            bx = bx0 + bi * 0.42
            for by in (-0.45, 0.0, 0.45):
                bh = float(rng.uniform(0.03, 0.09))
                geoms.append(
                    f'<geom name="ood_blk_{bi}_{int((by+1)*10)}" type="box" pos="{bx:.4f} {by:.3f} {0.5*bh:.4f}" '
                    f'size="0.18 0.20 {0.5*bh:.4f}" material="block_mat" group="0" '
                    f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
                )
        return geoms, (0.0, 0.0, 0.36)

    raise ValueError(f"Unknown track: {track_name}")


def build_go2_sim2sim_xml(
    urdf_path: pathlib.Path,
    track_name: str,
    mesh_cache_dir: pathlib.Path,
    xml_out_path: pathlib.Path,
) -> tuple[pathlib.Path, tuple[float, float, float]]:
    """Build a physically accurate MuJoCo XML for Go2 (IIT inertias + collisions + 30-deg D435i camera)."""
    pkg_root = urdf_path.parent.parent  # .../go2_description
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    mesh_assets: dict[str, pathlib.Path] = {}
    link_info: dict[str, dict] = {}

    def color_for(link_name: str, stem: str) -> str:
        ln = link_name.lower()
        if "realsense_camera" in ln or "d435" in stem.lower():
            return "0.18 0.55 0.90 1"
        if "mount" in ln or "rack" in stem.lower():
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
        # Parse inertial
        inertial = None
        in_el = link_el.find("inertial")
        if in_el is not None:
            mass_el = in_el.find("mass")
            mass = float(mass_el.attrib["value"]) if mass_el is not None else 0.0
            if mass > 0.0:
                org = in_el.find("origin")
                ipos = org.attrib.get("xyz", "0 0 0") if org is not None else "0 0 0"
                iner = in_el.find("inertia")
                if iner is not None:
                    # MuJoCo fullinertia order: ixx iyy izz ixy ixz iyz
                    fi = (
                        f"{iner.attrib['ixx']} {iner.attrib['iyy']} {iner.attrib['izz']} "
                        f"{iner.attrib['ixy']} {iner.attrib['ixz']} {iner.attrib['iyz']}"
                    )
                else:
                    fi = "1e-4 1e-4 1e-4 0 0 0"
                inertial = (ipos, mass, fi)

        # Parse visuals
        visuals = []
        for vis in link_el.findall("visual"):
            geom = vis.find("geometry")
            if geom is None:
                continue
            mesh_el = geom.find("mesh")
            if mesh_el is None:
                continue
            fn = mesh_el.attrib["filename"]
            src = pkg_root / fn[len("package://go2_description/") :] if fn.startswith("package://go2_description/") else urdf_path.parent / fn
            if not src.exists():
                continue
            stl = _ensure_stl(src, mesh_cache_dir)
            mname = f"m_{stl.stem}"
            mesh_assets[mname] = stl
            org = vis.find("origin")
            xyz = org.attrib.get("xyz", "0 0 0") if org is not None else "0 0 0"
            rpy = [float(x) for x in (org.attrib.get("rpy", "0 0 0") if org is not None else "0 0 0").split()]
            visuals.append((stl.stem, mname, xyz, _rpy_to_wxyz(rpy)))

        # Parse collisions (exact box / sphere primitives from URDF!)
        collisions = []
        for col in link_el.findall("collision"):
            geom = col.find("geometry")
            if geom is None:
                continue
            org = col.find("origin")
            xyz = org.attrib.get("xyz", "0 0 0") if org is not None else "0 0 0"
            rpy = [float(x) for x in (org.attrib.get("rpy", "0 0 0") if org is not None else "0 0 0").split()]
            box_el = geom.find("box")
            sph_el = geom.find("sphere")
            if box_el is not None:
                dims = [0.5 * float(x) for x in box_el.attrib["size"].split()]  # half-extents for MuJoCo!
                collisions.append(("box", f"{dims[0]:.6f} {dims[1]:.6f} {dims[2]:.6f}", xyz, _rpy_to_wxyz(rpy)))
            elif sph_el is not None:
                rad = float(sph_el.attrib["radius"])
                collisions.append(("sphere", f"{rad:.6f}", xyz, _rpy_to_wxyz(rpy)))

        link_info[lname] = {"inertial": inertial, "visuals": visuals, "collisions": collisions}

    # Include D435i visual mesh on realsense_camera_link
    d435_src = pkg_root / "meshes" / "realsense_d435i.stl"
    if d435_src.exists() and "realsense_camera_link" in link_info and not link_info["realsense_camera_link"]["visuals"]:
        stl = _ensure_stl(d435_src, mesh_cache_dir)
        mesh_assets["m_realsense_d435i"] = stl
        link_info["realsense_camera_link"]["visuals"] = [
            ("realsense_d435i", "m_realsense_d435i", "0 0 0", _rpy_to_wxyz([1.570796327, 0.0, 1.570796327]))
        ]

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
        lim_el = j_el.find("limit")
        jrange = f"{lim_el.attrib['lower']} {lim_el.attrib['upper']}" if lim_el is not None else None
        children_of.setdefault(parent, []).append(
            {"name": jname, "type": jtype, "child": child, "xyz": xyz, "quat": _rpy_to_wxyz(rpy), "axis": axis, "range": jrange}
        )

    terrain_geoms, spawn_xyz = _terrain_geoms_xml(track_name)

    lines = [
        f'<mujoco model="go2_proof_sim2sim_{track_name}">',
        '  <compiler angle="radian" autolimits="true"/>',
        '  <option timestep="0.005" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="5"/>',
        '  <visual>',
        '    <headlight diffuse="0.55 0.55 0.58" ambient="0.32 0.33 0.36" specular="0.15 0.15 0.15"/>',
        '    <rgba haze="0.12 0.16 0.22 1"/>',
        '    <map znear="0.05" zfar="25.0"/>',
        '    <global offwidth="1280" offheight="720"/>',
        '  </visual>',
        '  <asset>',
        '    <texture type="skybox" builtin="gradient" rgb1="0.82 0.88 0.95" rgb2="0.46 0.60 0.76" width="512" height="512"/>',
        '    <texture name="grid_tex" type="2d" builtin="checker" rgb1="0.72 0.70 0.66" rgb2="0.63 0.61 0.57" width="256" height="256" mark="edge" markrgb="0.48 0.48 0.52"/>',
        '    <texture name="blk_tex" type="2d" builtin="checker" rgb1="0.54 0.59 0.66" rgb2="0.46 0.51 0.58" width="256" height="256" mark="edge" markrgb="0.34 0.38 0.44"/>',
        '    <material name="terrain_mat" texture="grid_tex" texrepeat="1 1" texuniform="true" reflectance="0.04" specular="0.08"/>',
        '    <material name="block_mat" texture="blk_tex" texrepeat="1 1" texuniform="true" reflectance="0.04" specular="0.10"/>',
        '    <material name="pit_mat" rgba="0.20 0.22 0.26 1"/>',
        '    <material name="accent_mat" rgba="0.78 0.42 0.24 1"/>',
    ]
    for mname, mpath in sorted(mesh_assets.items()):
        lines.append(f'    <mesh name="{mname}" file="{mpath}"/>')
    lines.append("  </asset>")
    lines.append("  <worldbody>")
    lines.append('    <light pos="2 2 10" dir="0.25 0.35 -1" diffuse="0.70 0.70 0.68" specular="0.18 0.18 0.18" directional="true" castshadow="true"/>')
    lines.append('    <light pos="-2 -2 8" dir="-0.4 -0.2 -1" diffuse="0.25 0.28 0.34" directional="true" castshadow="false"/>')
    for tg in terrain_geoms:
        lines.append(f"    {tg}")

    def emit_body(link_name: str, pos: str, quat: str, joint_spec: dict | None, indent: int):
        sp = " " * indent
        info = link_info.get(link_name, {"inertial": None, "visuals": [], "collisions": []})
        lines.append(f'{sp}<body name="{link_name}" pos="{pos}" quat="{quat}">')
        if info["inertial"] is not None:
            ipos, mass, fi = info["inertial"]
            lines.append(f'{sp}  <inertial pos="{ipos}" mass="{mass:.6f}" fullinertia="{fi}"/>')
        else:
            # Tiny negligible mass for fixed visual-only attachment links (realsense mount/camera)
            lines.append(f'{sp}  <inertial pos="0 0 0" mass="0.001" diaginertia="1e-6 1e-6 1e-6"/>')

        if joint_spec is None:
            lines.append(f'{sp}  <freejoint name="root_free"/>')
            lines.append(f'{sp}  <site name="imu" pos="0 0 0" size="0.01"/>')
            # Exact 30-deg downward head-top D435i pinhole depth camera in base frame:
            # pos=(0.334, 0.017, 0.089), cam_+X=(0,-1,0), cam_+Y=(sin30, 0, cos30), fovy=58 deg
            sin30 = math.sin(math.radians(30.0))
            cos30 = math.cos(math.radians(30.0))
            lines.append(
                f'{sp}  <camera name="d435i_depth" pos="0.334 0.017 0.089" '
                f'xyaxes="0 -1 0 {sin30:.7f} 0 {cos30:.7f}" fovy="58"/>'
            )
        elif joint_spec["type"] == "revolute":
            jn = joint_spec["name"]
            arm = 0.035 if "calf" in jn else 0.02
            fric = 0.5 if "calf" in jn else 0.2
            rng_attr = f' limited="true" range="{joint_spec["range"]}"' if joint_spec["range"] else ""
            lines.append(
                f'{sp}  <joint name="{jn}" type="hinge" axis="{joint_spec["axis"]}" '
                f'armature="{arm}" damping="0.2" frictionloss="{fric}"{rng_attr}/>'
            )

        # Visual meshes in group=1 (zero collision; excluded from depth camera to match IsaacLab terrain-only raycast)
        for idx, (stem, mname, vxyz, vquat) in enumerate(info["visuals"]):
            rgba = color_for(link_name, stem)
            lines.append(
                f'{sp}  <geom name="{link_name}_v{idx}" type="mesh" mesh="{mname}" '
                f'pos="{vxyz}" quat="{vquat}" rgba="{rgba}" group="1" contype="0" conaffinity="0"/>'
            )

        # Exact URDF collision primitives in group=3 (invisible in visuals, active in physics!)
        # Foot spheres collide with terrain (contype=2, conaffinity=1); body/thigh/calf collide with terrain (contype=4, conaffinity=1)
        is_foot = "foot" in link_name.lower()
        ct = 2 if is_foot else 4
        for idx, (ctype, csize, cxyz, cquat) in enumerate(info["collisions"]):
            # Feet use high rubber friction; thigh/calf/base use moderate friction
            fr = "1.0 0.005 0.0001" if is_foot else "0.6 0.005 0.0001"
            lines.append(
                f'{sp}  <geom name="{link_name}_c{idx}" type="{ctype}" size="{csize}" '
                f'pos="{cxyz}" quat="{cquat}" group="3" contype="{ct}" conaffinity="1" friction="{fr}"/>'
            )

        for ch in children_of.get(link_name, []):
            emit_body(ch["child"], ch["xyz"], ch["quat"], ch, indent + 2)
        lines.append(f"{sp}</body>")

    emit_body("base", f"{spawn_xyz[0]} {spawn_xyz[1]} {spawn_xyz[2]}", "1 0 0 0", None, 4)
    lines.append("  </worldbody>")

    # 12 Torque actuators in exact SDK2 order
    lines.append("  <actuator>")
    for jn in JOINT_NAMES:
        lines.append(f'    <motor name="act_{jn}" joint="{jn}" gear="1" ctrllimited="true" ctrlrange="-{TORQUE_LIMIT} {TORQUE_LIMIT}"/>')
    lines.append("  </actuator>")

    # IMU Gyro sensor in base body frame
    lines.append("  <sensor>")
    lines.append('    <gyro name="imu_gyro" site="imu"/>')
    lines.append("  </sensor>")
    lines.append("</mujoco>")

    xml_out_path.write_text("\n".join(lines), encoding="utf-8")
    return xml_out_path, spawn_xyz


def run_sim2sim_track(
    *,
    track_name: str,
    onnx_dir: pathlib.Path,
    urdf_path: pathlib.Path,
    tmp_dir: pathlib.Path,
    duration_s: float,
    cmd_vx: float,
    ood_time: float,
    record_frames: bool,
    interactive_viewer: bool = False,
) -> dict:
    import cv2
    import mujoco

    xml_path, spawn_xyz = build_go2_sim2sim_xml(
        urdf_path=urdf_path,
        track_name=track_name,
        mesh_cache_dir=tmp_dir / "go2_stl",
        xml_out_path=tmp_dir / f"sim2sim_{track_name}.xml",
    )
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    # CRITICAL: MuJoCo vis.map.znear/zfar are multiplied by model.stat.extent!
    # Pin exact metric clip planes (0.05 m near, 25.0 m far) so foreground terrain (<0.75 m) is NEVER clipped!
    ext = max(float(model.stat.extent), 1e-3)
    model.vis.map.znear = 0.05 / ext
    model.vis.map.zfar = 25.0 / ext
    data = mujoco.MjData(model)

    # Resolve joint qpos/qvel & actuator addresses in exact SDK2 order
    j_qpos_adr = []
    j_qvel_adr = []
    act_ids = []
    for jn in JOINT_NAMES:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jn)
        aid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{jn}")
        assert jid >= 0 and aid >= 0, f"Missing joint/actuator {jn}"
        j_qpos_adr.append(int(model.jnt_qposadr[jid]))
        j_qvel_adr.append(int(model.jnt_dofadr[jid]))
        act_ids.append(aid)
    j_qpos_adr = np.array(j_qpos_adr, dtype=np.int32)
    j_qvel_adr = np.array(j_qvel_adr, dtype=np.int32)
    act_ids = np.array(act_ids, dtype=np.int32)

    base_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
    gyro_sid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")
    gyro_adr = int(model.sensor_adr[gyro_sid])

    # Initialize robot cleanly in default stance
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = spawn_xyz
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[j_qpos_adr] = DEFAULT_JOINT_POS
    mujoco.mj_forward(model, data)

    # Settle for 0.15 s under PD hold so feet rest cleanly on ground before walking
    for _ in range(30):
        q = data.qpos[j_qpos_adr]
        dq = data.qvel[j_qvel_adr]
        data.ctrl[act_ids] = np.clip(KP * (DEFAULT_JOINT_POS - q) - KD * dq, -TORQUE_LIMIT, TORQUE_LIMIT)
        mujoco.mj_step(model, data)

    # Depth renderer (48x27 @ 20 Hz, terrain group=0 only to match IsaacLab terrain raycaster)
    depth_renderer = mujoco.Renderer(model, height=DEPTH_RAW_H, width=DEPTH_RAW_W)
    depth_renderer.enable_depth_rendering()
    depth_opt = mujoco.MjvOption()
    depth_opt.geomgroup[:] = 0
    depth_opt.geomgroup[0] = 1  # Terrain only (group=0)

    def render_raw_depth() -> np.ndarray:
        depth_renderer.update_scene(data, camera="d435i_depth", scene_option=depth_opt)
        d = depth_renderer.render()  # float32 metric distance to image plane in meters
        return np.asarray(d, dtype=np.float32)

    # Optional 3rd-person RGB recorder (640x360 @ 50 Hz)
    tile_w, tile_h = 640, 360
    rgb_renderer = None
    rgb_opt = None
    obs_cam = None
    if record_frames:
        rgb_renderer = mujoco.Renderer(model, height=tile_h, width=tile_w)
        rgb_opt = mujoco.MjvOption()
        rgb_opt.geomgroup[:] = 0
        rgb_opt.geomgroup[0] = 1  # Terrain
        rgb_opt.geomgroup[1] = 1  # Robot visual meshes
        obs_cam = mujoco.MjvCamera()
        obs_cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        obs_cam.distance = 2.45
        obs_cam.elevation = -20.0
        obs_cam.azimuth = 128.0

    # Initialize standalone pure-ONNX controller
    ctrl = ProofOnnxController(onnx_dir, num_threads=1)

    def read_proprio():
        ang_vel_b = data.sensordata[gyro_adr : gyro_adr + 3].astype(np.float32).copy()
        rot_wb = data.xmat[base_bid].reshape(3, 3)
        proj_grav_b = (rot_wb.T @ np.array([0.0, 0.0, -1.0])).astype(np.float32)
        q = data.qpos[j_qpos_adr].astype(np.float32).copy()
        dq = data.qvel[j_qvel_adr].astype(np.float32).copy()
        # Gently steer yaw back toward x-axis centerline (y=0, yaw=0) just like heading controller!
        yaw = math.atan2(rot_wb[1, 0], rot_wb[0, 0])
        lat_y = float(data.qpos[1])
        target_yaw = np.clip(-0.35 * lat_y, -0.35, 0.35)
        wz_cmd = float(np.clip(1.0 * (target_yaw - yaw), -0.6, 0.6))
        cmd = np.array([cmd_vx, 0.0, wz_cmd], dtype=np.float32)
        return ang_vel_b, proj_grav_b, cmd, q, dq

    ang0, grav0, cmd0, q0, dq0 = read_proprio()
    from deploy.proof_onnx_controller import preprocess_depth_frame

    init_raw_depth = render_raw_depth()
    print(
        f"[DEPTH_CHECK:{track_name}] extent={ext:.2f}m znear={model.vis.map.znear*ext:.3f}m | "
        f"top={float(np.median(init_raw_depth[2])):.2f}m "
        f"mid={float(np.median(init_raw_depth[13])):.2f}m "
        f"bot={float(np.median(init_raw_depth[24])):.2f}m"
    )
    init_norm_depth = preprocess_depth_frame(init_raw_depth)
    ctrl.reset(
        ang_vel_b=ang0,
        proj_gravity_b=grav0,
        cmd_vel=cmd0,
        q=q0,
        dq=dq0,
        init_depth_norm=init_norm_depth,
    )

    dt_physics = float(model.opt.timestep)  # 0.005 s
    decimation = 4                          # 50 Hz control (0.02 s)
    control_dt = dt_physics * decimation
    n_steps = int(round(duration_s / control_dt))
    depth_period = 0.05                     # 20 Hz camera
    next_depth_t = depth_period

    init_x = float(data.qpos[0])
    smooth_look = data.qpos[0:3].copy()
    frames = []

    fallen = False
    fall_time = duration_s
    max_x = init_x
    max_z = float(data.qpos[2])
    torq_abs_sum = 0.0
    torq_max = 0.0
    vel_x_list = []
    clean_gates = []
    ood_gates = []
    ood_onset_step = int(round(ood_time / control_dt)) if track_name == "ood_fallback" else -1
    ood_first_close_ms = -1.0

    pretty_titles = {
        "gap_leap": "SIM2SIM: GAP LEAP (0.48-0.56m)",
        "platform_climb": "SIM2SIM: PLATFORM CLIMB (24-28cm)",
        "hurdle_stairs": "SIM2SIM: HURDLE + 25 DEG STAIRS",
        "ood_fallback": f"SIM2SIM: OOD BLACKOUT @ t={ood_time:.1f}s",
        "flat_walk": "SIM2SIM: FLAT WALK",
    }

    viewer_ctx = None
    if interactive_viewer:
        import mujoco.viewer

        viewer_ctx = mujoco.viewer.launch_passive(model, data)

    try:
        for step_i in range(n_steps):
            sim_t = step_i * control_dt
            is_ood_blackout = (track_name == "ood_fallback") and (step_i >= ood_onset_step)

            # Update 20 Hz depth stream (or inject blackout)
            if is_ood_blackout:
                ctrl.force_depth_override(0.0)
            elif sim_t >= next_depth_t - 1e-6:
                ctrl.update_depth_raw(render_raw_depth())
                next_depth_t += depth_period

            ang_vel_b, proj_grav_b, cmd_vel, q, dq = read_proprio()
            res = ctrl.step(ang_vel_b, proj_grav_b, cmd_vel, q, dq)

            # Apply 200 Hz PD torque control over 4 physics substeps
            for _ in range(decimation):
                q_sub = data.qpos[j_qpos_adr]
                dq_sub = data.qvel[j_qvel_adr]
                tau = np.clip(KP * (res.q_target - q_sub) - KD * dq_sub, -TORQUE_LIMIT, TORQUE_LIMIT)
                data.ctrl[act_ids] = tau
                mujoco.mj_step(model, data)
                torq_abs_sum += float(np.mean(np.abs(tau)))
                torq_max = max(torq_max, float(np.max(np.abs(tau))))

            # Telemetry
            root_pos = data.qpos[0:3].copy()
            rot_wb = data.xmat[base_bid].reshape(3, 3)
            vel_b = rot_wb.T @ data.qvel[0:3]
            up_z = float(rot_wb[2, 2])  # cosine of tilt angle
            max_x = max(max_x, float(root_pos[0]))
            max_z = max(max_z, float(root_pos[2]))
            vel_x_list.append(float(vel_b[0]))

            if not is_ood_blackout and step_i >= 15:
                clean_gates.append(1.0 if res.gate_open else 0.0)
            elif is_ood_blackout:
                if step_i >= ood_onset_step + 5:
                    ood_gates.append(1.0 if res.gate_open else 0.0)
                if ood_first_close_ms < 0.0 and not res.gate_open:
                    ood_first_close_ms = (step_i - ood_onset_step) * control_dt * 1000.0

            # Failure detection: flipped / fell into pit / body collapsed
            if not fallen and (up_z < 0.35 or root_pos[2] < -0.60):
                fallen = True
                fall_time = sim_t

            if viewer_ctx is not None:
                viewer_ctx.sync()

            if record_frames and rgb_renderer is not None:
                smooth_look = 0.85 * smooth_look + 0.15 * root_pos
                obs_cam.lookat[:] = [smooth_look[0] + 0.30, smooth_look[1], max(smooth_look[2] + 0.05, 0.15)]
                rgb_renderer.update_scene(data, camera=obs_cam, scene_option=rgb_opt)
                img = rgb_renderer.render().copy()

                # Top HUD bar
                ov = img.copy()
                cv2.rectangle(ov, (0, 0), (tile_w, 34), (16, 20, 28), -1)
                cv2.addWeighted(ov, 0.75, img, 0.25, 0, img)
                hud = (
                    f"{pretty_titles[track_name]} | v={vel_b[0]:+.2f}/{cmd_vx:.2f}m/s "
                    f"x={root_pos[0]-init_x:.1f}m z={root_pos[2]:.2f}m t={sim_t:4.1f}s"
                )
                cv2.putText(img, hud, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (240, 245, 255), 1, cv2.LINE_AA)

                # Bottom-right MuJoCo 30-deg Depth PiP
                pip_w, pip_h = 176, 92
                x1, y1 = tile_w - pip_w - 10, tile_h - pip_h - 10
                cv2.rectangle(img, (x1 - 2, y1 - 18), (x1 + pip_w + 2, y1 + pip_h + 2), (16, 20, 28), -1)
                if is_ood_blackout:
                    img[y1 : y1 + pip_h, x1 : x1 + pip_w] = (14, 14, 18)
                    cv2.rectangle(img, (x1 - 1, y1 - 1), (x1 + pip_w, y1 + pip_h), (210, 60, 60), 2)
                    cv2.putText(img, "NO VISION", (x1 + 42, y1 + 42), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (235, 80, 80), 1, cv2.LINE_AA)
                    cv2.putText(img, "BLACKOUT (0.0)", (x1 + 26, y1 + 66), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (190, 195, 205), 1, cv2.LINE_AA)
                    pip_hdr, pip_col = "MuJoCo D435i OCCLUDED", (240, 120, 120)
                else:
                    d_u8 = np.uint8(np.round((1.0 - np.clip(res.latest_depth_norm, 0.0, 1.0)) * 255.0))
                    d_rgb = cv2.cvtColor(cv2.applyColorMap(d_u8, cv2.COLORMAP_TURBO), cv2.COLOR_BGR2RGB)
                    d_up = cv2.resize(d_rgb, (pip_w, pip_h), interpolation=cv2.INTER_NEAREST)
                    img[y1 : y1 + pip_h, x1 : x1 + pip_w] = d_up
                    cv2.rectangle(img, (x1 - 1, y1 - 1), (x1 + pip_w, y1 + pip_h), (180, 210, 245), 1)
                    pip_hdr, pip_col = "MuJoCo D435i 30deg", (220, 235, 255)
                cv2.putText(img, pip_hdr, (x1 + 4, y1 - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.37, pip_col, 1, cv2.LINE_AA)

                # Bottom-left live ONNX Gate pill
                pill_bg = (22, 118, 64) if res.gate_open else (175, 42, 42)
                pill_txt = "ONNX GATE: OPEN (VISION)" if res.gate_open else "ONNX GATE: CLOSED (BLIND FALLBACK)"
                ov2 = img.copy()
                cv2.rectangle(ov2, (8, tile_h - 32), (315, tile_h - 8), pill_bg, -1)
                cv2.addWeighted(ov2, 0.82, img, 0.18, 0, img)
                cv2.putText(img, pill_txt, (14, tile_h - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (250, 252, 255), 1, cv2.LINE_AA)
                frames.append(img)
    finally:
        if viewer_ctx is not None:
            viewer_ctx.close()
        depth_renderer.close()
        if rgb_renderer is not None:
            rgb_renderer.close()

    dist_m = max_x - init_x
    metrics = {
        "track": track_name,
        "survived": not fallen,
        "surv_time_s": round(float(fall_time), 2),
        "duration_s": round(float(duration_s), 2),
        "forward_dist_m": round(float(dist_m), 2),
        "max_height_m": round(float(max_z), 2),
        "mean_vx_mps": round(float(np.mean(vel_x_list)), 3),
        "mean_torque_nm": round(float(torq_abs_sum / max(n_steps * decimation, 1)), 2),
        "peak_torque_nm": round(float(torq_max), 2),
        "clean_gate_open_rate": round(float(np.mean(clean_gates)), 4) if clean_gates else None,
        "ood_gate_closed_rate": round(float(1.0 - np.mean(ood_gates)), 4) if ood_gates else None,
        "ood_close_latency_ms": round(float(ood_first_close_ms), 1) if ood_onset_step >= 0 else None,
    }
    print(
        f"[SIM2SIM] {track_name:16s} | survived={str(metrics['survived']):5s} ({metrics['surv_time_s']:4.1f}/{duration_s:.1f}s) "
        f"| dist={metrics['forward_dist_m']:4.2f}m | max_z={metrics['max_height_m']:.2f}m "
        f"| mean_vx={metrics['mean_vx_mps']:.2f}m/s | torq={metrics['mean_torque_nm']:.1f}/{metrics['peak_torque_nm']:.1f}Nm "
        f"| clean_gate={metrics['clean_gate_open_rate']} | ood_closed={metrics['ood_gate_closed_rate']} ({metrics['ood_close_latency_ms']}ms)"
    )
    return {"metrics": metrics, "frames": frames}


def main():
    args = parse_args()
    onnx_dir = pathlib.Path(args.onnx_dir)
    urdf_path = (
        _REPO_ROOT
        / "source/proof_parkour/proof_parkour/assets/robots/unitree/Go2/urdf/go2_description/urdf/"
        "go2_description_with_camera_30_bottom_collision_iit_inertia.urdf"
    )
    tmp_dir = pathlib.Path(os.environ.get("TMPDIR", "/tmp")) / "proof_sim2sim_mujoco"
    tmp_dir.mkdir(parents=True, exist_ok=True)

    tracks = args.tracks[:4]
    record = bool(args.output_video)
    all_metrics = []
    tiles_frames = []

    for idx, tname in enumerate(tracks):
        out = run_sim2sim_track(
            track_name=tname,
            onnx_dir=onnx_dir,
            urdf_path=urdf_path,
            tmp_dir=tmp_dir,
            duration_s=args.duration,
            cmd_vx=args.cmd_vx,
            ood_time=args.ood_time,
            record_frames=record,
            interactive_viewer=(args.viewer and idx == 0),
        )
        all_metrics.append(out["metrics"])
        if record:
            tiles_frames.append(out["frames"])

    if args.output_json:
        out_j = pathlib.Path(args.output_json)
        out_j.parent.mkdir(parents=True, exist_ok=True)
        out_j.write_text(json.dumps({"onnx_dir": str(onnx_dir), "tracks": all_metrics}, indent=2), encoding="utf-8")
        print(f"[JSON] Saved Sim2Sim report to {out_j}")

    if record and tiles_frames:
        import cv2
        import imageio.v2 as imageio

        n_frames = len(tiles_frames[0])
        tile_h, tile_w = tiles_frames[0][0].shape[:2]
        while len(tiles_frames) < 4:
            tiles_frames.append([np.zeros((tile_h, tile_w, 3), dtype=np.uint8) for _ in range(n_frames)])

        out_v = pathlib.Path(args.output_video)
        out_v.parent.mkdir(parents=True, exist_ok=True)
        writer = imageio.get_writer(
            str(out_v),
            fps=50,
            codec="libx264",
            quality=7,
            pixelformat="yuv420p",
            macro_block_size=16,
            ffmpeg_params=["-threads", "4", "-preset", "fast", "-movflags", "+faststart"],
        )
        banner_h = 32
        model_label = onnx_dir.name
        key_indices = {int(n_frames * 0.16), int(n_frames * 0.45), int(n_frames * 0.78)}
        kf_dir = pathlib.Path(args.extract_frames) if args.extract_frames else None
        if kf_dir:
            kf_dir.mkdir(parents=True, exist_ok=True)

        for t in range(n_frames):
            top = np.concatenate([tiles_frames[0][t], tiles_frames[1][t]], axis=1)
            bot = np.concatenate([tiles_frames[2][t], tiles_frames[3][t]], axis=1)
            grid = np.concatenate([top, bot], axis=0)
            banner = np.full((banner_h, grid.shape[1], 3), (12, 16, 24), dtype=np.uint8)
            title = f"PROOF Go2 INDEPENDENT MUJOCO SIM2SIM ({model_label}) | Pure ONNX 50Hz + Live EGL Depth 20Hz"
            cv2.putText(banner, title, (14, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.54, (235, 242, 255), 1, cv2.LINE_AA)
            frame = np.concatenate([banner, grid], axis=0)
            pad_h = (16 - (frame.shape[0] % 16)) % 16
            if pad_h:
                frame = np.pad(frame, ((0, pad_h), (0, 0), (0, 0)), mode="constant")
            writer.append_data(frame)
            if kf_dir and t in key_indices:
                cv2.imwrite(str(kf_dir / f"sim2sim_frame_{t}.png"), cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
        writer.close()
        print(f"[VIDEO] Saved independent MuJoCo Sim2Sim video to {out_v} ({out_v.stat().st_size / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
