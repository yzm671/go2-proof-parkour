#!/usr/bin/env python3
"""Closed-loop MuJoCo Sim2Sim verification for Parkour-Aware & Gate-Aware 3D Navigation.

Runs the ENTIRE real deployment stack end-to-end with ZERO ground-truth map cheating:
  - Simulated 10 Hz Unitree L1 3D LiDAR (via MuJoCo native C `mj_multiRay` at exact
    `radar_joint` extrinsic) -> `RollingElevationMap` -> 4-tier `ParkourTraversabilityAnalyzer`
    -> `GlobalAStarPlanner` (2 Hz) -> `ParkourMPPIPlanner` (10 Hz)
  - Live 20 Hz calibrated 30-deg D435i EGL depth (z=62 mm, pitch=33.26 deg, roll=-0.96 deg,
    fovy=59.07 deg) -> `ProofOnnxController` (50 Hz) -> `MotorSafetyGuard`
  - 200 Hz MuJoCo IIT Go2 rigid-body physics (kp=25, kd=0.5, 30 Nm)

Four autonomous indoor benchmark tracks:
  1. indoor_wall_and_box   : Detour around 0.90 m wall + climb straight over 20 cm box shortcut.
  2. indoor_high_platform  : Tier-3 high platform climb (configurable 30/35/40 cm) to goal on top!
  3. indoor_corridor_stairs: 90-deg indoor corridor turn + 5-step ascending stairs to top landing.
  4. indoor_gate_reroute   : Mid-run D435i blackout (`gate_open -> False`) triggers live dynamic
                             re-planning around a 24 cm box onto a flat detour!
"""

from __future__ import annotations

import argparse
import json
import math
import os
import pathlib
import re
import sys

os.environ.setdefault("OMP_NUM_THREADS", "4")
os.environ.setdefault("MKL_NUM_THREADS", "4")
os.environ.setdefault("MUJOCO_GL", "egl")

_REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

import numpy as np
from deploy.go2_proof_deploy import MotorSafetyGuard
from deploy.nav.elevation_map import RollingElevationMap
from deploy.nav.global_astar import GlobalAStarPlanner
from deploy.nav.mppi_planner import ParkourMPPIPlanner
from deploy.nav.traversability import (
    TIER_FLAT,
    TIER_HIGH_PARKOUR,
    TIER_LETHAL,
    TIER_LOW_STEP,
    TIER_MED_PARKOUR,
    TIER_UNKNOWN,
    ParkourTraversabilityAnalyzer,
)
from deploy.proof_onnx_controller import (
    DEFAULT_JOINT_POS,
    DEPTH_RAW_H,
    DEPTH_RAW_W,
    JOINT_NAMES,
    KD,
    KP,
    TORQUE_LIMIT,
    ProofOnnxController,
)
from deploy.sim2sim_mujoco import build_go2_sim2sim_xml

# Calibrated Go2 EDU head-top D435i pose (measured 2026-12-20)
CAL_POS_STR = "0.334 0.017 0.062"
CAL_PITCH_DEG = 33.26
CAL_ROLL_DEG = -0.96
CAL_FOVY_DEG = 59.07

# Exact Go2 L1 LiDAR position in base frame from go2_description.urdf (`radar_joint`)
RADAR_POS_BASE = np.array([0.28945, 0.0, -0.046825], dtype=np.float64)


def _calibrated_cam_quat_str() -> str:
    from scipy.spatial.transform import Rotation

    r_base_cam_nom = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], dtype=np.float64)
    r_mount = Rotation.from_euler("xyz", [math.radians(CAL_ROLL_DEG), math.radians(CAL_PITCH_DEG), 0.0]).as_matrix()
    q_xyzw = Rotation.from_matrix(r_mount @ r_base_cam_nom).as_quat()
    return f"{q_xyzw[3]:.7f} {q_xyzw[0]:.7f} {q_xyzw[1]:.7f} {q_xyzw[2]:.7f}"


def _box_xml(name: str, x0: float, x1: float, y0: float, y1: float, z0: float, z1: float, mat: str) -> str:
    cx, cy, cz = 0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)
    hx, hy, hz = 0.5 * (x1 - x0), 0.5 * (y1 - y0), 0.5 * (z1 - z0)
    return (
        f'<geom name="{name}" type="box" pos="{cx:.4f} {cy:.4f} {cz:.4f}" '
        f'size="{hx:.4f} {hy:.4f} {hz:.4f}" material="{mat}" group="0" '
        f'contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
    )


def _nav_track_spec(track: str, platform_height_m: float = 0.35) -> dict:
    """Return terrain geoms XML, spawn pose, goal (x,y), default profile, and blackout time."""
    geoms = [
        '<geom name="ground_plane" type="plane" pos="0 0 0" size="30 30 0.1" material="terrain_mat" group="0" contype="1" conaffinity="1" friction="1.0 0.005 0.0001"/>'
    ]

    if track == "indoor_wall_and_box":
        # Tall wall blocking y in [-2.6, 0.35], climbable 20 cm box across y in [0.40, 2.55], outer wall at y > 2.60
        geoms.append(_box_xml("wall_center", 1.85, 2.15, -2.60, 0.35, 0.0, 0.90, "accent_mat"))
        geoms.append(_box_xml("box_20cm", 1.85, 3.15, 0.40, 2.55, 0.0, 0.20, "block_mat"))
        geoms.append(_box_xml("wall_outer_l", -1.5, 6.5, 2.60, 2.90, 0.0, 0.90, "accent_mat"))
        geoms.append(_box_xml("wall_outer_r", -1.5, 6.5, -2.90, -2.60, 0.0, 0.90, "accent_mat"))
        return {
            "geoms": geoms,
            "spawn": (0.0, 0.0, 0.36),
            "goal_xy": (4.80, 0.20),
            "profile": "standard",
            "ood_time": None,
            "cam_az": 135.0,
            "cam_dist": 3.2,
        }

    if track == "indoor_high_platform":
        # Full-width Tier-3 high platform (30 / 35 / 40 cm) with goal directly ON TOP!
        h = float(platform_height_m)
        geoms.append(_box_xml("high_plat", 2.20, 4.60, -2.20, 2.20, 0.0, h, "block_mat"))
        return {
            "geoms": geoms,
            "spawn": (0.0, 0.0, 0.36),
            "goal_xy": (3.45, 0.0),
            "profile": "aggressive",
            "ood_time": None,
            "cam_az": 125.0,
            "cam_dist": 2.9,
        }

    if track == "indoor_corridor_stairs":
        # Indoor L-shaped corridor: go +X to x~2.0, turn 90 deg left into +Y, climb 5 steps (5 x 14 cm = 70 cm)!
        geoms.append(_box_xml("wall_front", 3.10, 3.40, -1.60, 5.50, 0.0, 0.95, "accent_mat"))
        geoms.append(_box_xml("wall_inner", -1.20, 1.05, 1.05, 5.50, 0.0, 0.95, "accent_mat"))
        geoms.append(_box_xml("wall_right", -1.20, 3.40, -1.60, -1.30, 0.0, 0.95, "accent_mat"))
        y_cur = 1.60
        tread = 0.32
        riser = 0.14
        for i in range(5):
            geoms.append(_box_xml(f"stair_{i}", 1.08, 3.08, y_cur, y_cur + tread, 0.0, (i + 1) * riser, "block_mat"))
            y_cur += tread
        geoms.append(_box_xml("stair_top", 1.08, 3.08, y_cur, y_cur + 2.00, 0.0, 5 * riser, "block_mat"))
        return {
            "geoms": geoms,
            "spawn": (0.0, 0.0, 0.36),
            "goal_xy": (2.10, y_cur + 0.85),
            "profile": "standard",
            "ood_time": None,
            "cam_az": 145.0,
            "cam_dist": 3.4,
        }

    if track == "indoor_gate_reroute":
        # 24 cm parkour box across center y in [-1.10, 0.95]; flat detour at y in [1.05, 2.55]
        # D435i blacks out at t=1.2 s -> PROOF gate closes -> A* + MPPI dynamically reroute onto flat detour!
        geoms.append(_box_xml("box_24cm", 1.90, 3.10, -1.10, 0.95, 0.0, 0.24, "block_mat"))
        geoms.append(_box_xml("wall_right", 1.90, 3.10, -2.80, -1.10, 0.0, 0.90, "accent_mat"))
        geoms.append(_box_xml("wall_outer_l", -1.5, 6.2, 2.65, 2.95, 0.0, 0.90, "accent_mat"))
        return {
            "geoms": geoms,
            "spawn": (0.0, 0.0, 0.36),
            "goal_xy": (4.65, 0.0),
            "profile": "standard",
            "ood_time": 1.2,
            "cam_az": 135.0,
            "cam_dist": 3.3,
        }

    raise ValueError(f"Unknown nav track: {track}")


def _build_nav_xml(urdf_path: pathlib.Path, track: str, tmp_dir: pathlib.Path, platform_height_m: float) -> tuple[pathlib.Path, dict]:
    """Reuse Go2 IIT MJCF builder, inject indoor nav terrain + calibrated D435i camera."""
    spec = _nav_track_spec(track, platform_height_m=platform_height_m)
    xml_path, _ = build_go2_sim2sim_xml(
        urdf_path=urdf_path,
        track_name="flat_walk",
        mesh_cache_dir=tmp_dir / "go2_stl",
        xml_out_path=tmp_dir / f"nav_{track}_{int(round(platform_height_m*100))}.xml",
    )
    txt = xml_path.read_text(encoding="utf-8")
    # Replace single ground plane with full indoor track geometry
    terrain_block = "\n    ".join(spec["geoms"])
    txt = re.sub(r'<geom name="ground_plane"[^>]*/>', terrain_block, txt, count=1)
    # Inject calibrated Go2 EDU D435i extrinsics & fovy
    cal_quat = _calibrated_cam_quat_str()
    txt = re.sub(
        r'<camera name="d435i_depth"[^>]*/>',
        f'<camera name="d435i_depth" pos="{CAL_POS_STR}" quat="{cal_quat}" fovy="{CAL_FOVY_DEG:.2f}"/>',
        txt,
    )
    # Add visible green goal beacon (group=1 so excluded from terrain raycast & depth camera!)
    gx, gy = spec["goal_xy"]
    goal_z = platform_height_m + 0.02 if track == "indoor_high_platform" else (0.72 if track == "indoor_corridor_stairs" else 0.02)
    beacon = (
        f'    <geom name="goal_beacon" type="cylinder" pos="{gx:.3f} {gy:.3f} {goal_z:.3f}" '
        f'size="0.22 0.02" rgba="0.15 0.92 0.35 0.85" group="1" contype="0" conaffinity="0"/>\n'
        f'    <geom name="goal_pole" type="cylinder" pos="{gx:.3f} {gy:.3f} {goal_z + 0.30:.3f}" '
        f'size="0.02 0.30" rgba="0.15 0.92 0.35 0.70" group="1" contype="0" conaffinity="0"/>\n  </worldbody>'
    )
    txt = txt.replace("  </worldbody>", beacon, 1)
    xml_path.write_text(txt, encoding="utf-8")
    return xml_path, spec


def _make_lidar_ray_dirs() -> np.ndarray:
    """Create ~960 unit ray directions in base frame mimicking Unitree L1 hemispherical scan."""
    az = np.linspace(-math.pi, math.pi, 96, endpoint=False)
    el = np.radians(np.array([-26.0, -20.0, -15.0, -11.0, -7.0, -3.0, 1.0, 6.0, 12.0, 22.0]))
    aa, ee = np.meshgrid(az, el)
    ca, sa = np.cos(aa.ravel()), np.sin(aa.ravel())
    ce, se = np.cos(ee.ravel()), np.sin(ee.ravel())
    dirs = np.stack([ce * ca, ce * sa, se], axis=-1).astype(np.float64)
    return dirs


_LIDAR_DIRS_BASE = _make_lidar_ray_dirs()
_TERRAIN_GROUP = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)


def _scan_simulated_l1(model, data, base_bid: int, max_range: float = 8.0) -> np.ndarray:
    """Cast 960 terrain-only 3D rays from exact Go2 L1 origin using MuJoCo C `mj_multiRay`."""
    import mujoco

    pos_b = data.xpos[base_bid].copy()
    rot_b = data.xmat[base_bid].reshape(3, 3)
    origin_w = pos_b + rot_b @ RADAR_POS_BASE
    dirs_w = (_LIDAR_DIRS_BASE @ rot_b.T).astype(np.float64)
    n_rays = dirs_w.shape[0]
    geomids = np.full(n_rays, -1, dtype=np.int32)
    dists = np.full(n_rays, -1.0, dtype=np.float64)
    try:
        mujoco.mj_multiRay(
            model,
            data,
            origin_w.astype(np.float64),
            dirs_w.ravel(),
            _TERRAIN_GROUP,
            True,
            -1,
            geomids,
            dists,
            None,
            n_rays,
            max_range,
        )
    except TypeError:
        mujoco.mj_multiRay(
            model,
            data,
            origin_w.astype(np.float64),
            dirs_w.ravel(),
            _TERRAIN_GROUP,
            1,
            -1,
            geomids,
            dists,
            n_rays,
            max_range,
        )
    hit = (dists > 0.15) & (dists < max_range - 0.05)
    if not np.any(hit):
        return np.zeros((0, 3), dtype=np.float32)
    pts = origin_w[None, :] + dirs_w[hit] * dists[hit, None]
    return pts.astype(np.float32)


def _render_bev_panel(tmap, robot_xy, robot_yaw, goal_xy, global_path, mppi_out, size_px: int = 210) -> np.ndarray:
    """Render compact BEV traversability + A* + MPPI overlay (RGB uint8)."""
    import cv2

    nx, ny = tmap.tier.shape
    img = np.zeros((nx, ny, 3), dtype=np.uint8)
    img[tmap.tier == TIER_UNKNOWN] = (28, 30, 36)
    img[tmap.tier == TIER_FLAT] = (46, 56, 68)
    img[tmap.tier == TIER_LOW_STEP] = (50, 175, 195)
    img[tmap.tier == TIER_MED_PARKOUR] = (235, 195, 55)
    img[tmap.tier == TIER_HIGH_PARKOUR] = (245, 125, 35)
    img[tmap.lethal] = (210, 45, 55)

    # Rotate so +X is UP and +Y is LEFT (intuitive top-down forward view)
    bev = np.rot90(img, k=1)
    bev = cv2.resize(bev, (size_px, size_px), interpolation=cv2.INTER_NEAREST)

    def w2p(wx: float, wy: float) -> tuple[int, int]:
        fx = (wx - tmap.origin_x) / (nx * tmap.resolution)
        fy = (wy - tmap.origin_y) / (ny * tmap.resolution)
        px = int(round((1.0 - fy) * (size_px - 1)))
        py = int(round((1.0 - fx) * (size_px - 1)))
        return px, py

    # Draw global A* path (magenta)
    if global_path is not None and global_path.shape[0] >= 2:
        pts_p = np.array([w2p(float(p[0]), float(p[1])) for p in global_path], dtype=np.int32)
        cv2.polylines(bev, [pts_p], False, (220, 80, 230), 2, cv2.LINE_AA)

    # Draw MPPI sample fan (light blue) & optimal trajectory (bright green)
    if mppi_out is not None:
        for s_traj in mppi_out.sample_trajs[:8]:
            pts_s = np.array([w2p(float(p[0]), float(p[1])) for p in s_traj], dtype=np.int32)
            cv2.polylines(bev, [pts_s], False, (90, 140, 230), 1, cv2.LINE_AA)
        pts_b = np.array([w2p(float(p[0]), float(p[1])) for p in mppi_out.best_traj], dtype=np.int32)
        cv2.polylines(bev, [pts_b], False, (60, 255, 110), 2, cv2.LINE_AA)

    # Draw goal & robot pose
    gp = w2p(float(goal_xy[0]), float(goal_xy[1]))
    cv2.circle(bev, gp, 6, (50, 255, 90), -1, cv2.LINE_AA)
    rp = w2p(float(robot_xy[0]), float(robot_xy[1]))
    tip = w2p(float(robot_xy[0] + 0.45 * math.cos(robot_yaw)), float(robot_xy[1] + 0.45 * math.sin(robot_yaw)))
    cv2.circle(bev, rp, 5, (255, 255, 255), -1, cv2.LINE_AA)
    cv2.arrowedLine(bev, rp, tip, (255, 255, 255), 2, tipLength=0.35)
    cv2.rectangle(bev, (0, 0), (size_px - 1, size_px - 1), (180, 180, 180), 1)
    return bev


def run_nav_track(
    *,
    track: str,
    onnx_dir: pathlib.Path,
    urdf_path: pathlib.Path,
    tmp_dir: pathlib.Path,
    duration_s: float = 16.0,
    platform_height_m: float = 0.35,
    profile_override: str | None = None,
    record_frames: bool = False,
) -> dict:
    import cv2
    import mujoco

    xml_path, spec = _build_nav_xml(urdf_path, track, tmp_dir, platform_height_m)
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    ext = max(float(model.stat.extent), 1e-3)
    model.vis.map.znear = 0.05 / ext
    model.vis.map.zfar = 25.0 / ext
    data = mujoco.MjData(model)

    j_qpos = np.array([int(model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jn)]) for jn in JOINT_NAMES])
    j_qvel = np.array([int(model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, jn)]) for jn in JOINT_NAMES])
    act_ids = np.array([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"act_{jn}") for jn in JOINT_NAMES])
    base_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
    gyro_adr = int(model.sensor_adr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, "imu_gyro")])

    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = spec["spawn"]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[j_qpos] = DEFAULT_JOINT_POS
    mujoco.mj_forward(model, data)
    for _ in range(30):
        q, dq = data.qpos[j_qpos], data.qvel[j_qvel]
        data.ctrl[act_ids] = np.clip(KP * (DEFAULT_JOINT_POS - q) - KD * dq, -TORQUE_LIMIT, TORQUE_LIMIT)
        mujoco.mj_step(model, data)

    depth_renderer = mujoco.Renderer(model, height=DEPTH_RAW_H, width=DEPTH_RAW_W)
    depth_renderer.enable_depth_rendering()
    depth_opt = mujoco.MjvOption()
    depth_opt.geomgroup[:] = 0
    depth_opt.geomgroup[0] = 1

    def get_depth():
        depth_renderer.update_scene(data, camera="d435i_depth", scene_option=depth_opt)
        return np.asarray(depth_renderer.render(), dtype=np.float32)

    rgb_renderer = None
    rgb_opt = None
    obs_cam = None
    frames = []
    if record_frames:
        rgb_renderer = mujoco.Renderer(model, height=360, width=640)
        rgb_opt = mujoco.MjvOption()
        rgb_opt.geomgroup[:] = 0
        rgb_opt.geomgroup[0] = 1
        rgb_opt.geomgroup[1] = 1
        obs_cam = mujoco.MjvCamera()
        obs_cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        obs_cam.distance = spec["cam_dist"]
        obs_cam.elevation = -26.0
        obs_cam.azimuth = spec["cam_az"]

    profile_name = profile_override or spec["profile"]
    ctrl = ProofOnnxController(onnx_dir, num_threads=1)
    ctrl.reset(q=data.qpos[j_qpos].astype(np.float32), init_depth_norm=None)
    ctrl.update_depth_raw(get_depth())

    guard = MotorSafetyGuard(kp=KP, kd=KD)
    mapper = RollingElevationMap(local_size_m=6.0, local_res_m=0.05, global_size_m=16.0, global_res_m=0.10)
    mapper.reset((float(data.qpos[0]), float(data.qpos[1])))
    analyzer = ParkourTraversabilityAnalyzer(profile=profile_name, robot_inflation_radius_m=0.22)
    astar = GlobalAStarPlanner(cost_multiplier=2.8)
    mppi = ParkourMPPIPlanner(profile=profile_name, num_samples=256, horizon_steps=20, dt=0.10, goal_tol_m=0.35)

    goal_xy = np.array(spec["goal_xy"], dtype=np.float32)
    ood_time = spec["ood_time"]
    dt = 0.02
    substeps = int(round(dt / model.opt.timestep))
    total_steps = int(round(duration_s / dt))

    cmd_vel = np.zeros(3, dtype=np.float32)
    cmd_target = np.zeros(3, dtype=np.float32)
    max_step_cmd = np.array([1.6 * dt, 1.0 * dt, 2.0 * dt], dtype=np.float32)

    local_tmap = None
    global_path = None
    mppi_out = None
    gate_open = True
    fell = False
    guard_trip = None
    reached = False
    reach_t = None
    max_z = 0.0
    max_tilt = 0.0
    max_y_abs = 0.0
    solve_ms_list = []
    tau_est_sim = np.zeros(12, dtype=np.float32)

    for s in range(total_steps):
        t_s = s * dt
        q = data.qpos[j_qpos].astype(np.float32)
        dq = data.qvel[j_qvel].astype(np.float32)
        pos_w = data.qpos[0:3].astype(np.float32)
        w, x, y, z = [float(v) for v in data.qpos[3:7]]
        proj_g = np.array([-(2 * (x * z - w * y)), -(2 * (y * z + w * x)), -(1 - 2 * (x * x + y * y))], dtype=np.float32)
        ang_vel = data.sensordata[gyro_adr : gyro_adr + 3].astype(np.float32)
        tilt = math.degrees(math.acos(float(np.clip(-proj_g[2], -1.0, 1.0))))
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))

        max_z = max(max_z, float(pos_w[2]))
        max_tilt = max(max_tilt, tilt)
        max_y_abs = max(max_y_abs, abs(float(pos_w[1])))

        # 20 Hz calibrated D435i depth encoder update
        if (s * 2) % 5 == 0:
            if ood_time is not None and t_s >= ood_time:
                ctrl.force_depth_override(0.0)
            else:
                ctrl.update_depth_raw(get_depth())

        # 10 Hz L1 LiDAR scan + elevation map + traversability + MPPI (and 2.5 Hz global A*)
        if s % 5 == 0:
            pts_w = _scan_simulated_l1(model, data, base_bid)
            l_grid, g_grid = mapper.update(pts_w, pos_w, yaw)
            local_tmap = analyzer.analyze(l_grid, gate_open=gate_open)
            if s % 20 == 0 or global_path is None or (ood_time is not None and abs(t_s - ood_time) < 0.25):
                g_tmap = analyzer.analyze(g_grid, gate_open=gate_open)
                global_path = astar.plan(g_tmap, (float(pos_w[0]), float(pos_w[1])), (float(goal_xy[0]), float(goal_xy[1])))
            mppi_out = mppi.solve(
                robot_xy=pos_w[:2],
                robot_yaw=yaw,
                goal_xy=goal_xy,
                tmap=local_tmap,
                global_path=global_path,
            )
            solve_ms_list.append(mppi_out.solve_ms)
            cmd_target = mppi_out.cmd_vel.copy()
            if mppi_out.goal_reached and not reached:
                reached = True
                reach_t = t_s

        # Slew-rate limit commands (identical to go2_proof_deploy.py)
        cmd_vel = cmd_vel + np.clip(cmd_target - cmd_vel, -max_step_cmd, max_step_cmd)

        res = ctrl.step(ang_vel, proj_g, cmd_vel, q, dq)
        gate_open = res.gate_open
        out = guard.apply(res.q_target, q, dq, dt=dt, tau_est=tau_est_sim)
        if out.estop_reason is not None:
            guard_trip = out.estop_reason
            break

        for _ in range(substeps):
            qi, dqi = data.qpos[j_qpos], data.qvel[j_qvel]
            tau_act = np.clip(KP * (out.q_cmd - qi) - KD * dqi, -TORQUE_LIMIT, TORQUE_LIMIT)
            data.ctrl[act_ids] = tau_act
            mujoco.mj_step(model, data)
        tau_est_sim = tau_act.astype(np.float32)

        if record_frames and (s % 2 == 0):  # 25 fps video
            obs_cam.lookat[:] = [float(pos_w[0]) + 0.3, float(pos_w[1]), float(pos_w[2]) + 0.1]
            rgb_renderer.update_scene(data, camera=obs_cam, scene_option=rgb_opt)
            frame = rgb_renderer.render().copy()
            if local_tmap is not None:
                bev = _render_bev_panel(local_tmap, pos_w[:2], yaw, goal_xy, global_path, mppi_out, size_px=170)
                frame[8:178, 640 - 178 : 640 - 8] = bev
            mode_s = "VISION" if gate_open else "BLIND_OOD"
            col = (80, 255, 120) if gate_open else (255, 165, 60)
            title = f"{track}" + (f" ({int(round(platform_height_m*100))}cm)" if track == "indoor_high_platform" else "")
            cv2.rectangle(frame, (0, 0), (455, 48), (18, 22, 28), -1)
            cv2.putText(frame, f"{title} | {mode_s} | t={t_s:4.1f}s", (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.50, col, 1, cv2.LINE_AA)
            cv2.putText(
                frame,
                f"vx={cmd_vel[0]:+.2f} wz={cmd_vel[2]:+.2f} | z={pos_w[2]:.2f}m | d_goal={float(np.linalg.norm(pos_w[:2]-goal_xy)):.2f}m",
                (8, 39),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.45,
                (235, 235, 235),
                1,
                cv2.LINE_AA,
            )
            frames.append(frame)

        if float(pos_w[2]) < 0.14 or tilt > 65.0:
            fell = True
            break
        if reached and (t_s - reach_t) >= 1.2:
            break

    depth_renderer.close()
    if rgb_renderer is not None:
        rgb_renderer.close()

    final_dist = float(np.linalg.norm(data.qpos[0:2] - goal_xy))
    return {
        "track": track,
        "platform_height_m": platform_height_m if track == "indoor_high_platform" else None,
        "profile": profile_name,
        "reached": bool(reached or final_dist <= 0.40),
        "reach_time_s": round(reach_t, 2) if reach_t is not None else None,
        "final_dist_m": round(final_dist, 3),
        "final_z_m": round(float(data.qpos[2]), 3),
        "max_z_m": round(max_z, 3),
        "max_tilt_deg": round(max_tilt, 1),
        "max_y_abs_m": round(max_y_abs, 2),
        "fell": bool(fell),
        "guard_trip": guard_trip,
        "mppi_mean_ms": round(float(np.mean(solve_ms_list)) if solve_ms_list else 0.0, 2),
        "frames": frames,
    }


def main():
    p = argparse.ArgumentParser(description="MuJoCo closed-loop autonomous parkour navigation benchmark.")
    p.add_argument("--onnx_dir", type=str, default=str(_REPO_ROOT / "deploy/models/student_rssm_30deg_model_8000"))
    p.add_argument("--tracks", nargs="+", default=["indoor_wall_and_box", "indoor_high_platform", "indoor_corridor_stairs", "indoor_gate_reroute"])
    p.add_argument("--platform_heights", nargs="+", type=float, default=[0.35], help="Heights (m) to test for indoor_high_platform.")
    p.add_argument("--duration", type=float, default=16.0)
    p.add_argument("--output_video", type=str, default=None)
    p.add_argument("--output_json", type=str, default=None)
    args = p.parse_args()

    urdf_path = _REPO_ROOT / "source/proof_parkour/proof_parkour/assets/robots/unitree/Go2/urdf/go2_description/urdf/go2_description_with_camera_30_bottom_collision_iit_inertia.urdf"
    tmp_dir = pathlib.Path("/tmp/proof_nav_sim2sim") if os.name != "nt" else _REPO_ROOT / "logs/tmp_nav_sim2sim"
    tmp_dir.mkdir(parents=True, exist_ok=True)

    results = []
    videos = []
    for tr in args.tracks:
        heights = args.platform_heights if tr == "indoor_high_platform" else [0.35]
        for h in heights:
            res = run_nav_track(
                track=tr,
                onnx_dir=pathlib.Path(args.onnx_dir),
                urdf_path=urdf_path,
                tmp_dir=tmp_dir,
                duration_s=args.duration,
                platform_height_m=h,
                record_frames=bool(args.output_video),
            )
            f = res.pop("frames")
            if args.output_video:
                videos.append(f)
            results.append(res)
            tag = f"{tr}({int(round(h*100))}cm)" if tr == "indoor_high_platform" else tr
            print(
                f"[{tag:28s}] reached={str(res['reached']):5s} t={str(res['reach_time_s']):>5s}s | "
                f"d={res['final_dist_m']:.2f}m z={res['final_z_m']:.2f}m(max {res['max_z_m']:.2f}m) | "
                f"tilt={res['max_tilt_deg']:4.1f}deg fell={str(res['fell']):5s} guard={res['guard_trip']} | "
                f"mppi={res['mppi_mean_ms']:.1f}ms max|y|={res['max_y_abs_m']:.2f}m"
            )

    if args.output_video and videos:
        import imageio.v2 as imageio

        n_tiles = min(4, len(videos))
        max_len = max(len(v) for v in videos[:n_tiles])
        writer = imageio.get_writer(
            args.output_video,
            fps=25,
            codec="libx264",
            ffmpeg_params=["-threads", "4", "-preset", "fast", "-movflags", "+faststart", "-pix_fmt", "yuv420p"],
        )
        for i in range(max_len):
            tiles = [videos[k][min(i, len(videos[k]) - 1)] for k in range(n_tiles)]
            while len(tiles) < 4:
                tiles.append(np.zeros_like(tiles[0]))
            top = np.concatenate([tiles[0], tiles[1]], axis=1)
            bot = np.concatenate([tiles[2], tiles[3]], axis=1)
            writer.append_data(np.concatenate([top, bot], axis=0))
        writer.close()
        print(f"[VIDEO] Saved 2x2 autonomous parkour navigation video -> {args.output_video}")

    if args.output_json:
        pathlib.Path(args.output_json).write_text(json.dumps(results, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
