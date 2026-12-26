#!/usr/bin/env python3
"""ROS 2 High-Level Parkour-Aware & Gate-Aware Autonomy Node (Python 3.8+ / Foxy & Humble).

Bridges 3D SLAM (`Point-LIO` / `dfloreaa/point_lio_ros2`) + RViz2/Foxglove Goal Pose
-> `deploy/nav/` -> Loopback UDP (`127.0.0.1:15001/15002`) -> Real-Time 50 Hz
`deploy/go2_proof_deploy.py --nav_udp`.

GO2 L1 EXTRINSIC & UPRIGHT WORLD ALIGNMENT:
  Live Go2 EDU hardware calibration (Sections 10-12) proved:
    1) `/utlidar/cloud` and `/utlidar/imu` 250 Hz gyroscope are co-aligned in the
       physical upside-down chin-mounted L1 frame: forward-downward tilt ~13.5 deg
       (URDF 15.09 deg) + cable-routing twist -133.1 deg around L1 +Z.
    2) Because Point-LIO runs in gyro+LiDAR mode (`gravity_align: false`,
       `satu_acc: 0.0`), Point-LIO's `lio` origin equals the initial L1 pose at t=0
       (when Go2 lies on the floor at body pitch ~ -6.0 deg, or 0 deg if standing).
    3) Therefore this node maps BOTH `/aft_mapped_to_init` AND `/cloud_registered`
       into a gravity-upright, forward-facing world frame `odom`:
         R_base_radar = R_y(180 - mount_tilt) @ R_z(mount_twist)
         R_world_lio  = R_y(init_body_pitch) @ R_base_radar
         t_world_lio  = R_y(init_body_pitch) @ t_base_radar
         T_world_base = T_world_lio @ T_lio_radar @ inv(T_base_radar)
         p_world      = R_world_lio @ p_lio + t_world_lio
       So at t=0 base sits at (0,0,0), standing up increases +Z by ~+0.22 m,
       walking forward increases +X, and right/left turns change yaw -/+90 deg!

Topics Subscribed:
  - `/aft_mapped_to_init` (nav_msgs/Odometry, from Point-LIO)
  - `/cloud_registered`   (sensor_msgs/PointCloud2, gravity-aligned odom 3D cloud)
  - `/goal_pose`          (geometry_msgs/PoseStamped, clicked in RViz2 / Foxglove)

Topics Published (RViz2 / Foxglove visualization):
  - `/nav/base_odom`           (nav_msgs/Odometry, upright Go2 base pose in odom)
  - `/nav/traversability_grid` (nav_msgs/OccupancyGrid: 0=flat, 25/50/75=Tier1/2/3, 100=lethal, -1=unknown)
  - `/nav/global_path`         (nav_msgs/Path)
  - `/nav/mppi_path`           (nav_msgs/Path)
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import socket
import sys
import time

import numpy as np

_REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from deploy.nav.elevation_map import RollingElevationMap
from deploy.nav.global_astar import GlobalAStarPlanner
from deploy.nav.mppi_planner import ParkourMPPIPlanner
from deploy.nav.traversability import (
    TIER_FLAT,
    TIER_HIGH_PARKOUR,
    TIER_LETHAL,
    TIER_LOW_STEP,
    TIER_MED_PARKOUR,
    ParkourTraversabilityAnalyzer,
)

# Default Go2 chin lever-arm & calibrated L1 orientation (verified in Sections 10-12):
#   t_base_radar: +0.28945 m forward (+X), 0.0 m lateral, -0.046825 m below base (-Z).
#   mount_tilt  : 13.5 deg forward-downward upside-down mount (180 - 13.5 = 166.5 deg pitch).
#   mount_twist : -133.1 deg cable-routing rotation around L1 +Z (azimuth -46.9 deg).
#   init_pitch  : -6.0 deg nose-up Go2 torso pitch when Point-LIO starts while lying on floor.
DEFAULT_RADAR_XYZ = (0.28945, 0.0, -0.046825)
DEFAULT_RADAR_RPY_DEG = (0.0, 0.0, 0.0)
DEFAULT_MOUNT_TILT_DEG = 13.5
DEFAULT_MOUNT_TWIST_DEG = -133.1
DEFAULT_INIT_BODY_PITCH_DEG = -6.0


def _parse_vec3(spec: str, name: str) -> tuple[float, float, float]:
    parts = [s.strip() for s in str(spec).split(",") if s.strip() != ""]
    if len(parts) != 3:
        raise ValueError(f"{name} must have 3 comma-separated floats, got {spec!r}")
    return float(parts[0]), float(parts[1]), float(parts[2])


def _rpy_deg_to_rot(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Standard ROS/URDF intrinsic ZYX rotation matrix R = Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
    rr, rp, ry = math.radians(roll_deg), math.radians(pitch_deg), math.radians(yaw_deg)
    cr, sr = math.cos(rr), math.sin(rr)
    cp, sp = math.cos(rp), math.sin(rp)
    cy, sy = math.cos(ry), math.sin(ry)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=np.float64)
    ry_m = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return rz @ ry_m @ rx


def _rot_to_rpy_deg(r: np.ndarray) -> tuple[float, float, float]:
    """Extract (roll, pitch, yaw) in degrees from 3x3 rotation matrix (ZYX convention)."""
    sy = -float(r[2, 0])
    sy = max(-1.0, min(1.0, sy))
    pitch = math.asin(sy)
    if abs(abs(sy) - 1.0) > 1e-6:
        roll = math.atan2(float(r[2, 1]), float(r[2, 2]))
        yaw = math.atan2(float(r[1, 0]), float(r[0, 0]))
    else:
        roll = 0.0
        yaw = math.atan2(-float(r[0, 1]), float(r[1, 1]))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _quat_xyzw_to_rot(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _rot_to_quat_xyzw(r: np.ndarray) -> tuple[float, float, float, float]:
    tr = float(r[0, 0] + r[1, 1] + r[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)


def make_go2_chin_transforms(
    *,
    radar_xyz: tuple[float, float, float] = DEFAULT_RADAR_XYZ,
    mount_tilt_deg: float = DEFAULT_MOUNT_TILT_DEG,
    mount_twist_deg: float = DEFAULT_MOUNT_TWIST_DEG,
    init_body_pitch_deg: float = DEFAULT_INIT_BODY_PITCH_DEG,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Return (R_base_radar, t_base_radar, R_world_lio, t_world_lio) for gyro+LiDAR Point-LIO.

    R_base_radar = R_y(180 - mount_tilt) @ R_z(mount_twist) maps vectors from raw upside-down
    twisted L1 frame into upright Go2 base_link (+X forward, +Y left, +Z up).
    R_world_lio  = R_y(init_body_pitch) @ R_base_radar accounts for Go2's initial torso pitch
    (typically -6.0 deg nose-up when lying flat on the floor, or 0.0 deg when standing).
    """
    r_br = _rpy_deg_to_rot(0.0, 180.0 - float(mount_tilt_deg), 0.0) @ _rpy_deg_to_rot(0.0, 0.0, float(mount_twist_deg))
    t_br = np.array([radar_xyz[0], radar_xyz[1], radar_xyz[2]], dtype=np.float64)
    r_init = _rpy_deg_to_rot(0.0, float(init_body_pitch_deg), 0.0)
    r_wl = r_init @ r_br
    t_wl = r_init @ t_br
    return r_br, t_br, r_wl, t_wl


def make_base_to_radar(
    xyz: tuple[float, float, float] = DEFAULT_RADAR_XYZ,
    rpy_deg: tuple[float, float, float] = DEFAULT_RADAR_RPY_DEG,
) -> tuple[np.ndarray, np.ndarray]:
    """Return (R_base_radar, t_base_radar) from configurable xyz (m) and rpy (deg)."""
    r_br = _rpy_deg_to_rot(rpy_deg[0], rpy_deg[1], rpy_deg[2])
    t_br = np.array([xyz[0], xyz[1], xyz[2]], dtype=np.float64)
    return r_br, t_br


def radar_pose_to_base_pose(
    pos_lio_radar: np.ndarray,
    quat_xyzw_radar: tuple[float, float, float, float],
    *,
    r_base_radar: np.ndarray | None = None,
    t_base_radar: np.ndarray | None = None,
    r_world_lio: np.ndarray | None = None,
    t_world_lio: np.ndarray | None = None,
    apply_go2_extrinsic: bool = True,
) -> tuple[np.ndarray, tuple[float, float, float, float], float]:
    """Convert Point-LIO sensor pose T_lio_radar -> upright Go2 T_world_base.

    General conjugation (supports both gravity-aligned LIO where T_world_lio=I and
    gyro+LiDAR LIO where T_world_lio=T_world_base(0) @ T_base_radar):
      R_world_base = R_world_lio @ R_lio_radar @ R_base_radar.T
      t_world_base = R_world_lio @ t_lio_radar + t_world_lio - R_world_base @ t_base_radar
    """
    p_lr = np.asarray(pos_lio_radar, dtype=np.float64).reshape(3)
    r_lr = _quat_xyzw_to_rot(*quat_xyzw_radar)
    if not apply_go2_extrinsic:
        yaw = math.atan2(float(r_lr[1, 0]), float(r_lr[0, 0]))
        return p_lr.astype(np.float32), quat_xyzw_radar, float(yaw)

    if r_base_radar is None or t_base_radar is None:
        r_br, t_br = make_base_to_radar()
    else:
        r_br, t_br = r_base_radar, t_base_radar

    r_wl = np.eye(3, dtype=np.float64) if r_world_lio is None else r_world_lio
    t_wl = np.zeros(3, dtype=np.float64) if t_world_lio is None else t_world_lio

    r_wb = r_wl @ r_lr @ r_br.T
    p_wb = r_wl @ p_lr + t_wl - r_wb @ t_br
    yaw = math.atan2(float(r_wb[1, 0]), float(r_wb[0, 0]))
    q_wb = _rot_to_quat_xyzw(r_wb)
    return p_wb.astype(np.float32), q_wb, float(yaw)


def transform_cloud_to_world(
    pts_lio: np.ndarray,
    r_world_lio: np.ndarray | None,
    t_world_lio: np.ndarray | None,
) -> np.ndarray:
    """Transform (N, 3) float32 point cloud from Point-LIO `lio` frame into upright `odom` frame."""
    if pts_lio.shape[0] == 0 or r_world_lio is None:
        return pts_lio
    r32 = np.asarray(r_world_lio, dtype=np.float32)
    t32 = np.zeros(3, dtype=np.float32) if t_world_lio is None else np.asarray(t_world_lio, dtype=np.float32)
    return (pts_lio @ r32.T + t32[None, :]).astype(np.float32)


def unpack_pointcloud2_xyz(msg) -> np.ndarray:
    """Fast vectorized PointCloud2 -> (N, 3) float32 XYZ extraction (Foxy & Humble safe)."""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts == 0 or not msg.data:
        return np.zeros((0, 3), dtype=np.float32)

    offsets = {}
    for f in msg.fields:
        if f.name in ("x", "y", "z"):
            offsets[f.name] = int(f.offset)
    if len(offsets) < 3:
        return np.zeros((0, 3), dtype=np.float32)

    step = int(msg.point_step)
    raw = bytes(msg.data)
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4", "<f4", "<f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": step,
        }
    )
    arr = np.frombuffer(raw, dtype=dtype, count=n_pts)
    return np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32)


def summarize_raw_cloud_stats(msg, blind_m: float = 0.35) -> tuple[int, int, float]:
    """Lightweight (<0.05 ms) raw `/utlidar/cloud` health probe: (n_total, n_gt_blind, max_pt_time_s)."""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts == 0 or not msg.data:
        return 0, 0, 0.0

    offsets = {}
    for f in msg.fields:
        if f.name in ("x", "y", "z", "time"):
            offsets[f.name] = int(f.offset)
    if not all(k in offsets for k in ("x", "y", "z")):
        return n_pts, 0, 0.0

    names = ["x", "y", "z"]
    fmts = ["<f4", "<f4", "<f4"]
    offs = [offsets["x"], offsets["y"], offsets["z"]]
    has_t = "time" in offsets
    if has_t:
        names.append("time")
        fmts.append("<f4")
        offs.append(offsets["time"])
    dt = np.dtype({"names": names, "formats": fmts, "offsets": offs, "itemsize": int(msg.point_step)})
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=n_pts)
    r2 = arr["x"] * arr["x"] + arr["y"] * arr["y"] + arr["z"] * arr["z"]
    n_gt = int(np.count_nonzero(np.isfinite(r2) & (r2 > (blind_m * blind_m))))
    tmax = 0.0
    if has_t:
        tv = arr["time"]
        fin = tv[np.isfinite(tv)]
        if fin.size > 0:
            tmax = float(np.max(fin))
    return n_pts, n_gt, tmax


class SlamHealthGuard:
    """Detect SLAM stalls (>0.5 s) or teleport jumps (>0.8 m/scan) and block autonomous cmd_vel."""

    def __init__(self, stale_timeout_s: float = 0.50, max_jump_m: float = 0.80) -> None:
        self.stale_timeout_s = float(stale_timeout_s)
        self.max_jump_m = float(max_jump_m)
        self.last_odom_mono: float = 0.0
        self.last_pos: np.ndarray | None = None
        self.fault_latched: bool = False
        self.fault_reason: str = ""
        self.last_step_jump_m: float = 0.0

    def update(self, pos_xyz: np.ndarray, now_mono: float) -> tuple[bool, str]:
        p = np.asarray(pos_xyz, dtype=np.float64).reshape(3)
        if not np.all(np.isfinite(p)):
            self.fault_latched = True
            self.fault_reason = "nonfinite_pose"
            return False, self.fault_reason
        if self.last_pos is not None:
            jump = float(np.linalg.norm(p - self.last_pos))
            self.last_step_jump_m = jump
            if jump > self.max_jump_m:
                self.fault_latched = True
                self.fault_reason = f"pose_jump({jump:.2f}m>{self.max_jump_m:.2f}m)"
        self.last_pos = p.copy()
        self.last_odom_mono = float(now_mono)
        if self.fault_latched:
            return False, self.fault_reason
        return True, ""

    def check_fresh(self, now_mono: float) -> tuple[bool, str]:
        if self.fault_latched:
            return False, self.fault_reason
        if self.last_odom_mono <= 0.0:
            return False, "no_odom_yet"
        age = float(now_mono) - self.last_odom_mono
        if age > self.stale_timeout_s:
            return False, f"odom_stale({age * 1000.0:.0f}ms)"
        return True, ""


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def run_offline_self_test() -> None:
    """Verify upright Go2 chin conjugation, cloud alignment, and legacy modes."""
    # Case 1: Gyro+LiDAR calibrated Go2 chin conjugation at t=0 (lying pitch -6 deg) -> base sits at exact origin!
    r_br, t_br, r_wl, t_wl = make_go2_chin_transforms(
        radar_xyz=DEFAULT_RADAR_XYZ,
        mount_tilt_deg=DEFAULT_MOUNT_TILT_DEG,
        mount_twist_deg=DEFAULT_MOUNT_TWIST_DEG,
        init_body_pitch_deg=DEFAULT_INIT_BODY_PITCH_DEG,
    )
    pb0, qb0, yaw0 = radar_pose_to_base_pose(
        np.zeros(3), (0.0, 0.0, 0.0, 1.0), r_base_radar=r_br, t_base_radar=t_br, r_world_lio=r_wl, t_world_lio=t_wl
    )
    r0, p0, y0 = _rot_to_rpy_deg(_quat_xyzw_to_rot(*qb0))
    assert np.allclose(pb0, [0.0, 0.0, 0.0], atol=1e-5), f"Case 1 origin failed: {pb0}"
    assert abs(r0) < 1e-4 and abs(p0 - DEFAULT_INIT_BODY_PITCH_DEG) < 1e-4 and abs(y0) < 1e-4, (r0, p0, y0)

    # Case 2: Standing up +0.22 m vertically AND leveling torso from -6 deg to 0 deg
    r_wb_stand = np.eye(3, dtype=np.float64)
    p_wb_stand = np.array([0.0, 0.0, 0.22], dtype=np.float64)
    # T_lio_radar = inv(T_world_lio) @ T_world_base @ T_base_radar
    r_lr_stand = r_wl.T @ r_wb_stand @ r_br
    p_lr_stand = r_wl.T @ (p_wb_stand + r_wb_stand @ t_br - t_wl)
    pb_s, qb_s, yaw_s = radar_pose_to_base_pose(
        p_lr_stand, _rot_to_quat_xyzw(r_lr_stand), r_base_radar=r_br, t_base_radar=t_br, r_world_lio=r_wl, t_world_lio=t_wl
    )
    assert np.allclose(pb_s, [0.0, 0.0, 0.22], atol=1e-5), f"Case 2 stand failed: {pb_s}"
    assert np.allclose(_quat_xyzw_to_rot(*qb_s), np.eye(3), atol=1e-5) and abs(yaw_s) < 1e-5

    # Case 3: Walking +1.2 m forward and turning RIGHT -90 deg CW while standing level
    r_wb_turn = _rpy_deg_to_rot(0.0, 0.0, -90.0)
    p_wb_turn = np.array([1.2, 0.0, 0.22], dtype=np.float64)
    r_lr_turn = r_wl.T @ r_wb_turn @ r_br
    p_lr_turn = r_wl.T @ (p_wb_turn + r_wb_turn @ t_br - t_wl)
    pb_t, qb_t, yaw_t = radar_pose_to_base_pose(
        p_lr_turn, _rot_to_quat_xyzw(r_lr_turn), r_base_radar=r_br, t_base_radar=t_br, r_world_lio=r_wl, t_world_lio=t_wl
    )
    rt, pt, yt = _rot_to_rpy_deg(_quat_xyzw_to_rot(*qb_t))
    assert np.allclose(pb_t, [1.2, 0.0, 0.22], atol=1e-5), f"Case 3 walk+turn failed: {pb_t}"
    assert abs(rt) < 1e-4 and abs(pt) < 1e-4 and abs(yt - (-90.0)) < 1e-4 and abs(math.degrees(yaw_t) + 90.0) < 1e-4

    # Case 4: Cloud transform maps upside-down L1 floor point -> upright negative Z below base!
    # A real point on the floor at world (1.0, 0.0, -0.10) expressed in initial L1 frame:
    p_floor_world = np.array([[1.0, 0.0, -0.10], [2.0, 0.5, +0.80]], dtype=np.float64)
    p_floor_lio = ((p_floor_world - t_wl[None, :]) @ r_wl).astype(np.float32)
    p_back = transform_cloud_to_world(p_floor_lio, r_wl, t_wl)
    assert np.allclose(p_back, p_floor_world, atol=1e-4), f"Case 4 cloud failed: {p_back}"

    # Case 5: Verify real Section 12.1 right-turn gyro axis (-18.0, +19.2, +112.1) deg maps to pure -115 deg yaw!
    w_base = r_br @ np.array([-18.0, +19.2, +112.1], dtype=np.float64)
    assert abs(w_base[0]) < 1.5 and abs(w_base[1]) < 1.5 and w_base[2] < -114.0, f"Case 5 real gyro failed: {w_base}"

    # Case 6: Passthrough (apply_go2_extrinsic=False)
    pb6, _, yaw6 = radar_pose_to_base_pose(np.array([1.2, -0.4, 0.25]), (0.0, 0.0, 0.0, 1.0), apply_go2_extrinsic=False)
    assert np.allclose(pb6, [1.2, -0.4, 0.25], atol=1e-5) and abs(yaw6) < 1e-5

    # Case 7: SlamHealthGuard normal updates + stale odom timeout
    guard = SlamHealthGuard(stale_timeout_s=0.50, max_jump_m=0.80)
    ok_a, _ = guard.update(np.array([0.0, 0.0, 0.28]), 10.00)
    ok_b, _ = guard.update(np.array([0.05, 0.0, 0.28]), 10.07)
    ok_fresh, _ = guard.check_fresh(10.20)
    ok_stale, r_stale = guard.check_fresh(10.70)
    assert ok_a and ok_b and ok_fresh and (not ok_stale) and ("odom_stale" in r_stale), (ok_a, ok_b, ok_fresh, ok_stale, r_stale)

    # Case 8: SlamHealthGuard single-step teleport jump latches fault permanently
    ok_jump, r_jump = guard.update(np.array([0.05, 0.0, 4.20]), 11.00)
    ok_after, r_after = guard.check_fresh(11.05)
    assert (not ok_jump) and ("pose_jump" in r_jump) and (not ok_after) and ("pose_jump" in r_after), (ok_jump, r_jump, ok_after)
    print("ROS2_NAV_NODE EXTRINSIC & HEALTH SELF-TEST (8/8): PASS")


def main():
    p = argparse.ArgumentParser(description="ROS 2 Parkour-Aware & Gate-Aware Navigation Node for Go2 EDU.")
    p.add_argument("--self_test", action="store_true", help="Run offline extrinsic inversion unit test and exit.")
    p.add_argument("--profile", type=str, default="conservative", choices=["conservative", "standard", "aggressive"])
    p.add_argument("--odom_topic", type=str, default="/aft_mapped_to_init", help="Point-LIO odometry topic.")
    p.add_argument("--cloud_topic", type=str, default="/cloud_registered", help="Point-LIO registered 3D cloud topic.")
    p.add_argument("--raw_cloud_topic", type=str, default="/utlidar/cloud", help="Raw L1 cloud topic for 1s health diagnostics (empty to disable).")
    p.add_argument("--goal_topic", type=str, default="/goal_pose", help="Target goal PoseStamped topic.")
    p.add_argument(
        "--radar_xyz",
        type=str,
        default="0.28945,0.0,-0.046825",
        help="Base->radar translation x,y,z (m) in upright base frame (default Go2 chin).",
    )
    p.add_argument(
        "--radar_mount_tilt_deg",
        type=float,
        default=DEFAULT_MOUNT_TILT_DEG,
        help="Go2 chin upside-down L1 forward tilt in deg (calibrated 13.5 deg).",
    )
    p.add_argument(
        "--radar_mount_twist_deg",
        type=float,
        default=DEFAULT_MOUNT_TWIST_DEG,
        help="Go2 chin L1 twist around sensor +Z in deg (calibrated -133.1 deg).",
    )
    p.add_argument(
        "--init_body_pitch_deg",
        type=float,
        default=DEFAULT_INIT_BODY_PITCH_DEG,
        help="Go2 initial torso pitch in deg when Point-LIO initializes (-6.0 lying, 0.0 standing).",
    )
    p.add_argument(
        "--no_lio_world_align",
        action="store_true",
        help="Use legacy gravity-aligned Point-LIO mode (T_world_lio=I) with --radar_rpy_deg instead of chin world conjugation.",
    )
    p.add_argument(
        "--radar_rpy_deg",
        type=str,
        default="0.0,0.0,0.0",
        help="Only used with --no_lio_world_align: Base->radar roll,pitch,yaw (deg).",
    )
    p.add_argument(
        "--no_go2_radar_extrinsic",
        action="store_true",
        help="Disable base->radar lever-arm/rotation transform completely (raw odom & cloud passthrough).",
    )
    p.add_argument("--slam_only", action="store_true", help="Read-only SLAM monitor mode: log upright base pose & map, NEVER send non-zero cmd_vel.")
    p.add_argument("--nav_tx_port", type=int, default=15001, help="UDP port to send cmd_vel to go2_proof_deploy.py.")
    p.add_argument("--nav_rx_port", type=int, default=15002, help="UDP port to receive PROOF status (gate_open).")
    p.add_argument("--rate_hz", type=float, default=15.0)
    args, ros_args = p.parse_known_args()

    if args.self_test:
        run_offline_self_test()
        return

    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import TransformBroadcaster

    class ParkourNavNode(Node):
        def __init__(self) -> None:
            super().__init__("proof_parkour_nav")
            self.mapper = RollingElevationMap(local_size_m=6.0, local_res_m=0.05, global_size_m=16.0, global_res_m=0.10)
            self.analyzer = ParkourTraversabilityAnalyzer(profile=args.profile, robot_inflation_radius_m=0.24)
            self.astar = GlobalAStarPlanner(cost_multiplier=2.8)
            self.mppi = ParkourMPPIPlanner(profile=args.profile, num_samples=256, horizon_steps=20, dt=0.10)

            self.apply_extrinsic = not bool(args.no_go2_radar_extrinsic)
            self.lio_world_align = self.apply_extrinsic and (not bool(args.no_lio_world_align))
            self.radar_xyz = _parse_vec3(args.radar_xyz, "--radar_xyz")
            if self.lio_world_align:
                (
                    self.r_base_radar,
                    self.t_base_radar,
                    self.r_world_lio,
                    self.t_world_lio,
                ) = make_go2_chin_transforms(
                    radar_xyz=self.radar_xyz,
                    mount_tilt_deg=float(args.radar_mount_tilt_deg),
                    mount_twist_deg=float(args.radar_mount_twist_deg),
                    init_body_pitch_deg=float(args.init_body_pitch_deg),
                )
            else:
                self.radar_rpy_deg = _parse_vec3(args.radar_rpy_deg, "--radar_rpy_deg")
                self.r_base_radar, self.t_base_radar = make_base_to_radar(self.radar_xyz, self.radar_rpy_deg)
                self.r_world_lio, self.t_world_lio = None, None
            self.slam_only = bool(args.slam_only)
            self.raw_radar_pos = np.zeros(3, dtype=np.float32)
            self.raw_radar_rpy_deg = (0.0, 0.0, 0.0)
            self.robot_pos = np.array([0.0, 0.0, 0.34], dtype=np.float32)
            self.robot_quat = (0.0, 0.0, 0.0, 1.0)
            self.robot_rpy_deg = (0.0, 0.0, 0.0)
            self.robot_yaw = 0.0
            self.init_pos = None
            self.has_odom = False
            self.odom_msgs = 0
            self.cloud_msgs = 0
            self.raw_cloud_msgs = 0
            self.raw_cloud_last_pts = 0
            self.raw_cloud_last_gt = 0
            self.raw_cloud_last_tmax = 0.0
            self.t_start = time.monotonic()
            self._win_t = self.t_start
            self._win_odom = 0
            self._win_cloud = 0
            self._win_raw_cloud = 0
            self.slam_guard = SlamHealthGuard(stale_timeout_s=0.50, max_jump_m=0.80)
            self._last_fault_log_t = 0.0

            self.goal_xy = None
            self.goal_yaw = None
            self._goal_reached_announced = False
            self.latest_cloud = np.zeros((0, 3), dtype=np.float32)
            self.global_path = None
            self.gate_open = True
            self.seq = 0
            self.tick_cnt = 0

            # Loopback UDP sockets to/from go2_proof_deploy.py
            self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.tx_sock.setblocking(False)
            self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.rx_sock.bind(("127.0.0.1", int(args.nav_rx_port)))
            self.rx_sock.setblocking(False)

            # Use BEST_EFFORT depth=20 so we seamlessly receive both RELIABLE & BEST_EFFORT without burst drops.
            # Only subscribe to raw `/utlidar/cloud` in `--slam_only` diagnostic mode to save eth10 DDS bandwidth in full_nav!
            sensor_qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Odometry, args.odom_topic, self._on_odom, sensor_qos)
            self.create_subscription(PointCloud2, args.cloud_topic, self._on_cloud, sensor_qos)
            if self.slam_only and str(args.raw_cloud_topic).strip():
                self.create_subscription(PointCloud2, str(args.raw_cloud_topic).strip(), self._on_raw_cloud, sensor_qos)
            self.create_subscription(PoseStamped, args.goal_topic, self._on_goal, 10)

            self.pub_base_odom = self.create_publisher(Odometry, "/nav/base_odom", 10)
            self.pub_grid = self.create_publisher(OccupancyGrid, "/nav/traversability_grid", 5)
            self.pub_gpath = self.create_publisher(Path, "/nav/global_path", 5)
            self.pub_mpath = self.create_publisher(Path, "/nav/mppi_path", 5)
            self.tf_br = TransformBroadcaster(self)

            self.create_timer(1.0 / max(args.rate_hz, 1.0), self._on_timer)
            self.get_logger().info(
                f"PROOF ParkourNavNode ready (profile={args.profile}, slam_only={self.slam_only}, "
                f"lio_world_align={self.lio_world_align}, tilt={args.radar_mount_tilt_deg}deg, "
                f"twist={args.radar_mount_twist_deg}deg, init_pitch={args.init_body_pitch_deg}deg, "
                f"odom={args.odom_topic}, cloud={args.cloud_topic})"
            )

        def _on_odom(self, msg: Odometry) -> None:
            self.odom_msgs += 1
            p_ = msg.pose.pose.position
            q_ = msg.pose.pose.orientation
            p_raw = np.array([float(p_.x), float(p_.y), float(p_.z)], dtype=np.float64)
            q_raw = (float(q_.x), float(q_.y), float(q_.z), float(q_.w))
            self.raw_radar_pos = p_raw.astype(np.float32)
            self.raw_radar_rpy_deg = _rot_to_rpy_deg(_quat_xyzw_to_rot(*q_raw))
            pb, qb, yaw = radar_pose_to_base_pose(
                p_raw,
                q_raw,
                r_base_radar=self.r_base_radar,
                t_base_radar=self.t_base_radar,
                r_world_lio=self.r_world_lio,
                t_world_lio=self.t_world_lio,
                apply_go2_extrinsic=self.apply_extrinsic,
            )
            self.robot_pos = pb
            self.robot_quat = qb
            self.robot_rpy_deg = _rot_to_rpy_deg(_quat_xyzw_to_rot(*qb))
            self.robot_yaw = yaw
            ok_g, g_reason = self.slam_guard.update(pb, time.monotonic())
            if not ok_g:
                now_m = time.monotonic()
                if now_m - self._last_fault_log_t > 1.0:
                    self._last_fault_log_t = now_m
                    self.get_logger().error(f"[SLAM_FAULT] {g_reason} -> blocking autonomous nav cmd_vel!")
            if not self.has_odom:
                self.init_pos = pb.copy()
                self.mapper.reset((float(pb[0]), float(pb[1])))
                self.has_odom = True

            # Publish upright Go2 base odometry & TF for RViz2/Foxglove
            bo = Odometry()
            bo.header.stamp = msg.header.stamp
            bo.header.frame_id = "odom"
            bo.child_frame_id = "base_link"
            bo.pose.pose.position.x = float(pb[0])
            bo.pose.pose.position.y = float(pb[1])
            bo.pose.pose.position.z = float(pb[2])
            bo.pose.pose.orientation.x = qb[0]
            bo.pose.pose.orientation.y = qb[1]
            bo.pose.pose.orientation.z = qb[2]
            bo.pose.pose.orientation.w = qb[3]
            self.pub_base_odom.publish(bo)

            tf = TransformStamped()
            tf.header.stamp = msg.header.stamp
            tf.header.frame_id = "odom"
            tf.child_frame_id = "base_link"
            tf.transform.translation.x = float(pb[0])
            tf.transform.translation.y = float(pb[1])
            tf.transform.translation.z = float(pb[2])
            tf.transform.rotation.x = qb[0]
            tf.transform.rotation.y = qb[1]
            tf.transform.rotation.z = qb[2]
            tf.transform.rotation.w = qb[3]
            self.tf_br.sendTransform(tf)

        def _on_cloud(self, msg: PointCloud2) -> None:
            self.cloud_msgs += 1
            pts_lio = unpack_pointcloud2_xyz(msg)
            self.latest_cloud = transform_cloud_to_world(pts_lio, self.r_world_lio, self.t_world_lio)

        def _on_raw_cloud(self, msg: PointCloud2) -> None:
            self.raw_cloud_msgs += 1
            # Only unpack full point stats every 5th scan (~3 Hz) to keep eth10/CPU overhead negligible (<0.05%)
            if self.raw_cloud_msgs == 1 or (self.raw_cloud_msgs % 5 == 0):
                n_tot, n_gt, tmax = summarize_raw_cloud_stats(msg, blind_m=0.35)
                self.raw_cloud_last_pts = n_tot
                self.raw_cloud_last_gt = n_gt
                self.raw_cloud_last_tmax = tmax

        def _on_goal(self, msg: PoseStamped) -> None:
            p_ = msg.pose.position
            q_ = msg.pose.orientation
            self.goal_xy = np.array([float(p_.x), float(p_.y)], dtype=np.float32)
            self.goal_yaw = quat_to_yaw(float(q_.x), float(q_.y), float(q_.z), float(q_.w))
            self._goal_reached_announced = False
            self.global_path = None
            self.mppi.reset()
            self.get_logger().info(f"New goal received: ({p_.x:.2f}, {p_.y:.2f}), yaw={math.degrees(self.goal_yaw):.1f} deg")

        def _poll_lowlevel_status(self) -> None:
            while True:
                try:
                    raw, _ = self.rx_sock.recvfrom(2048)
                except BlockingIOError:
                    break
                except OSError:
                    break
                try:
                    st = json.loads(raw.decode("utf-8"))
                    prev_gate = self.gate_open
                    self.gate_open = bool(st.get("gate_open", True))
                    if self.gate_open != prev_gate:
                        self.global_path = None
                        self.get_logger().warn(f"PROOF gate changed -> gate_open={self.gate_open}; triggering instant reroute!")
                except Exception:
                    continue

        def _send_cmd(self, nav_active: bool, cmd_vel: np.ndarray) -> None:
            if self.slam_only:
                nav_active = False
                cmd_vel = np.zeros(3, dtype=np.float32)
            self.seq += 1
            payload = {
                "seq": self.seq,
                "ts": time.monotonic(),
                "nav_active": bool(nav_active),
                "vx": round(float(cmd_vel[0]), 4),
                "vy": round(float(cmd_vel[1]), 4),
                "wz": round(float(cmd_vel[2]), 4),
            }
            try:
                self.tx_sock.sendto(json.dumps(payload, separators=(",", ":")).encode("utf-8"), ("127.0.0.1", int(args.nav_tx_port)))
            except OSError:
                pass

        def _publish_viz(self, tmap, global_path, mppi_out) -> None:
            now_msg = self.get_clock().now().to_msg()
            og = OccupancyGrid()
            og.header.stamp = now_msg
            og.header.frame_id = "odom"
            nx, ny = tmap.tier.shape
            og.info.resolution = float(tmap.resolution)
            og.info.width = nx
            og.info.height = ny
            og.info.origin.position.x = float(tmap.origin_x)
            og.info.origin.position.y = float(tmap.origin_y)
            og.info.origin.orientation.w = 1.0

            grid_val = np.full((nx, ny), -1, dtype=np.int8)
            grid_val[tmap.tier == TIER_FLAT] = 0
            grid_val[tmap.tier == TIER_LOW_STEP] = 25
            grid_val[tmap.tier == TIER_MED_PARKOUR] = 50
            grid_val[tmap.tier == TIER_HIGH_PARKOUR] = 75
            grid_val[tmap.lethal] = 100
            og.data = grid_val.T.ravel().tolist()
            self.pub_grid.publish(og)

            def _make_path(pts_xy: np.ndarray) -> Path:
                pm = Path()
                pm.header.stamp = now_msg
                pm.header.frame_id = "odom"
                for pt in pts_xy:
                    ps = PoseStamped()
                    ps.header = pm.header
                    ps.pose.position.x = float(pt[0])
                    ps.pose.position.y = float(pt[1])
                    ps.pose.orientation.w = 1.0
                    pm.poses.append(ps)
                return pm

            if global_path is not None and global_path.shape[0] >= 2:
                self.pub_gpath.publish(_make_path(global_path))
            if mppi_out is not None:
                self.pub_mpath.publish(_make_path(mppi_out.best_traj[:, :2]))

        def _on_timer(self) -> None:
            self._poll_lowlevel_status()
            if not self.has_odom:
                self._send_cmd(False, np.zeros(3, dtype=np.float32))
                return

            l_grid, g_grid = self.mapper.update(self.latest_cloud, self.robot_pos, self.robot_yaw)
            local_tmap = self.analyzer.analyze(l_grid, gate_open=self.gate_open)

            if self.slam_only or self.goal_xy is None:
                self._send_cmd(False, np.zeros(3, dtype=np.float32))
                now_chk = time.monotonic()
                ok_s, reason_s = self.slam_guard.check_fresh(now_chk)
                if not ok_s and (now_chk - self._last_fault_log_t > 1.0):
                    self._last_fault_log_t = now_chk
                    self.get_logger().error(f"[SLAM_FAULT] {reason_s} (slam_only={self.slam_only})")
                if self.tick_cnt % 5 == 0:
                    self._publish_viz(local_tmap, None, None)
                if self.slam_only and self.tick_cnt % 15 == 0:
                    now_m = time.monotonic()
                    dur = max(now_m - self.t_start, 1e-3)
                    w_dt = max(now_m - self._win_t, 1e-3)
                    odom_1s = (self.odom_msgs - self._win_odom) / w_dt
                    cloud_1s = (self.cloud_msgs - self._win_cloud) / w_dt
                    raw_c_1s = (self.raw_cloud_msgs - self._win_raw_cloud) / w_dt
                    self._win_t = now_m
                    self._win_odom = self.odom_msgs
                    self._win_cloud = self.cloud_msgs
                    self._win_raw_cloud = self.raw_cloud_msgs
                    age_ms = (now_m - self.slam_guard.last_odom_mono) * 1000.0 if self.slam_guard.last_odom_mono > 0.0 else 9999.0
                    d0 = float(np.linalg.norm(self.robot_pos - self.init_pos)) if self.init_pos is not None else 0.0
                    valid_h = l_grid.height[l_grid.hits > 0]
                    if valid_h.size > 10:
                        h_str = (
                            f"z_map=[{np.percentile(valid_h, 5):+.2f},{np.percentile(valid_h, 50):+.2f},"
                            f"{np.percentile(valid_h, 95):+.2f}]m"
                        )
                    else:
                        h_str = "z_map=empty"
                    if self.latest_cloud.shape[0] > 10:
                        cz = self.latest_cloud[:, 2]
                        cz = cz[np.isfinite(cz)]
                        c_str = (
                            f"z_cloud=[{np.percentile(cz, 5):+.2f},{np.percentile(cz, 50):+.2f},"
                            f"{np.percentile(cz, 95):+.2f}]m"
                            if cz.size > 10
                            else "z_cloud=empty"
                        )
                    else:
                        c_str = "z_cloud=empty"
                    rr, rp, ry = self.raw_radar_rpy_deg
                    br, bp, by = self.robot_rpy_deg
                    self.get_logger().info(
                        f"[SLAM] odom={self.odom_msgs/dur:4.1f}/{odom_1s:4.1f}Hz cloud={self.cloud_msgs/dur:4.1f}/{cloud_1s:4.1f}Hz "
                        f"raw_c={raw_c_1s:4.1f}Hz(N={self.raw_cloud_last_pts},gt={self.raw_cloud_last_gt},tm={self.raw_cloud_last_tmax:.3f}s) "
                        f"age={age_ms:4.0f}ms | "
                        f"raw=({self.raw_radar_pos[0]:+.2f},{self.raw_radar_pos[1]:+.2f},{self.raw_radar_pos[2]:+.2f})m "
                        f"raw_rpy=({rr:+.1f},{rp:+.1f},{ry:+.1f}) | "
                        f"base=({self.robot_pos[0]:+.2f},{self.robot_pos[1]:+.2f},{self.robot_pos[2]:+.2f})m "
                        f"rpy=({br:+.1f},{bp:+.1f},{by:+.1f})deg | d0={d0:.2f}m | {c_str} | {h_str}"
                    )
                elif (not self.slam_only) and self.tick_cnt % 15 == 0:
                    now_m = time.monotonic()
                    w_dt = max(now_m - self._win_t, 1e-3)
                    odom_1s = (self.odom_msgs - self._win_odom) / w_dt
                    self._win_t = now_m
                    self._win_odom = self.odom_msgs
                    self._win_cloud = self.cloud_msgs
                    age_ms = (now_m - self.slam_guard.last_odom_mono) * 1000.0 if self.slam_guard.last_odom_mono > 0.0 else 9999.0
                    br, bp, by = self.robot_rpy_deg
                    self.get_logger().info(
                        f"[NAV_IDLE] waiting /goal_pose | odom_1s={odom_1s:4.1f}Hz age={age_ms:3.0f}ms | "
                        f"base=({self.robot_pos[0]:+.2f},{self.robot_pos[1]:+.2f},{self.robot_pos[2]:+.2f})m "
                        f"rpy=({br:+.1f},{bp:+.1f},{by:+.1f})deg | gate={'OPEN' if self.gate_open else 'CLOSED'}"
                    )
                self.tick_cnt += 1
                return

            now_m = time.monotonic()
            slam_ok, slam_reason = self.slam_guard.check_fresh(now_m)
            if not slam_ok:
                self._send_cmd(False, np.zeros(3, dtype=np.float32))
                if now_m - self._last_fault_log_t > 1.0:
                    self._last_fault_log_t = now_m
                    self.get_logger().error(f"[SLAM_FAULT] {slam_reason} -> holding zero cmd_vel!")
                self.tick_cnt += 1
                return

            if self.tick_cnt % 5 == 0 or self.global_path is None:
                g_tmap = self.analyzer.analyze(g_grid, gate_open=self.gate_open)
                self.global_path = self.astar.plan(
                    g_tmap,
                    (float(self.robot_pos[0]), float(self.robot_pos[1])),
                    (float(self.goal_xy[0]), float(self.goal_xy[1])),
                )

            mppi_out = self.mppi.solve(
                robot_xy=self.robot_pos[:2],
                robot_yaw=self.robot_yaw,
                goal_xy=self.goal_xy,
                tmap=local_tmap,
                global_path=self.global_path,
                goal_yaw=self.goal_yaw,
            )
            self._send_cmd(not mppi_out.goal_reached, mppi_out.cmd_vel)
            if mppi_out.goal_reached and not self._goal_reached_announced:
                self._goal_reached_announced = True
                self.get_logger().info(
                    f"[NAV] GOAL REACHED! pos=({self.robot_pos[0]:+.2f},{self.robot_pos[1]:+.2f})m "
                    f"goal=({self.goal_xy[0]:+.2f},{self.goal_xy[1]:+.2f})m dist={mppi_out.dist_to_goal_m:.2f}m"
                )

            if self.tick_cnt % 15 == 0:
                w_dt = max(now_m - self._win_t, 1e-3)
                odom_1s = (self.odom_msgs - self._win_odom) / w_dt
                self._win_t = now_m
                self._win_odom = self.odom_msgs
                self._win_cloud = self.cloud_msgs
                age_ms = (now_m - self.slam_guard.last_odom_mono) * 1000.0 if self.slam_guard.last_odom_mono > 0.0 else 9999.0
                n_step = int(np.count_nonzero(local_tmap.tier == TIER_LOW_STEP))
                n_pk = int(np.count_nonzero((local_tmap.tier == TIER_MED_PARKOUR) | (local_tmap.tier == TIER_HIGH_PARKOUR)))
                n_leth = int(np.count_nonzero(local_tmap.raw_lethal))
                plen = int(self.global_path.shape[0]) if self.global_path is not None else 0
                cv = mppi_out.cmd_vel
                self.get_logger().info(
                    f"[NAV] active={not mppi_out.goal_reached} gate={'OPEN' if self.gate_open else 'CLOSED'} | "
                    f"pos=({self.robot_pos[0]:+.2f},{self.robot_pos[1]:+.2f},{self.robot_pos[2]:+.2f})m yaw={math.degrees(self.robot_yaw):+.1f}deg | "
                    f"goal=({self.goal_xy[0]:+.2f},{self.goal_xy[1]:+.2f})m d={mppi_out.dist_to_goal_m:.2f}m | "
                    f"cmd=({cv[0]:+.2f},{cv[1]:+.2f},{cv[2]:+.2f}) | path={plen} mppi={mppi_out.solve_ms:.1f}ms "
                    f"odom_1s={odom_1s:4.1f}Hz age={age_ms:3.0f}ms | cells(s={n_step},pk={n_pk},L={n_leth})"
                )

            if self.tick_cnt % 3 == 0:
                self._publish_viz(local_tmap, self.global_path, mppi_out)
            self.tick_cnt += 1

    rclpy.init(args=ros_args)
    node = ParkourNavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._send_cmd(False, np.zeros(3, dtype=np.float32))
        node.tx_sock.close()
        node.rx_sock.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
