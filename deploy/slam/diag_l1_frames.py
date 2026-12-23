#!/usr/bin/env python3
"""30-second Go2 L1 IMU + LiDAR frame & timestamp diagnostic (runs safely under factory mcf!).

Determines with zero guesswork:
  1. `/utlidar/cloud` timestamp sync vs `/utlidar/imu` and per-point `time` units/range.
  2. Exact physical UP, LEFT, and FORWARD axes in `/utlidar/imu` (`acc` AND `gyr` separately!).
  3. Whether `/utlidar/imu` `acc`, `/utlidar/imu` `gyr`, and `/utlidar/cloud` share the same frame
     or require a non-identity `extrinsic_R` / IMU sign correction in Point-LIO.
  4. Ground-truth comparison against Unitree's factory `/utlidar/robot_odom` (when active in `mcf`).

Requires ONLY standard ROS 2 Foxy packages (`rclpy`, `sensor_msgs`, `nav_msgs`, `numpy`).
"""

from __future__ import annotations

import argparse
import math
import sys
import time

import numpy as np


def _quat_to_rpy_deg(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return 0.0, 0.0, 0.0
    x, y, z, w = x / n, y / n, z / n, w / n
    sinr = 2.0 * (w * x + y * z)
    cosr = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr, cosr)
    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)
    siny = 2.0 * (w * z + x * y)
    cosy = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny, cosy)
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _unpack_l1_cloud(msg) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Extract (xyz [N,3], time [N], ring [N]) from Unitree L1 PointCloud2."""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts == 0 or not msg.data:
        return (
            np.zeros((0, 3), dtype=np.float32),
            np.zeros(0, dtype=np.float32),
            np.zeros(0, dtype=np.uint16),
        )
    fmap = {f.name: (int(f.offset), int(f.datatype)) for f in msg.fields}
    if not all(k in fmap for k in ("x", "y", "z")):
        return (
            np.zeros((0, 3), dtype=np.float32),
            np.zeros(0, dtype=np.float32),
            np.zeros(0, dtype=np.uint16),
        )
    names = ["x", "y", "z"]
    formats = ["<f4", "<f4", "<f4"]
    offsets = [fmap["x"][0], fmap["y"][0], fmap["z"][0]]
    has_time = "time" in fmap
    has_ring = "ring" in fmap
    if has_time:
        names.append("time")
        formats.append("<f4" if fmap["time"][1] == 7 else "<f8")
        offsets.append(fmap["time"][0])
    if has_ring:
        names.append("ring")
        # datatype 4 = uint16, 2 = uint8, 5 = int32, 6 = uint32
        dt_code = fmap["ring"][1]
        ring_fmt = "<u2" if dt_code == 4 else ("<u1" if dt_code == 2 else "<u4")
        formats.append(ring_fmt)
        offsets.append(fmap["ring"][0])
    dt = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": int(msg.point_step)})
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=n_pts)
    xyz = np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32)
    t_arr = arr["time"].astype(np.float64) if has_time else np.zeros(n_pts, dtype=np.float64)
    r_arr = arr["ring"].astype(np.int32) if has_ring else np.zeros(n_pts, dtype=np.int32)
    ok = np.all(np.isfinite(xyz), axis=1)
    return xyz[ok], t_arr[ok], r_arr[ok]


def _quadrant_z_summary(pts: np.ndarray) -> str:
    """Compute median z in 4 horizontal sectors (+X, -X, +Y, -Y) at r_xy in [0.7, 3.0] m."""
    if pts.shape[0] < 30:
        return "empty"
    r_xy = np.hypot(pts[:, 0], pts[:, 1])
    sub = pts[(r_xy >= 0.7) & (r_xy <= 3.0)]
    if sub.shape[0] < 20:
        return f"sparse(n={sub.shape[0]})"
    ang = np.degrees(np.arctan2(sub[:, 1], sub[:, 0]))
    out = []
    for label, cond in [
        ("+X", (ang >= -45.0) & (ang <= 45.0)),
        ("+Y", (ang > 45.0) & (ang < 135.0)),
        ("-X", (ang >= 135.0) | (ang <= -135.0)),
        ("-Y", (ang > -135.0) & (ang < -45.0)),
    ]:
        z = sub[cond, 2]
        if z.size >= 10:
            out.append(f"{label}:z50={np.median(z):+.2f}(n={z.size})")
        else:
            out.append(f"{label}:n={z.size}")
    return " ".join(out)


def run_self_test() -> None:
    """Offline sanity check for quaternion RPY and quadrant summary helpers."""
    r, p, y = _quat_to_rpy_deg(0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
    assert abs(r) < 1e-4 and abs(p) < 1e-4 and abs(y - 90.0) < 1e-4, (r, p, y)
    pts = np.array(
        [[1.5, 0.0, 0.2]] * 15 + [[-1.5, 0.0, -0.1]] * 15 + [[0.0, 1.5, 0.4]] * 15 + [[0.0, -1.5, 0.1]] * 15,
        dtype=np.float32,
    )
    s = _quadrant_z_summary(pts)
    assert "+X:z50=+0.20" in s and "-X:z50=-0.10" in s, s
    print("DIAG_L1_FRAMES SELF-TEST (2/2): PASS")


def main() -> None:
    ap = argparse.ArgumentParser(description="Go2 L1 IMU + LiDAR frame/timestamp diagnostic (factory mcf safe).")
    ap.add_argument("--self_test", action="store_true", help="Run offline unit test and exit.")
    ap.add_argument("--save_npz", type=str, default="/tmp/go2_l1_diag.npz", help="Optional local npz dump path.")
    args, ros_args = ap.parse_known_args()

    if args.self_test:
        run_self_test()
        return

    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, PointCloud2

    # 4 timed stages (28 s total), safe under factory mcf:
    #   Stage 0 (0..4 s)  : Lying flat & completely still (baseline)
    #   Stage 1 (4..11 s) : Stand up via factory remote (L2+A) and hold still
    #   Stage 2 (11..19 s): Turn RIGHT ~90 deg CW in place via factory remote and stop
    #   Stage 3 (19..24 s): Lie down via factory remote (L2+A)
    #   Stage 4 (24..31 s): Lift Go2 NOSE UP ~20 deg by hand, hold 2-3 s, then set back down
    stages = [
        (0.0, 4.0, "S0_LIE_STILL", "保持趴地完全静止 (4 s)..."),
        (4.0, 11.0, "S1_STAND_UP", ">>> 请用原厂遥控器按 L2+A 站起并原地静站 (7 s) <<<"),
        (11.0, 19.0, "S2_TURN_RIGHT_90", ">>> 请用原厂遥控器【原地右转约 90°】后停住 (8 s) <<<"),
        (19.0, 24.0, "S3_LIE_DOWN", ">>> 请按 L2+A 趴下并放平 (5 s) <<<"),
        (24.0, 31.0, "S4_LIFT_NOSE_UP_20", ">>> 请用手轻抬狗头【抬头约 20°】保持 3 秒后放平 (7 s) <<<"),
    ]
    total_dur = stages[-1][1]

    rclpy.init(args=ros_args)
    node = Node("go2_l1_frame_diag")
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)

    imu_log: list[tuple[float, float, float, float, float, float, float, float, float, float, float, float]] = []
    odom_log: list[tuple[float, float, float, float, float, float, float, float]] = []
    cloud_meta: list[tuple[float, float, int, float, float, float, int, int]] = []
    stage_clouds: dict[str, list[tuple[float, np.ndarray]]] = {s[2]: [] for s in stages}
    t_mono_0 = time.monotonic()

    def _cur_stage(t_rel: float) -> str:
        for t0, t1, name, _ in stages:
            if t0 <= t_rel < t1:
                return name
        return stages[-1][2]

    def _stamp_sec(h) -> float:
        return float(h.stamp.sec) + float(h.stamp.nanosec) * 1e-9

    def cb_imu(m: Imu) -> None:
        t_rel = time.monotonic() - t_mono_0
        st_sec = _stamp_sec(m.header)
        a = m.linear_acceleration
        g = m.angular_velocity
        q = m.orientation
        imu_log.append(
            (t_rel, st_sec, float(a.x), float(a.y), float(a.z), float(g.x), float(g.y), float(g.z),
             float(q.x), float(q.y), float(q.z), float(q.w))
        )

    def cb_odom(m: Odometry) -> None:
        t_rel = time.monotonic() - t_mono_0
        st_sec = _stamp_sec(m.header)
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        r, pi, y = _quat_to_rpy_deg(float(q.x), float(q.y), float(q.z), float(q.w))
        odom_log.append((t_rel, st_sec, float(p.x), float(p.y), float(p.z), r, pi, y))

    def cb_cloud(m: PointCloud2) -> None:
        t_rel = time.monotonic() - t_mono_0
        st_sec = _stamp_sec(m.header)
        xyz, t_arr, r_arr = _unpack_l1_cloud(m)
        if xyz.shape[0] == 0:
            return
        t_min = float(np.min(t_arr)) if t_arr.size else 0.0
        t_med = float(np.median(t_arr)) if t_arr.size else 0.0
        t_max = float(np.max(t_arr)) if t_arr.size else 0.0
        r_min = int(np.min(r_arr)) if r_arr.size else 0
        r_max = int(np.max(r_arr)) if r_arr.size else 0
        cloud_meta.append((t_rel, st_sec, int(xyz.shape[0]), t_min, t_med, t_max, r_min, r_max))
        sname = _cur_stage(t_rel)
        # Keep 1 scan every ~0.5 s per stage (~10-16 scans total, ~3 MB RAM) so we can match exact peak tilt timestamps
        if not stage_clouds[sname] or (t_rel - stage_clouds[sname][-1][0]) >= 0.45:
            stage_clouds[sname].append((t_rel, xyz))

    node.create_subscription(Imu, "/utlidar/imu", cb_imu, qos)
    node.create_subscription(PointCloud2, "/utlidar/cloud", cb_cloud, qos)
    node.create_subscription(Odometry, "/utlidar/robot_odom", cb_odom, qos)

    print("============================================================", flush=True)
    print("[DIAG_L1] 31-second Go2 L1 IMU/LiDAR Frame & Timestamp Calibrator", flush=True)
    print("============================================================", flush=True)
    announced = set()
    try:
        while True:
            t_rel = time.monotonic() - t_mono_0
            if t_rel >= total_dur:
                break
            for t0, t1, name, prompt in stages:
                if t0 <= t_rel < t1 and name not in announced:
                    announced.add(name)
                    print(f"\n[t={t_rel:4.1f}s | {name}] {prompt}", flush=True)
            rclpy.spin_once(node, timeout_sec=0.02)
    except KeyboardInterrupt:
        print("\n[DIAG_L1] Interrupted early; analyzing collected data...", flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()

    print("\n================ [DIAG_L1 SUMMARY REPORT] ================")
    imu_arr = np.array(imu_log, dtype=np.float64) if imu_log else np.zeros((0, 12), dtype=np.float64)
    odom_arr = np.array(odom_log, dtype=np.float64) if odom_log else np.zeros((0, 8), dtype=np.float64)
    cmeta_arr = np.array(cloud_meta, dtype=np.float64) if cloud_meta else np.zeros((0, 8), dtype=np.float64)

    print(f"[COUNTS] imu={imu_arr.shape[0]} ({imu_arr.shape[0]/max(total_dur,1):.1f}Hz) | "
          f"cloud={cmeta_arr.shape[0]} ({cmeta_arr.shape[0]/max(total_dur,1):.1f}Hz) | "
          f"robot_odom={odom_arr.shape[0]} ({odom_arr.shape[0]/max(total_dur,1):.1f}Hz)")

    if cmeta_arr.shape[0] > 0 and imu_arr.shape[0] > 0:
        # Compare latest cloud stamp vs closest-in-arrival imu stamp
        dt_list = []
        for row in cmeta_arr:
            idx = int(np.argmin(np.abs(imu_arr[:, 0] - row[0])))
            dt_list.append(row[1] - imu_arr[idx, 1])
        dt_arr = np.array(dt_list, dtype=np.float64)
        print(
            f"[TIMESTAMPS] cloud_hdr - imu_hdr: med={np.median(dt_arr):+.4f}s, "
            f"range=[{np.min(dt_arr):+.4f}, {np.max(dt_arr):+.4f}]s | "
            f"point.time: min={np.median(cmeta_arr[:,3]):.6f}, med={np.median(cmeta_arr[:,4]):.6f}, "
            f"max={np.median(cmeta_arr[:,5]):.6f} | ring=[{int(np.min(cmeta_arr[:,6]))},{int(np.max(cmeta_arr[:,7]))}] | "
            f"pts/scan={np.median(cmeta_arr[:,2]):.0f}"
        )

    if imu_arr.shape[0] < 20:
        print("[ERR] Insufficient IMU samples!")
        return

    # Baseline gyro bias from Stage 0 (0.5..3.5 s)
    s0_mask = (imu_arr[:, 0] >= 0.5) & (imu_arr[:, 0] <= 3.5)
    gyr_bias = np.mean(imu_arr[s0_mask, 5:8], axis=0) if np.any(s0_mask) else np.zeros(3)
    acc_flat = np.mean(imu_arr[s0_mask, 2:5], axis=0) if np.any(s0_mask) else np.zeros(3)
    q0 = np.mean(imu_arr[s0_mask, 8:12], axis=0) if np.any(s0_mask) else np.array([0, 0, 0, 1.0])
    q0_norm = float(np.linalg.norm(q0))
    q0_rpy = _quat_to_rpy_deg(q0[0], q0[1], q0[2], q0[3]) if q0_norm > 0.1 else (0.0, 0.0, 0.0)
    print(
        f"[IMU_S0_FLAT] acc=({acc_flat[0]:+.3f},{acc_flat[1]:+.3f},{acc_flat[2]:+.3f}) |acc|={np.linalg.norm(acc_flat):.3f} | "
        f"gyr_bias=({gyr_bias[0]:+.4f},{gyr_bias[1]:+.4f},{gyr_bias[2]:+.4f}) rad/s | "
        f"quat_norm={q0_norm:.3f} rpy=({q0_rpy[0]:+.1f},{q0_rpy[1]:+.1f},{q0_rpy[2]:+.1f})deg"
    )

    stage_gyr_deg: dict[str, np.ndarray] = {}
    stage_acc_peak: dict[str, np.ndarray] = {}
    for t0, t1, name, _ in stages:
        m = (imu_arr[:, 0] >= t0) & (imu_arr[:, 0] < t1)
        sub = imu_arr[m]
        if sub.shape[0] < 5:
            continue
        # Integrate bias-corrected gyro using header timestamps (fallback to monotonic dt)
        dt = np.diff(sub[:, 1])
        bad_dt = (dt <= 0.0) | (dt > 0.2)
        if np.any(bad_dt):
            dt = np.where(bad_dt, np.diff(sub[:, 0]), dt)
        g_corr = sub[:-1, 5:8] - gyr_bias
        int_gyr_deg = np.degrees(np.sum(g_corr * dt[:, None], axis=0))
        stage_gyr_deg[name] = int_gyr_deg

        # End-of-stage settled acc (last 2 s of stage)
        m_end = (imu_arr[:, 0] >= max(t0, t1 - 2.0)) & (imu_arr[:, 0] < t1)
        acc_end = np.mean(imu_arr[m_end, 2:5], axis=0) if np.any(m_end) else np.mean(sub[:, 2:5], axis=0)

        # Peak acc deviation from flat baseline (critical for S4_LIFT_NOSE_UP_20!)
        acc_dev = np.linalg.norm(sub[:, 2:5] - acc_flat[None, :], axis=1)
        pk_i = int(np.argmax(acc_dev))
        t_peak = float(sub[pk_i, 0])
        w0, w1 = max(0, pk_i - 25), min(sub.shape[0], pk_i + 25)
        acc_pk = np.mean(sub[w0:w1, 2:5], axis=0)
        stage_acc_peak[name] = acc_pk
        int_gyr_peak = np.degrees(np.sum(g_corr[:pk_i] * dt[:pk_i, None], axis=0)) if pk_i > 2 else np.zeros(3)

        # Odom summary for stage
        odom_str = "odom=none"
        if odom_arr.shape[0] > 0:
            om = (odom_arr[:, 0] >= t0) & (odom_arr[:, 0] < t1)
            osub = odom_arr[om]
            if osub.shape[0] >= 2:
                dp = osub[-1, 2:5] - osub[0, 2:5]
                dyaw = osub[-1, 7] - osub[0, 7]
                if dyaw > 180.0:
                    dyaw -= 360.0
                if dyaw < -180.0:
                    dyaw += 360.0
                odom_str = (
                    f"robot_odom_end=({osub[-1,2]:+.2f},{osub[-1,3]:+.2f},{osub[-1,4]:+.2f})m "
                    f"dpos=({dp[0]:+.2f},{dp[1]:+.2f},{dp[2]:+.2f})m "
                    f"rpy_end=({osub[-1,5]:+.1f},{osub[-1,6]:+.1f},{osub[-1,7]:+.1f})deg dyaw={dyaw:+.1f}deg"
                )

        # Cloud quadrant summary: for S4 use scan closest to peak nose-up tilt; otherwise last settled scans
        c_str = "cloud=none"
        if stage_clouds[name]:
            if name == "S4_LIFT_NOSE_UP_20":
                best_sc = min(stage_clouds[name], key=lambda item: abs(item[0] - t_peak))
                c_str = f"(at peak t={best_sc[0]:.1f}s) " + _quadrant_z_summary(best_sc[1])
            else:
                c_pts = np.vstack([sc[1] for sc in stage_clouds[name][-2:]])
                c_str = _quadrant_z_summary(c_pts)

        print(
            f"[{name}] int_gyr=({int_gyr_deg[0]:+6.1f},{int_gyr_deg[1]:+6.1f},{int_gyr_deg[2]:+6.1f})deg | "
            f"to_peak=({int_gyr_peak[0]:+5.1f},{int_gyr_peak[1]:+5.1f},{int_gyr_peak[2]:+5.1f})deg | "
            f"acc_end=({acc_end[0]:+.2f},{acc_end[1]:+.2f},{acc_end[2]:+.2f}) | "
            f"acc_peak=({acc_pk[0]:+.2f},{acc_pk[1]:+.2f},{acc_pk[2]:+.2f}) | {odom_str}"
        )
        print(f"    cloud_sectors: {c_str}")

    # Cross-check: compare physical UP axis from S2 right-turn gyro vs S0 acc_flat!
    if "S2_TURN_RIGHT_90" in stage_gyr_deg:
        g_turn = stage_gyr_deg["S2_TURN_RIGHT_90"]
        g_norm = float(np.linalg.norm(g_turn))
        if g_norm > 20.0:
            # Right turn (CW from above) = -90 deg around physical UP -> UP = -g_turn / |g_turn|
            u_up_gyr = -g_turn / g_norm
            u_acc = acc_flat / max(float(np.linalg.norm(acc_flat)), 1e-6)
            cos_ga = float(np.dot(u_up_gyr, u_acc))
            ang_ga = math.degrees(math.acos(max(-1.0, min(1.0, cos_ga))))
            print(
                f"[CROSSCHECK_GYR_VS_ACC] turn_angle={g_norm:.1f}deg | "
                f"u_UP_from_right_turn_gyr=({u_up_gyr[0]:+.3f},{u_up_gyr[1]:+.3f},{u_up_gyr[2]:+.3f}) | "
                f"u_acc_flat=({u_acc[0]:+.3f},{u_acc[1]:+.3f},{u_acc[2]:+.3f}) | "
                f"angle(u_UP_gyr, u_acc)={ang_ga:.1f}deg (0deg=aligned+Z_up, 180deg=acc_sign_inverted!)"
            )
    if "S4_LIFT_NOSE_UP_20" in stage_acc_peak:
        d_acc = stage_acc_peak["S4_LIFT_NOSE_UP_20"] - acc_flat
        print(
            f"[CROSSCHECK_NOSE_UP] peak_acc=({stage_acc_peak['S4_LIFT_NOSE_UP_20'][0]:+.2f},"
            f"{stage_acc_peak['S4_LIFT_NOSE_UP_20'][1]:+.2f},{stage_acc_peak['S4_LIFT_NOSE_UP_20'][2]:+.2f}) | "
            f"delta_acc_nose_up=({d_acc[0]:+.2f},{d_acc[1]:+.2f},{d_acc[2]:+.2f}) m/s^2"
        )

    if args.save_npz:
        try:
            np.savez_compressed(
                args.save_npz,
                imu=imu_arr,
                odom=odom_arr,
                cloud_meta=cmeta_arr,
                s0_cloud=stage_clouds["S0_LIE_STILL"][-1][1] if stage_clouds["S0_LIE_STILL"] else np.zeros((0, 3)),
                s1_cloud=stage_clouds["S1_STAND_UP"][-1][1] if stage_clouds["S1_STAND_UP"] else np.zeros((0, 3)),
                s2_cloud=stage_clouds["S2_TURN_RIGHT_90"][-1][1] if stage_clouds["S2_TURN_RIGHT_90"] else np.zeros((0, 3)),
                s4_cloud=stage_clouds["S4_LIFT_NOSE_UP_20"][len(stage_clouds["S4_LIFT_NOSE_UP_20"]) // 2][1] if stage_clouds["S4_LIFT_NOSE_UP_20"] else np.zeros((0, 3)),
            )
            print(f"[SAVED] Raw diagnostic dump saved locally to {args.save_npz}")
        except Exception as exc:
            print(f"[WARN] Could not save npz: {exc}")


if __name__ == "__main__":
    main()
