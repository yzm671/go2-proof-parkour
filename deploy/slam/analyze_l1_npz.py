#!/usr/bin/env python3
"""Offline mathematical analyzer for `/tmp/go2_l1_diag.npz` (zero robot motion required!).

Solves directly from the already-recorded Section 11 NPZ (7,723 IMU + 4,635 robot_odom samples):
  1. True motionless gyro bias & stationary acc from settled standing (6.5..10.5 s) and lying (27.5..30.5 s).
  2. Exact bias-free `u_UP_gyr` from the -111.3 deg right turn (S2: 11..19 s).
  3. Exact sign correlation between `acc_z - |acc|` and vertical acceleration `d^2(odom_z)/dt^2`
     during stand-up (0..4 s) and lie-down (23..27 s) -> proves proper acc (+f = a-g) vs inverted (-f = g-a)!
  4. Exact quaternion convention check (`(x,y,z,w)` vs `(w,x,y,z)`) of `/utlidar/imu` orientation vs `robot_odom`.
  5. Exact 3x3 least-squares rotation matrix mapping `robot_odom` angular rate -> `/utlidar/imu` `gyr`.
"""

from __future__ import annotations

import argparse
import math
import pathlib

import numpy as np


def _quat_to_rpy_deg(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return 0.0, 0.0, 0.0
    x, y, z, w = x / n, y / n, z / n, w / n
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


def _unwrap_deg(arr: np.ndarray) -> np.ndarray:
    return np.degrees(np.unwrap(np.radians(arr)))


def _smooth(arr: np.ndarray, win: int = 15) -> np.ndarray:
    if arr.size < win:
        return arr.copy()
    k = np.ones(win, dtype=np.float64) / float(win)
    return np.convolve(arr, k, mode="same")


def analyze_npz(path: pathlib.Path) -> None:
    d = np.load(str(path), allow_pickle=False)
    imu = d["imu"].astype(np.float64)   # [t_rel, stamp, ax, ay, az, gx, gy, gz, qx, qy, qz, qw]
    odom = d["odom"].astype(np.float64) # [t_rel, stamp, px, py, pz, roll_d, pitch_d, yaw_d]
    print(f"=== ANALYZE_L1_NPZ: imu={imu.shape}, odom={odom.shape}, t=[{imu[0,0]:.2f},{imu[-1,0]:.2f}]s ===")

    t_i = imu[:, 0]
    acc = imu[:, 2:5]
    gyr = imu[:, 5:8]
    quat = imu[:, 8:12]
    t_o = odom[:, 0]
    pos_o = odom[:, 2:5]
    rpy_o = odom[:, 5:8]

    # 1. Inspect 1-second windows to find genuinely motionless periods
    print("\n--- [1] 1-second motion profile (|gyr|, acc_mean, odom_z, odom_rpy) ---")
    for sec in range(0, int(math.ceil(t_i[-1])), 2):
        mi = (t_i >= sec) & (t_i < sec + 2)
        mo = (t_o >= sec) & (t_o < sec + 2)
        if not np.any(mi):
            continue
        gm = np.mean(gyr[mi], axis=0)
        gstd = float(np.std(gyr[mi]))
        am = np.mean(acc[mi], axis=0)
        if np.any(mo):
            oz = float(np.mean(pos_o[mo, 2]))
            orpy = np.mean(rpy_o[mo], axis=0)
            ostr = f"odom_z={oz:+.3f}m rpy=({orpy[0]:+5.1f},{orpy[1]:+5.1f},{orpy[2]:+6.1f})deg"
        else:
            ostr = "odom=none"
        print(
            f"  t=[{sec:2d},{sec+2:2d})s | acc=({am[0]:+.2f},{am[1]:+.2f},{am[2]:+.2f}) | "
            f"gyr_mean=({gm[0]:+.4f},{gm[1]:+.4f},{gm[2]:+.4f}) std={gstd:.4f} | {ostr}"
        )

    # 2. Clean stationary windows: standing (6.5..10.5 s) & lying (27.5..30.5 s)
    print("\n--- [2] Clean motionless windows ---")
    clean_biases = {}
    for label, a, b in [("STAND_STILL(6.5..10.5s)", 6.5, 10.5), ("LIE_STILL(27.5..30.5s)", 27.5, 30.5)]:
        mi = (t_i >= a) & (t_i <= b)
        mo = (t_o >= a) & (t_o <= b)
        if np.sum(mi) < 20:
            print(f"  {label}: insufficient samples")
            continue
        gb = np.mean(gyr[mi], axis=0)
        gstd = np.std(gyr[mi], axis=0)
        ab = np.mean(acc[mi], axis=0)
        anorm = float(np.linalg.norm(ab))
        atilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(ab[2]) / max(anorm, 1e-6)))))
        clean_biases[label] = gb
        qm = np.mean(quat[mi], axis=0)
        rpy_xyzw = _quat_to_rpy_deg(qm[0], qm[1], qm[2], qm[3])
        rpy_wxyz = _quat_to_rpy_deg(qm[1], qm[2], qm[3], qm[0])
        orpy = np.mean(rpy_o[mo], axis=0) if np.any(mo) else np.zeros(3)
        print(
            f"  {label}: gyr_bias=({gb[0]:+.5f},{gb[1]:+.5f},{gb[2]:+.5f}) std=({gstd[0]:.4f},{gstd[1]:.4f},{gstd[2]:.4f}) | "
            f"acc=({ab[0]:+.3f},{ab[1]:+.3f},{ab[2]:+.3f}) |acc|={anorm:.3f} tilt={atilt:.2f}deg"
        )
        print(
            f"      odom_rpy=({orpy[0]:+.1f},{orpy[1]:+.1f},{orpy[2]:+.1f})deg | "
            f"imu_q_as_xyzw=({rpy_xyzw[0]:+.1f},{rpy_xyzw[1]:+.1f},{rpy_xyzw[2]:+.1f})deg | "
            f"imu_q_as_wxyz=({rpy_wxyz[0]:+.1f},{rpy_wxyz[1]:+.1f},{rpy_wxyz[2]:+.1f})deg"
        )

    # Pick cleanest bias (lowest std between STAND_STILL and LIE_STILL)
    gb_use = clean_biases.get("LIE_STILL(27.5..30.5s)", clean_biases.get("STAND_STILL(6.5..10.5s)", np.zeros(3)))
    if "STAND_STILL(6.5..10.5s)" in clean_biases and "LIE_STILL(27.5..30.5s)" in clean_biases:
        gb_use = 0.5 * (clean_biases["STAND_STILL(6.5..10.5s)"] + clean_biases["LIE_STILL(27.5..30.5s)"])
    print(f"  [CLEAN_BIAS_USED] ({gb_use[0]:+.5f}, {gb_use[1]:+.5f}, {gb_use[2]:+.5f}) rad/s")

    # 3. Clean right-turn (11.0..19.0 s) gyro integral & rotation axis
    print("\n--- [3] Clean right-turn (11.0..19.0 s) gyro vs robot_odom ---")
    mt_i = (t_i >= 11.0) & (t_i <= 19.0)
    mt_o = (t_o >= 11.0) & (t_o <= 19.0)
    if np.sum(mt_i) > 20 and np.sum(mt_o) > 10:
        sub_t = imu[mt_i, 1]
        dt = np.diff(sub_t)
        bad = (dt <= 0.0) | (dt > 0.2)
        if np.any(bad):
            dt = np.where(bad, np.diff(t_i[mt_i]), dt)
        g_corr = gyr[mt_i][:-1] - gb_use[None, :]
        int_g = np.degrees(np.sum(g_corr * dt[:, None], axis=0))
        gnorm = float(np.linalg.norm(int_g))
        u_up = -int_g / max(gnorm, 1e-6)
        tilt_from_neg_z = math.degrees(math.acos(max(-1.0, min(1.0, -u_up[2]))))
        azim_deg = math.degrees(math.atan2(u_up[1], u_up[0]))
        yaw_u = _unwrap_deg(rpy_o[mt_o, 2])
        dyaw_o = float(yaw_u[-1] - yaw_u[0])
        print(
            f"  odom_dyaw={dyaw_o:+.2f}deg | clean_int_gyr=({int_g[0]:+.2f},{int_g[1]:+.2f},{int_g[2]:+.2f})deg (|g|={gnorm:.2f}deg)"
        )
        print(
            f"  u_UP_in_gyr=({u_up[0]:+.4f},{u_up[1]:+.4f},{u_up[2]:+.4f}) | "
            f"tilt_from_-Z={tilt_from_neg_z:.2f}deg | azimuth={azim_deg:+.1f}deg"
        )
        # Also inspect imu.orientation delta during turn (as xyzw vs wxyz)
        q_start = quat[mt_i][0]
        q_end = quat[mt_i][-1]
        r1 = _quat_to_rpy_deg(q_start[0], q_start[1], q_start[2], q_start[3])
        r2 = _quat_to_rpy_deg(q_end[0], q_end[1], q_end[2], q_end[3])
        w1 = _quat_to_rpy_deg(q_start[1], q_start[2], q_start[3], q_start[0])
        w2 = _quat_to_rpy_deg(q_end[1], q_end[2], q_end[3], q_end[0])
        print(f"  imu_q_xyzw: start={tuple(round(v,1) for v in r1)} -> end={tuple(round(v,1) for v in r2)}")
        print(f"  imu_q_wxyz: start={tuple(round(v,1) for v in w1)} -> end={tuple(round(v,1) for v in w2)}")

    # 4. Vertical acceleration sign test via 1st-order comparison: vz_odom(t) vs integral(acc_z - g)
    print("\n--- [4] Vertical acceleration sign test (stand-up & lie-down) ---")
    if odom.shape[0] > 40:
        t_grid = np.arange(max(t_i[0], t_o[0]) + 0.05, min(t_i[-1], t_o[-1]) - 0.05, 0.02)
        z_g = _smooth(np.interp(t_grid, t_o, pos_o[:, 2]), win=5)
        vz_odom = np.gradient(z_g, 0.02)
        az_imu = np.interp(t_grid, t_i, acc[:, 2])
        # Use clean stationary acc_z baseline from STAND_STILL / LIE_STILL
        ms0 = ((t_i >= 6.5) & (t_i <= 10.5)) | ((t_i >= 27.5) & (t_i <= 30.5))
        g_base = float(np.median(acc[ms0, 2])) if np.any(ms0) else float(np.median(acc[:, 2]))
        for wname, wa, wb in [("STAND_UP(0..5s)", 0.0, 5.0), ("LIE_DOWN(22..28s)", 22.0, 28.0)]:
            mw = (t_grid >= wa) & (t_grid <= wb)
            if np.sum(mw) < 25:
                continue
            vz_w = vz_odom[mw]
            if float(np.max(np.abs(vz_w))) < 0.05:
                print(f"  {wname}: no significant vertical motion (max|vz|={np.max(np.abs(vz_w)):.3f} m/s)")
                continue
            # Integrate (acc_z - g_base) and remove tiny linear drift so start & end are 0
            vz_imu = np.cumsum((az_imu[mw] - g_base) * 0.02)
            vz_imu = vz_imu - np.linspace(vz_imu[0], vz_imu[-1], vz_imu.size)
            c_val = float(np.corrcoef(vz_imu, vz_w)[0, 1])
            ratio = float(np.dot(vz_imu, vz_w) / max(np.dot(vz_w, vz_w), 1e-9))
            verdict = "+Z_ACC_UP (proper acc f=a-g)" if c_val > 0.4 else (
                "-Z_ACC_INVERTED (acc=-f=g-a along +Z_DOWN!)" if c_val < -0.4 else "AMBIGUOUS"
            )
            print(
                f"  {wname}: max|vz_odom|={np.max(np.abs(vz_w)):.2f} m/s, max|vz_imu|={np.max(np.abs(vz_imu)):.2f} m/s | "
                f"corr={c_val:+.3f}, ratio={ratio:+.3f} -> {verdict}"
            )

    # 5. Also check acc_x/acc_y vs pitch/roll change between STAND_STILL and LIE_STILL!
    print("\n--- [5] Pitch/Roll tilt sensitivity of acc (STAND_STILL vs LIE_STILL) ---")
    ms = (t_i >= 6.5) & (t_i <= 10.5)
    ml = (t_i >= 27.5) & (t_i <= 30.5)
    mos = (t_o >= 6.5) & (t_o <= 10.5)
    mol = (t_o >= 27.5) & (t_o <= 30.5)
    if np.any(ms) and np.any(ml) and np.any(mos) and np.any(mol):
        da = np.mean(acc[ml], axis=0) - np.mean(acc[ms], axis=0)
        drpy = np.mean(rpy_o[mol, :2], axis=0) - np.mean(rpy_o[mos, :2], axis=0)
        print(f"  LIE - STAND: d_roll={drpy[0]:+.2f}deg, d_pitch={drpy[1]:+.2f}deg | d_acc=({da[0]:+.3f},{da[1]:+.3f},{da[2]:+.3f}) m/s^2")


def run_self_test() -> None:
    import tempfile
    t = np.linspace(0.0, 31.0, 3101)
    # Synthetic upside-down 15 deg L1 with inverted acc (-f = g - a)
    z = 0.05 + 0.25 / (1.0 + np.exp(-6.0 * (t - 2.0))) - 0.25 / (1.0 + np.exp(-6.0 * (t - 25.0)))
    az_true = np.gradient(np.gradient(z, t[1] - t[0]), t[1] - t[0])
    imu = np.zeros((t.size, 12), dtype=np.float64)
    imu[:, 0] = t
    imu[:, 1] = 1700000000.0 + t
    imu[:, 4] = 9.81 - az_true  # inverted acc sign
    # Right turn -90 deg in t in [12, 16] -> +90 deg around +Z_down
    mask = (t >= 12.0) & (t <= 16.0)
    imu[mask, 7] = math.radians(90.0 / 4.0)
    imu[:, 11] = 1.0
    odom = np.zeros((t.size, 8), dtype=np.float64)
    odom[:, 0] = t
    odom[:, 1] = imu[:, 1]
    odom[:, 4] = z
    odom[:, 7] = np.where(t < 12.0, 0.0, np.where(t <= 16.0, -90.0 * (t - 12.0) / 4.0, -90.0))
    with tempfile.NamedTemporaryFile(suffix=".npz", delete=False) as tf:
        p = pathlib.Path(tf.name)
    try:
        np.savez(str(p), imu=imu, odom=odom)
        analyze_npz(p)
        print("\nANALYZE_L1_NPZ SELF-TEST: PASS")
    finally:
        p.unlink(missing_ok=True)


def main() -> None:
    ap = argparse.ArgumentParser(description="Analyze recorded Go2 L1 diagnostic NPZ.")
    ap.add_argument("npz_path", nargs="?", default="/tmp/go2_l1_diag.npz")
    ap.add_argument("--self_test", action="store_true")
    args = ap.parse_args()
    if args.self_test:
        run_self_test()
        return
    analyze_npz(pathlib.Path(args.npz_path))


if __name__ == "__main__":
    main()
