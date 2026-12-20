#!/usr/bin/env python3
"""Strictly READ-ONLY Intel RealSense D435i + Unitree Go2 mounting calibration & pre-flight check.

SAFETY GUARANTEE:
  This script NEVER creates a publisher on `rt/lowcmd` and NEVER sends any motor
  command to the robot. It only reads D435i depth/IMU frames (via pyrealsense2)
  and optionally subscribes read-only to Go2 `rt/lowstate` (via unitree_sdk2py).

Checks performed on a standing Go2 on flat ground:
  1. D435i depth streaming rate (>= 20 Hz target) & frame-to-frame latency (< 50 ms).
  2. RANSAC floor-plane fit from D435i depth point cloud -> measured camera pitch
     (downward deg), roll (deg), and camera height above ground z_ground (m).
  3. Cross-check against D435i accelerometer gravity vector & (optional) Go2 IMU
     body pitch/roll from `rt/lowstate` so robot body tilt is subtracted out!
  4. Comparison against PROOF 30-deg training & domain-randomization envelope:
       - Target nominal in base frame: pos=(0.334, 0.017, 0.089) m, pitch=30.0 deg
       - Training DR envelope: xyz +-8 mm, pitch 30 +-6 deg (24..36 deg), roll +-2 deg
  5. Self-occlusion & preprocessing check on the exact (23, 44) normalized [0, 1]
     input fed to `depth_encoder.onnx`.
  6. Optional `--dry_run_onnx` test: runs `ProofOnnxController` (NO motor commands!)
     to verify `ONNX GATE: OPEN` on clear floor and `ONNX GATE: CLOSED` when you
     cover the D435i lens with your hand!
"""

from __future__ import annotations

import argparse
import math
import pathlib
import sys
import time

import numpy as np

_REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from deploy.proof_onnx_controller import (
    DEFAULT_JOINT_POS,
    DEPTH_MAX_M,
    DEPTH_MIN_M,
    ProofOnnxController,
    preprocess_depth_frame,
)

# Nominal PROOF D435i extrinsics in Go2 base frame (+X fwd, +Y left, +Z up)
NOMINAL_POS_BASE_M = np.array([0.334, 0.017, 0.089], dtype=np.float64)
NOMINAL_PITCH_DEG = 30.0
DR_PITCH_TOL_DEG = 6.0
DR_ROLL_TOL_DEG = 2.0
DR_XYZ_TOL_M = 0.008


def parse_args():
    p = argparse.ArgumentParser(description="Read-only D435i + Go2 calibration and pre-flight check.")
    p.add_argument("--width", type=int, default=424, help="D435i depth stream width (424 or 640).")
    p.add_argument("--height", type=int, default=240, help="D435i depth stream height (240 or 480).")
    p.add_argument("--fps", type=int, default=30, help="D435i depth stream fps (30 recommended for >=20 Hz).")
    p.add_argument("--samples", type=int, default=60, help="Depth frames to collect for calibration.")
    p.add_argument("--go2_iface", type=str, default=None, help="Optional Go2 NIC (e.g. eth0) for read-only rt/lowstate IMU.")
    p.add_argument("--base_height_m", type=float, default=0.33, help="Measured Go2 base height above floor (m) when standing.")
    p.add_argument("--dry_run_onnx", type=str, default=None, help="Optional ONNX model dir to run live gate open/close dry test.")
    p.add_argument("--dry_run_seconds", type=float, default=12.0, help="Duration of live hand-cover gate dry-run test.")
    return p.parse_args()


def ransac_floor_plane(pts_cam: np.ndarray, iters: int = 300, thresh_m: float = 0.015) -> tuple[np.ndarray, float, float]:
    """Fit plane n^T p + d = 0 in RealSense optical frame (+X right, +Y down, +Z forward).

    Returns (unit normal pointing UP from floor toward camera, distance d > 0 in meters, inlier_ratio).
    """
    n_pts = pts_cam.shape[0]
    if n_pts < 50:
        raise RuntimeError(f"Too few valid depth points ({n_pts}) to fit floor plane.")
    rng = np.random.default_rng(42)
    best_inliers = None
    best_count = 0

    for _ in range(iters):
        idx = rng.choice(n_pts, size=3, replace=False)
        p0, p1, p2 = pts_cam[idx]
        normal = np.cross(p1 - p0, p2 - p0)
        norm = np.linalg.norm(normal)
        if norm < 1e-6:
            continue
        normal /= norm
        d = -float(np.dot(normal, p0))
        # Ensure normal points toward camera origin (0, 0, 0), so d > 0 (since camera is above floor)
        if d < 0.0:
            normal = -normal
            d = -d
        dist = np.abs(pts_cam @ normal + d)
        inliers = dist < thresh_m
        cnt = int(inliers.sum())
        if cnt > best_count:
            best_count = cnt
            best_inliers = inliers

    # Refine via SVD on all best inliers
    inlier_pts = pts_cam[best_inliers]
    centroid = inlier_pts.mean(axis=0)
    _, _, vh = np.linalg.svd(inlier_pts - centroid, full_matrices=False)
    normal = vh[-1]
    normal /= np.linalg.norm(normal)
    d = -float(np.dot(normal, centroid))
    if d < 0.0:
        normal = -normal
        d = -d
    return normal, d, best_count / float(n_pts)


def plane_normal_to_pitch_roll_deg(normal_opt: np.ndarray) -> tuple[float, float]:
    """Convert floor upward normal in D435i optical frame (+X right, +Y down, +Z fwd) to pitch-down & roll (deg).

    If camera is pitched downward by theta > 0 (looking at the floor):
      World +Z (up) expressed in optical frame is:
        n_x = -sin(roll) * cos(pitch)
        n_y = -cos(roll) * cos(pitch)
        n_z = +sin(pitch)
    """
    nx, ny, nz = float(normal_opt[0]), float(normal_opt[1]), float(normal_opt[2])
    pitch_deg = math.degrees(math.asin(np.clip(nz, -1.0, 1.0)))
    roll_deg = math.degrees(math.atan2(-nx, -ny))
    return pitch_deg, roll_deg


def read_go2_imu_readonly(iface: str) -> tuple[float, float, np.ndarray] | None:
    """Subscribe read-only to rt/lowstate for 1.0 s to read standing Go2 base pitch/roll & gravity."""
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
    except ImportError as exc:
        print(f"[WARN] unitree_sdk2py unavailable ({exc}); skipping Go2 rt/lowstate IMU cross-check.")
        return None

    ChannelFactoryInitialize(0, iface)
    latest = {"msg": None}

    def _cb(msg):
        latest["msg"] = msg

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(_cb, 10)
    t0 = time.monotonic()
    while latest["msg"] is None and (time.monotonic() - t0) < 2.0:
        time.sleep(0.02)
    if latest["msg"] is None:
        print(f"[WARN] No rt/lowstate received on interface '{iface}' within 2.0 s.")
        return None

    # Unitree LowState_.imu_state.quaternion is [w, x, y, z]
    w, x, y, z = [float(v) for v in latest["msg"].imu_state.quaternion]
    # Rotation matrix R_wb (body -> world)
    r20 = 2.0 * (x * z - w * y)
    r21 = 2.0 * (y * z + w * x)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    proj_g = np.array([-r20, -r21, -r22], dtype=np.float64)
    # Positive pitch_down = nose pitched downward
    body_pitch_deg = math.degrees(math.asin(np.clip(proj_g[0], -1.0, 1.0)))
    body_roll_deg = math.degrees(math.atan2(-proj_g[1], -proj_g[2]))
    return body_pitch_deg, body_roll_deg, proj_g


def main():
    args = parse_args()
    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        print(f"[ERROR] pyrealsense2 not installed: {exc}", file=sys.stderr)
        print("Install with: pip install pyrealsense2", file=sys.stderr)
        sys.exit(2)

    print("=== [1/4] READ-ONLY GO2 IMU CHECK ===")
    body_pitch_deg, body_roll_deg = 0.0, 0.0
    if args.go2_iface:
        imu = read_go2_imu_readonly(args.go2_iface)
        if imu is not None:
            body_pitch_deg, body_roll_deg, proj_g = imu
            print(f"  Go2 base IMU (rt/lowstate): body_pitch_down={body_pitch_deg:+.2f} deg, body_roll={body_roll_deg:+.2f} deg, proj_g={np.round(proj_g, 4).tolist()}")
    else:
        print("  Skipped (--go2_iface not provided; assuming Go2 base is level on flat floor).")

    print("\n=== [2/4] D435i DEPTH STREAM & LATENCY CHECK ===")
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_stream(rs.stream.depth, args.width, args.height, rs.format.z16, args.fps)
    has_accel = False
    try:
        cfg.enable_stream(rs.stream.accel)
        has_accel = True
    except Exception:
        has_accel = False

    profile = pipe.start(cfg)
    depth_sensor = profile.get_device().first_depth_sensor()
    depth_scale = float(depth_sensor.get_depth_scale())
    depth_stream = profile.get_stream(rs.stream.depth).as_video_stream_profile()
    intr = depth_stream.get_intrinsics()
    print(f"  Stream: {intr.width}x{intr.height} @ {args.fps} fps | depth_scale={depth_scale:.6f} m/unit")
    print(f"  Intrinsics: fx={intr.fx:.1f}, fy={intr.fy:.1f}, ppx={intr.ppx:.1f}, ppy={intr.ppy:.1f}")

    # Warm up auto-exposure / laser projector for 15 frames
    for _ in range(15):
        pipe.wait_for_frames(timeout_ms=2000)

    dts_ms = []
    pitches = []
    rolls = []
    heights = []
    inlier_ratios = []
    accel_samples = []
    near_occl_fracs = []
    invalid_fracs = []
    last_t = None
    last_norm_23x44 = None

    us = np.arange(intr.width, dtype=np.float64)[None, :]
    vs = np.arange(intr.height, dtype=np.float64)[:, None]

    try:
        for _ in range(args.samples):
            frames = pipe.wait_for_frames(timeout_ms=2000)
            now = time.monotonic()
            if last_t is not None:
                dts_ms.append((now - last_t) * 1000.0)
            last_t = now

            if has_accel:
                af = frames.first_or_default(rs.stream.accel)
                if af:
                    ad = af.as_motion_frame().get_motion_data()
                    accel_samples.append([ad.x, ad.y, ad.z])

            df = frames.get_depth_frame()
            if not df:
                continue
            raw_m = np.asanyarray(df.get_data(), dtype=np.float32) * depth_scale
            invalid_fracs.append(float((raw_m <= 0.0).mean()))

            # Check exact PROOF preprocessed (23, 44) input for near self-occlusion (< 0.22 m)
            norm_23x44 = preprocess_depth_frame(raw_m)
            last_norm_23x44 = norm_23x44
            # 0.22 m corresponds to (0.22 - 0.1) / 1.9 = 0.063
            near_occl_fracs.append(float((norm_23x44 < 0.063).mean()))

            # Back-project central-lower region [0.30, 1.80] m to 3D optical frame for floor plane fit
            mask = (raw_m >= 0.30) & (raw_m <= 1.80)
            if mask.sum() >= 200:
                # Subsample for fast RANSAC
                ys, xs = np.nonzero(mask)
                step = max(len(xs) // 4000, 1)
                ys, xs = ys[::step], xs[::step]
                z = raw_m[ys, xs].astype(np.float64)
                x = (xs - intr.ppx) * z / intr.fx
                y = (ys - intr.ppy) * z / intr.fy
                pts = np.stack([x, y, z], axis=1)
                n_opt, h_cam, ir = ransac_floor_plane(pts)
                p_deg, r_deg = plane_normal_to_pitch_roll_deg(n_opt)
                pitches.append(p_deg)
                rolls.append(r_deg)
                heights.append(h_cam)
                inlier_ratios.append(ir)

        eff_hz = 1000.0 / float(np.median(dts_ms)) if dts_ms else 0.0
        p99_dt = float(np.percentile(dts_ms, 99)) if dts_ms else 0.0
        print(f"  Measured rate: {eff_hz:.1f} Hz | frame dt p50={np.median(dts_ms):.1f} ms, p99={p99_dt:.1f} ms")
        print(f"  Raw zero-depth dropout: {np.mean(invalid_fracs)*100:.1f}% | near self-occlusion (<0.22 m) in 44x23: {np.mean(near_occl_fracs)*100:.2f}%")

        print("\n=== [3/4] MOUNTING POSE VERDICT (vs PROOF 30-deg ENVELOPE) ===")
        if not pitches:
            print("  [WARN] Could not fit floor plane (ensure Go2 is standing on clear flat floor 0.4-1.8 m ahead).")
        else:
            cam_pitch_world = float(np.median(pitches))
            cam_roll_world = float(np.median(rolls))
            cam_z_world = float(np.median(heights))
            rel_pitch_deg = cam_pitch_world - body_pitch_deg
            rel_roll_deg = cam_roll_world - body_roll_deg
            rel_z_base = cam_z_world - args.base_height_m

            print(f"  Floor-fit camera pose (world): pitch_down={cam_pitch_world:+.2f} deg, roll={cam_roll_world:+.2f} deg, height={cam_z_world:.3f} m (inliers={np.median(inlier_ratios)*100:.1f}%)")
            if accel_samples:
                a_mean = np.mean(accel_samples, axis=0)
                a_unit = a_mean / max(np.linalg.norm(a_mean), 1e-6)
                # D435i accel measures reaction to gravity (+g upward along world +Z in optical frame)
                imu_p, imu_r = plane_normal_to_pitch_roll_deg(-a_unit if a_unit[1] > 0 else a_unit)
                print(f"  D435i IMU gravity cross-check: pitch_down={imu_p:+.2f} deg, roll={imu_r:+.2f} deg")
            print(f"  Relative to Go2 base frame   : pitch_down={rel_pitch_deg:+.2f} deg (target {NOMINAL_PITCH_DEG:.1f} +- {DR_PITCH_TOL_DEG:.1f} deg)")
            print(f"                                 roll      ={rel_roll_deg:+.2f} deg (target 0.0 +- {DR_ROLL_TOL_DEG:.1f} deg)")
            print(f"                                 z_offset  ={rel_z_base:+.3f} m   (target +{NOMINAL_POS_BASE_M[2]:.3f} +- {DR_XYZ_TOL_M:.3f} m, assuming base_h={args.base_height_m:.2f} m)")

            pitch_ok = abs(rel_pitch_deg - NOMINAL_PITCH_DEG) <= DR_PITCH_TOL_DEG
            roll_ok = abs(rel_roll_deg) <= DR_ROLL_TOL_DEG
            rate_ok = eff_hz >= 20.0
            occl_ok = float(np.mean(near_occl_fracs)) < 0.05
            print("\n  CHECKLIST:")
            print(f"    [{'PASS' if rate_ok else 'FAIL'}] Stream >= 20 Hz ({eff_hz:.1f} Hz)")
            print(f"    [{'PASS' if pitch_ok else 'WARN'}] Pitch within 30 +- 6 deg ({rel_pitch_deg:+.2f} deg)")
            print(f"    [{'PASS' if roll_ok else 'WARN'}] Roll within 0 +- 2 deg ({rel_roll_deg:+.2f} deg)")
            print(f"    [{'PASS' if occl_ok else 'WARN'}] No self-occlusion in cropped 44x23 ({np.mean(near_occl_fracs)*100:.2f}% < 5%)")
            print("    [INFO] Also ruler-check X (left IR lens to base center ~33.4 cm) and Y (~+1.7 cm left).")

        if args.dry_run_onnx:
            print(f"\n=== [4/4] READ-ONLY ONNX GATE DRY-RUN ({args.dry_run_seconds:.0f}s — NO MOTOR OUTPUT!) ===")
            print("  Try covering the D435i lens with your hand for 2 seconds and uncovering it!")
            ctrl = ProofOnnxController(args.dry_run_onnx, num_threads=1)
            ctrl.reset(
                ang_vel_b=np.zeros(3, dtype=np.float32),
                proj_gravity_b=np.array([0.0, 0.0, -1.0], dtype=np.float32),
                cmd_vel=np.array([0.5, 0.0, 0.0], dtype=np.float32),
                q=DEFAULT_JOINT_POS,
                dq=np.zeros(12, dtype=np.float32),
                init_depth_norm=last_norm_23x44 if last_norm_23x44 is not None else np.zeros((23, 44), dtype=np.float32),
            )
            t_start = time.monotonic()
            next_depth = t_start
            while (time.monotonic() - t_start) < args.dry_run_seconds:
                now = time.monotonic()
                if now >= next_depth:
                    fr = pipe.wait_for_frames(timeout_ms=1000)
                    df = fr.get_depth_frame()
                    if df:
                        rm = np.asanyarray(df.get_data(), dtype=np.float32) * depth_scale
                        ctrl.update_depth_raw(rm)
                    next_depth = now + 0.05
                res = ctrl.step(
                    np.zeros(3, dtype=np.float32),
                    np.array([0.0, 0.0, -1.0], dtype=np.float32),
                    np.array([0.5, 0.0, 0.0], dtype=np.float32),
                    DEFAULT_JOINT_POS,
                    np.zeros(12, dtype=np.float32),
                )
                d_min = float(res.latest_depth_norm.min()) * (DEPTH_MAX_M - DEPTH_MIN_M) + DEPTH_MIN_M
                d_med = float(np.median(res.latest_depth_norm)) * (DEPTH_MAX_M - DEPTH_MIN_M) + DEPTH_MIN_M
                state_str = "OPEN  (VISION)" if res.gate_open else "CLOSED (OOD FALLBACK)"
                print(
                    f"\r  t={now - t_start:4.1f}s | GATE={state_str} | depth min/med={d_min:.2f}/{d_med:.2f}m | "
                    f"action_rms={float(np.sqrt(np.mean(res.raw_action**2))):.2f}   ",
                    end="",
                    flush=True,
                )
                time.sleep(0.02)
            print("\n  Dry-run complete (zero motor commands sent).")
    finally:
        pipe.stop()


if __name__ == "__main__":
    main()
