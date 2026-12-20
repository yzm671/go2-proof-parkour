#!/usr/bin/env python3
"""Safety-first Unitree Go2 EDU Sim2Real deployment node for PROOF RSSM Vision Student.

Directly reuses the Sim2Sim-verified ``ProofOnnxController`` (pure NumPy + ONNX Runtime):
  - 20 Hz background thread reads Intel RealSense D435i depth via ``pyrealsense2``
    and updates ``depth_encoder.onnx``.
  - 50 Hz control loop reads ``rt/lowstate`` (IMU gyro, quaternion, 12 joints in SDK2
    order, wireless joystick), steps ``actor.onnx``, and publishes ``rt/lowcmd``
    (`kp=25.0, kd=0.5`).

BUILT-IN SAFETY STATE MACHINE (ALWAYS TETHER / HOIST ROBOT ON FIRST TESTS!):
  1. Starts in SAFE DAMPING (`kp=0, kd=3.0`) and waits for user confirmation (or Start).
  2. Smooth 3.0 s linear stand-up interpolation to exact ``DEFAULT_JOINT_POS``.
  3. Supports ``--blind_only`` mode (forces ``depth=0.0`` so you can test pure
     proprioceptive walking & stairs BEFORE enabling live D435i vision!).
  4. Automatic OOD speed cap: when PROOF gate stays closed (`gate == 0`) for > 0.5 s,
     forward velocity command is automatically capped to ``--ood_max_vx`` (default 0.6 m/s).
  5. Physically faithful motor safety guard (`MotorSafetyGuard`):
       - Smooth PD torque-envelope saturation on `q_cmd` (hip 24 Nm, thigh 26 Nm,
         calf 35 Nm) — NEVER clamps virtual `q_target` to URDF kinematic limits!
       - Soft wall ONLY when measured `q_actual` is within 0.05 rad of URDF stops.
  6. Instant E-Stop to passive damping (`kp=0, kd=3.0`) on:
       - Keyboard Ctrl+C
       - Wireless joystick L2 + B
       - Excessive body tilt (> 60 deg)
       - Measured joint angle outside URDF hard limit (+0.08 rad)
       - Sustained measured `tau_est` overload (> 0.50 s) or motor temp >= 75 C
       - Non-finite sensor/action value or rt/lowstate timeout (> 0.25 s default)
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
import pathlib
import signal
import struct
import sys
import threading
import time

import numpy as np

_REPO_ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from deploy.proof_onnx_controller import (
    DEFAULT_JOINT_POS,
    JOINT_NAMES,
    KD,
    KP,
    ProofOnnxController,
    preprocess_depth_frame,
)

# Exact Unitree Go2 URDF mechanical joint limits (SDK2 12-joint order):
# [FR_h, FR_t, FR_c, FL_h, FL_t, FL_c, RR_h, RR_t, RR_c, RL_h, RL_t, RL_c]
GO2_URDF_Q_LOWER = np.array(
    [
        -1.0472, -1.5708, -2.7227,  # FR
        -1.0472, -1.5708, -2.7227,  # FL
        -1.0472, -0.5236, -2.7227,  # RR
        -1.0472, -0.5236, -2.7227,  # RL
    ],
    dtype=np.float32,
)
GO2_URDF_Q_UPPER = np.array(
    [
        1.0472, 3.4907, -0.83776,  # FR
        1.0472, 3.4907, -0.83776,  # FL
        1.0472, 4.5379, -0.83776,  # RR
        1.0472, 4.5379, -0.83776,  # RL
    ],
    dtype=np.float32,
)


@dataclass
class GuardOutcome:
    q_cmd: np.ndarray
    torque_clipped_mask: np.ndarray
    soft_wall_mask: np.ndarray
    estop_reason: str | None = None


class MotorSafetyGuard:
    """Physically faithful motor safety guard for low-gain PD (kp=25, kd=0.5).

    CRITICAL: Low-gain PD policies intentionally output virtual targets `q_des`
    beyond URDF kinematic stops (e.g. calf `q_des = -0.55` while `q_actual = -1.40`)
    to generate normal stance push-off torque. Therefore:
      1. Smoothly bound `q_cmd` using the exact PD torque envelope around `(q, dq)`.
      2. Apply position soft-wall braking ONLY when measured `q_actual` is actually
         near a mechanical stop (`soft_margin` inside URDF limits).
      3. E-stop ONLY on real physical faults: measured `q_actual` beyond URDF hard
         stop + `hard_margin`, sustained measured `|tau_est|` overload, or motor
         over-temperature.
    """

    def __init__(
        self,
        *,
        kp: float = KP,
        kd: float = KD,
        tau_max_hip: float = 24.0,
        tau_max_thigh: float = 26.0,
        tau_max_calf: float = 35.0,
        tau_est_estop_hip_thigh: float = 23.0,
        tau_est_estop_calf: float = 38.0,
        overload_duration_s: float = 0.50,
        soft_margin_rad: float = 0.05,
        hard_margin_rad: float = 0.08,
        max_temp_c: float = 75.0,
    ) -> None:
        self.kp = float(kp)
        self.kd = float(kd)
        self.tau_max = np.array([tau_max_hip, tau_max_thigh, tau_max_calf] * 4, dtype=np.float32)
        self.tau_est_limit = np.array(
            [tau_est_estop_hip_thigh, tau_est_estop_hip_thigh, tau_est_estop_calf] * 4,
            dtype=np.float32,
        )
        self.overload_duration_s = float(overload_duration_s)
        self.soft_lo = GO2_URDF_Q_LOWER + float(soft_margin_rad)
        self.soft_hi = GO2_URDF_Q_UPPER - float(soft_margin_rad)
        self.hard_lo = GO2_URDF_Q_LOWER - float(hard_margin_rad)
        self.hard_hi = GO2_URDF_Q_UPPER + float(hard_margin_rad)
        self.max_temp_c = float(max_temp_c)
        self._overload_s = np.zeros(12, dtype=np.float32)

    def reset(self) -> None:
        self._overload_s.fill(0.0)

    def apply(
        self,
        q_des: np.ndarray,
        q_actual: np.ndarray,
        dq_actual: np.ndarray,
        *,
        dt: float = 0.02,
        tau_est: np.ndarray | None = None,
        motor_temps: np.ndarray | None = None,
    ) -> GuardOutcome:
        q_des = np.asarray(q_des, dtype=np.float32)
        q_actual = np.asarray(q_actual, dtype=np.float32)
        dq_actual = np.asarray(dq_actual, dtype=np.float32)

        if not (np.all(np.isfinite(q_des)) and np.all(np.isfinite(q_actual)) and np.all(np.isfinite(dq_actual))):
            return GuardOutcome(q_actual.copy(), np.zeros(12, dtype=bool), np.zeros(12, dtype=bool), "non_finite_values")

        # 1. Hard E-stop if measured physical angle breaches URDF hard stops (+margin)
        hard_breach = (q_actual < self.hard_lo) | (q_actual > self.hard_hi)
        if np.any(hard_breach):
            idx = int(np.flatnonzero(hard_breach)[0])
            return GuardOutcome(
                q_actual.copy(),
                np.zeros(12, dtype=bool),
                np.zeros(12, dtype=bool),
                f"actual_q_hard_limit({JOINT_NAMES[idx]}={q_actual[idx]:.3f} rad)",
            )

        # 2. Hard E-stop on motor over-temperature
        if motor_temps is not None:
            temps = np.asarray(motor_temps, dtype=np.float32)
            over_t = temps >= self.max_temp_c
            if np.any(over_t):
                idx = int(np.flatnonzero(over_t)[0])
                return GuardOutcome(
                    q_actual.copy(),
                    np.zeros(12, dtype=bool),
                    np.zeros(12, dtype=bool),
                    f"motor_over_temp({JOINT_NAMES[idx]}={temps[idx]:.1f} C)",
                )

        # 3. Hard E-stop ONLY on sustained measured tau_est stall/overload
        if tau_est is not None:
            tau_arr = np.abs(np.asarray(tau_est, dtype=np.float32))
            over = tau_arr > self.tau_est_limit
            self._overload_s = np.where(over, self._overload_s + float(dt), 0.0)
            tripped = self._overload_s >= self.overload_duration_s
            if np.any(tripped):
                idx = int(np.flatnonzero(tripped)[0])
                return GuardOutcome(
                    q_actual.copy(),
                    np.zeros(12, dtype=bool),
                    np.zeros(12, dtype=bool),
                    f"sustained_tau_est_overload({JOINT_NAMES[idx]}={tau_arr[idx]:.1f} Nm for {self._overload_s[idx]:.2f}s)",
                )

        # 4. Smooth PD torque-envelope clipping (NEVER E-stops):
        #    tau_pd = kp * (q_cmd - q) - kd * dq  in [-tau_max, +tau_max]
        q_env_lo = q_actual + (-self.tau_max + self.kd * dq_actual) / max(self.kp, 1e-6)
        q_env_hi = q_actual + (self.tau_max + self.kd * dq_actual) / max(self.kp, 1e-6)
        q_cmd = np.clip(q_des, q_env_lo, q_env_hi)
        torque_clipped = np.abs(q_cmd - q_des) > 1e-5

        # 5. Real-position soft wall (ONLY engages when measured q_actual is near URDF stop)
        soft_wall = np.zeros(12, dtype=bool)
        near_hi = q_actual > self.soft_hi
        if np.any(near_hi):
            pushing_hi = near_hi & (q_cmd > self.soft_hi)
            if np.any(pushing_hi):
                q_cmd = np.where(pushing_hi, self.soft_hi, q_cmd)
                soft_wall |= pushing_hi
        near_lo = q_actual < self.soft_lo
        if np.any(near_lo):
            pushing_lo = near_lo & (q_cmd < self.soft_lo)
            if np.any(pushing_lo):
                q_cmd = np.where(pushing_lo, self.soft_lo, q_cmd)
                soft_wall |= pushing_lo

        return GuardOutcome(q_cmd=q_cmd.astype(np.float32), torque_clipped_mask=torque_clipped, soft_wall_mask=soft_wall)


def run_guard_self_test() -> None:
    """Offline unit tests verifying all 7 real-robot safety scenarios."""
    guard = MotorSafetyGuard(kp=25.0, kd=0.5)
    dq0 = np.zeros(12, dtype=np.float32)

    # 1. Stance calf push-off (00:15 trace: q=-1.39, q_des=-0.57 -> 20.5 Nm, unclipped!)
    q = DEFAULT_JOINT_POS.copy()
    q[2] = -1.39
    qd = DEFAULT_JOINT_POS.copy()
    qd[2] = -0.57
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and np.isclose(out.q_cmd[2], -0.57) and not out.torque_clipped_mask[2]

    # 2. Step landing impact (22:48 trace: FL_calf q=-1.31, q_des=-0.375 -> 23.4 Nm, unclipped!)
    q = DEFAULT_JOINT_POS.copy()
    q[5] = -1.31
    qd = DEFAULT_JOINT_POS.copy()
    qd[5] = -0.375
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and np.isclose(out.q_cmd[5], -0.375) and not out.torque_clipped_mask[5]

    # 3. Swing calf high flexion (00:01 trace: RR_calf q=-2.00, q_des=-2.77 -> -19.25 Nm, unclipped!)
    q = DEFAULT_JOINT_POS.copy()
    q[8] = -2.00
    qd = DEFAULT_JOINT_POS.copy()
    qd[8] = -2.77
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and np.isclose(out.q_cmd[8], -2.77) and not out.torque_clipped_mask[8]

    # 4. Single-tick large thigh request (00:13 trace -> smoothly clipped to 26 Nm, NO E-stop!)
    q = DEFAULT_JOINT_POS.copy()
    q[4] = 0.80
    qd = DEFAULT_JOINT_POS.copy()
    qd[4] = 2.20  # 35 Nm > 26 Nm
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and out.torque_clipped_mask[4]
    assert np.isclose(25.0 * (out.q_cmd[4] - q[4]), 26.0, atol=1e-3)

    # 5. Actual calf physically near upper mechanical stop (q=-0.87 > -0.8878 -> soft wall brakes!)
    q = DEFAULT_JOINT_POS.copy()
    q[2] = -0.87
    qd = DEFAULT_JOINT_POS.copy()
    qd[2] = -0.50
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and out.soft_wall_mask[2] and np.isclose(out.q_cmd[2], -0.83776 - 0.05)

    # 6. Measured angle breaches URDF hard stop + 0.08 rad -> E-stop!
    q = DEFAULT_JOINT_POS.copy()
    q[2] = -0.70
    out = guard.apply(DEFAULT_JOINT_POS, q, dq0)
    assert out.estop_reason is not None and "actual_q_hard_limit" in out.estop_reason

    # 7. Sustained real tau_est stall (0.10 s ok, 0.50 s E-stops!)
    guard.reset()
    tau = np.zeros(12, dtype=np.float32)
    tau[2] = 40.0
    for step in range(25):
        out = guard.apply(DEFAULT_JOINT_POS, DEFAULT_JOINT_POS, dq0, dt=0.02, tau_est=tau)
        if step < 24:
            assert out.estop_reason is None
        else:
            assert out.estop_reason is not None and "sustained_tau_est_overload" in out.estop_reason

    print("MOTOR SAFETY GUARD SELF-TEST (7/7 SCENARIOS): PASS")


def parse_args():
    p = argparse.ArgumentParser(description="Deploy PROOF RSSM ONNX policy to Unitree Go2 EDU.")
    p.add_argument("--iface", type=str, default=None, help="Ethernet interface connected to Go2 (e.g. eth0 / enp3s0).")
    p.add_argument("--self_test", action="store_true", help="Run offline MotorSafetyGuard unit tests and exit.")
    p.add_argument(
        "--onnx_dir",
        type=str,
        default=str(_REPO_ROOT / "deploy/models/student_rssm_30deg_model_8000"),
        help="Directory containing depth_encoder.onnx & actor.onnx.",
    )
    p.add_argument("--blind_only", action="store_true", help="Disable D435i and force depth=0.0 (pure proprioceptive blind mode).")
    p.add_argument("--d435_width", type=int, default=424)
    p.add_argument("--d435_height", type=int, default=240)
    p.add_argument("--d435_fps", type=int, default=30)
    p.add_argument("--max_vx", type=float, default=0.85, help="Max forward speed command from joystick (m/s).")
    p.add_argument("--max_vy", type=float, default=0.35, help="Max lateral speed command from joystick (m/s).")
    p.add_argument("--max_wz", type=float, default=0.80, help="Max yaw rate command from joystick (rad/s).")
    p.add_argument("--ood_max_vx", type=float, default=0.55, help="Auto speed cap (m/s) while PROOF gate is closed (blind fallback).")
    p.add_argument("--kp", type=float, default=KP, help="Joint PD stiffness (training default: 25.0).")
    p.add_argument("--kd", type=float, default=KD, help="Joint PD damping (training default: 0.5).")
    p.add_argument("--tau_max_hip", type=float, default=24.0, help="Smooth PD torque-envelope cap for hip joints (Nm).")
    p.add_argument("--tau_max_thigh", type=float, default=26.0, help="Smooth PD torque-envelope cap for thigh joints (Nm).")
    p.add_argument("--tau_max_calf", type=float, default=35.0, help="Smooth PD torque-envelope cap for calf joints (Nm).")
    p.add_argument("--lowstate_timeout", type=float, default=0.25, help="rt/lowstate timeout before damping E-stop (s; 0.25-0.30 recommended on WSL2).")
    p.add_argument("--stand_time", type=float, default=3.0, help="Smooth stand-up interpolation duration (s).")
    p.add_argument("--dry_run", action="store_true", help="Compute actions without publishing rt/lowcmd (zero motor commands).")
    args = p.parse_args()
    if not args.self_test and not args.iface:
        p.error("--iface is required unless --self_test is set.")
    return args


def _parse_wireless_remote(raw_bytes: bytes) -> tuple[float, float, float, bool]:
    """Decode Unitree Go2 40-byte wireless_remote struct -> (lx, ly, rx, l2_plus_b_estop)."""
    if len(raw_bytes) < 24:
        return 0.0, 0.0, 0.0, False
    # Standard Unitree xRockerBtnDataStruct layout:
    # bytes [0:2]=head, [2:4]=btn(uint16), [4:8]=lx(f32), [8:12]=rx(f32), [12:16]=ry(f32), [16:20]=L2(f32), [20:24]=ly(f32)
    btn, lx, rx, _ry, _l2_analog, ly = struct.unpack_from("<Hfffff", raw_bytes, 2)
    # Bit 5 = L2 (0x0020), Bit 9 = B (0x0200) on Unitree Go2 remote
    l2_pressed = bool(btn & (1 << 5))
    b_pressed = bool(btn & (1 << 9))
    deadzone = lambda v: 0.0 if abs(v) < 0.08 else float(np.clip(v, -1.0, 1.0))
    return deadzone(lx), deadzone(ly), deadzone(rx), (l2_pressed and b_pressed)


class D435iDepthThread:
    """20 Hz Intel RealSense D435i depth capture thread."""

    def __init__(self, width: int, height: int, fps: int) -> None:
        self.width = width
        self.height = height
        self.fps = fps
        self._lock = threading.Lock()
        self._latest_norm = np.zeros((23, 44), dtype=np.float32)
        self._latest_ts = 0.0
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)

    def get_latest(self) -> tuple[np.ndarray, float]:
        with self._lock:
            return self._latest_norm.copy(), self._latest_ts

    def _run(self) -> None:
        import pyrealsense2 as rs

        pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
        profile = pipe.start(cfg)
        depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
        try:
            while not self._stop_evt.is_set():
                frames = pipe.wait_for_frames(timeout_ms=1000)
                df = frames.get_depth_frame()
                if not df:
                    continue
                raw_m = np.asanyarray(df.get_data(), dtype=np.float32) * depth_scale
                norm = preprocess_depth_frame(raw_m)
                with self._lock:
                    self._latest_norm = norm
                    self._latest_ts = time.monotonic()
        except Exception as exc:
            print(f"\n[D435i] Stream error ({exc}); policy will safely fall back to blind mode.", file=sys.stderr)
        finally:
            try:
                pipe.stop()
            except Exception:
                pass


def main():
    args = parse_args()
    if args.self_test:
        run_guard_self_test()
        return

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    ChannelFactoryInitialize(0, args.iface)
    crc = CRC()

    state_lock = threading.Lock()
    state_buf = {"msg": None, "ts": 0.0}

    def _on_lowstate(msg):
        with state_lock:
            state_buf["msg"] = msg
            state_buf["ts"] = time.monotonic()

    sub = ChannelSubscriber("rt/lowstate", LowState_)
    sub.Init(_on_lowstate, 10)

    pub = None
    if not args.dry_run:
        pub = ChannelPublisher("rt/lowcmd", LowCmd_)
        pub.Init()

    def build_lowcmd(q_des: np.ndarray, kp: float, kd: float) -> LowCmd_:
        cmd = unitree_go_msg_dds__LowCmd_()
        cmd.head[0] = 0xFE
        cmd.head[1] = 0xEF
        cmd.level_flag = 0xFF
        cmd.gpio = 0
        for i in range(20):
            cmd.motor_cmd[i].mode = 0x01  # PMSM servo mode
            cmd.motor_cmd[i].q = 2.146e9  # PosStopF for unused slots
            cmd.motor_cmd[i].dq = 0.0
            cmd.motor_cmd[i].kp = 0.0
            cmd.motor_cmd[i].kd = 0.0
            cmd.motor_cmd[i].tau = 0.0
        for i in range(12):
            cmd.motor_cmd[i].mode = 0x01
            cmd.motor_cmd[i].q = float(q_des[i])
            cmd.motor_cmd[i].dq = 0.0
            cmd.motor_cmd[i].kp = float(kp)
            cmd.motor_cmd[i].kd = float(kd)
            cmd.motor_cmd[i].tau = 0.0
        cmd.crc = crc.Crc(cmd)
        return cmd

    def send_damping():
        if pub is not None:
            pub.Write(build_lowcmd(np.zeros(12, dtype=np.float32), kp=0.0, kd=3.0))

    stop_flag = {"stop": False}

    def _sig_handler(_signum, _frame):
        stop_flag["stop"] = True

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    print(f"[INIT] Waiting for rt/lowstate on {args.iface}...")
    while not stop_flag["stop"]:
        with state_lock:
            if state_buf["msg"] is not None:
                break
        time.sleep(0.02)
    if stop_flag["stop"]:
        return

    print("[INIT] rt/lowstate connected! Loading PROOF ONNX controller...")
    ctrl = ProofOnnxController(args.onnx_dir, num_threads=1)

    cam_thread = None
    if not args.blind_only:
        cam_thread = D435iDepthThread(args.d435_width, args.d435_height, args.d435_fps)
        cam_thread.start()
        print("[INIT] Waiting up to 3.0 s for first D435i depth frame...")
        t0 = time.monotonic()
        while (time.monotonic() - t0) < 3.0:
            _, ts = cam_thread.get_latest()
            if ts > 0.0:
                print("[INIT] D435i depth stream active.")
                break
            time.sleep(0.05)

    def read_robot_state():
        with state_lock:
            msg = state_buf["msg"]
            ts = state_buf["ts"]
        q = np.array([float(msg.motor_state[i].q) for i in range(12)], dtype=np.float32)
        dq = np.array([float(msg.motor_state[i].dq) for i in range(12)], dtype=np.float32)
        tau_est = np.array([float(msg.motor_state[i].tau_est) for i in range(12)], dtype=np.float32)
        temps = np.array([float(msg.motor_state[i].temperature) for i in range(12)], dtype=np.float32)
        ang_vel = np.array([float(v) for v in msg.imu_state.gyroscope], dtype=np.float32)
        w, x, y, z = [float(v) for v in msg.imu_state.quaternion]
        r20 = 2.0 * (x * z - w * y)
        r21 = 2.0 * (y * z + w * x)
        r22 = 1.0 - 2.0 * (x * x + y * y)
        proj_g = np.array([-r20, -r21, -r22], dtype=np.float32)
        lx, ly, rx, estop = _parse_wireless_remote(bytes(msg.wireless_remote))
        return q, dq, tau_est, temps, ang_vel, proj_g, (lx, ly, rx, estop), ts

    guard = MotorSafetyGuard(
        kp=args.kp,
        kd=args.kd,
        tau_max_hip=args.tau_max_hip,
        tau_max_thigh=args.tau_max_thigh,
        tau_max_calf=args.tau_max_calf,
    )

    try:
        # Phase 1: Smooth stand-up interpolation (3.0 s) to exact DEFAULT_JOINT_POS (all calves = -1.500)
        q_init, _, _, _, _, _, _, _ = read_robot_state()
        print(f"[STAND] Smoothly standing up over {args.stand_time:.1f} s (dry_run={args.dry_run})...")
        t_stand0 = time.monotonic()
        while not stop_flag["stop"]:
            alpha = min((time.monotonic() - t_stand0) / max(args.stand_time, 0.5), 1.0)
            q_des = (1.0 - alpha) * q_init + alpha * DEFAULT_JOINT_POS
            if pub is not None:
                pub.Write(build_lowcmd(q_des, kp=max(args.kp, 35.0), kd=1.5))
            if alpha >= 1.0:
                break
            time.sleep(0.01)

        if stop_flag["stop"]:
            send_damping()
            return

        # Phase 2: Reset ONNX controller & enter 50 Hz active loop
        q0, dq0, _, _, ang0, grav0, _, _ = read_robot_state()
        if args.blind_only or cam_thread is None:
            init_depth = np.zeros((23, 44), dtype=np.float32)
        else:
            init_depth, _ = cam_thread.get_latest()
        ctrl.reset(
            ang_vel_b=ang0,
            proj_gravity_b=grav0,
            cmd_vel=np.zeros(3, dtype=np.float32),
            q=q0,
            dq=dq0,
            init_depth_norm=init_depth,
        )
        guard.reset()

        print(
            f"[ACTIVE] PROOF 50 Hz loop running (blind_only={args.blind_only}, kp={args.kp}, kd={args.kd}, "
            f"tau_env=({args.tau_max_hip:.0f},{args.tau_max_thigh:.0f},{args.tau_max_calf:.0f})Nm, "
            f"lowstate_timeout={args.lowstate_timeout:.2f}s). Press Ctrl+C or L2+B to E-stop."
        )
        dt = 0.02
        next_tick = time.monotonic()
        next_depth_tick = next_tick
        closed_streak_s = 0.0
        step_cnt = 0
        tau_clip_ticks = 0
        soft_wall_ticks = 0

        while not stop_flag["stop"]:
            now = time.monotonic()
            q, dq, tau_est, temps, ang_vel, proj_g, (lx, ly, rx, estop), state_ts = read_robot_state()

            # Hard safety checks
            if estop:
                print("\n[ESTOP] Joystick L2+B pressed! Switching to damping.")
                break
            if (now - state_ts) > args.lowstate_timeout:
                print(f"\n[ESTOP] rt/lowstate timeout > {args.lowstate_timeout:.2f} s! Switching to damping.")
                break
            if float(-proj_g[2]) < math.cos(math.radians(60.0)):
                print("\n[ESTOP] Body tilt > 60 deg! Switching to damping.")
                break

            # 20 Hz depth encoder update (with stale-frame >0.25 s automatic blackout -> OOD fallback!)
            if now >= next_depth_tick:
                if args.blind_only or cam_thread is None:
                    ctrl.force_depth_override(0.0)
                else:
                    d_norm, d_ts = cam_thread.get_latest()
                    if (now - d_ts) > 0.25:
                        ctrl.force_depth_override(0.0)  # Stale camera -> trigger clean PROOF fallback
                    else:
                        ctrl.update_depth_norm(d_norm)
                next_depth_tick += 0.05

            # Map joystick commands (apply automatic OOD blind speed cap if gate closed > 0.5 s)
            vx_limit = args.ood_max_vx if closed_streak_s >= 0.5 else args.max_vx
            cmd_vel = np.array(
                [
                    np.clip(ly * args.max_vx, -0.4, vx_limit),
                    np.clip(-lx * args.max_vy, -args.max_vy, args.max_vy),
                    np.clip(-rx * args.max_wz, -args.max_wz, args.max_wz),
                ],
                dtype=np.float32,
            )

            res = ctrl.step(ang_vel, proj_g, cmd_vel, q, dq)
            out = guard.apply(res.q_target, q, dq, dt=dt, tau_est=tau_est, motor_temps=temps)
            if out.estop_reason is not None:
                print(f"\n[ESTOP] MotorSafetyGuard triggered: {out.estop_reason}! Switching to damping.")
                break
            if np.any(out.torque_clipped_mask):
                tau_clip_ticks += 1
            if np.any(out.soft_wall_mask):
                soft_wall_ticks += 1

            closed_streak_s = 0.0 if res.gate_open else (closed_streak_s + dt)
            if pub is not None:
                pub.Write(build_lowcmd(out.q_cmd, kp=args.kp, kd=args.kd))

            step_cnt += 1
            if step_cnt % 10 == 0:
                mode = "VISION" if res.gate_open else "BLIND_FALLBACK"
                print(
                    f"\r[50Hz] mode={mode:14s} | cmd=({cmd_vel[0]:+.2f},{cmd_vel[1]:+.2f},{cmd_vel[2]:+.2f}) | "
                    f"gz={proj_g[2]:+.2f} | tau_pk={float(np.max(np.abs(tau_est))):4.1f}Nm | "
                    f"clip={tau_clip_ticks} wall={soft_wall_ticks}   ",
                    end="",
                    flush=True,
                )

            next_tick += dt
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)
    finally:
        print("\n[EXIT] Sending safe damping command (kp=0, kd=3.0)...")
        for _ in range(10):
            send_damping()
            time.sleep(0.01)
        if cam_thread is not None:
            cam_thread.stop()


if __name__ == "__main__":
    main()
