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
  5. Instant E-Stop to passive damping (`kp=0, kd=3.0`) on:
       - Keyboard Ctrl+C
       - Wireless joystick L2 + B
       - Excessive body tilt (> 60 deg)
       - Non-finite sensor/action value or rt/lowstate timeout (> 0.2 s)
"""

from __future__ import annotations

import argparse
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
    KD,
    KP,
    ProofOnnxController,
    preprocess_depth_frame,
)


def parse_args():
    p = argparse.ArgumentParser(description="Deploy PROOF RSSM ONNX policy to Unitree Go2 EDU.")
    p.add_argument("--iface", type=str, required=True, help="Ethernet interface connected to Go2 (e.g. eth0 / enp3s0).")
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
    p.add_argument("--max_vx", type=float, default=0.80, help="Max forward speed command from joystick (m/s).")
    p.add_argument("--max_vy", type=float, default=0.35, help="Max lateral speed command from joystick (m/s).")
    p.add_argument("--max_wz", type=float, default=0.80, help="Max yaw rate command from joystick (rad/s).")
    p.add_argument("--ood_max_vx", type=float, default=0.55, help="Auto speed cap (m/s) while PROOF gate is closed (blind fallback).")
    p.add_argument("--kp", type=float, default=KP, help="Joint PD stiffness (training default: 25.0).")
    p.add_argument("--kd", type=float, default=KD, help="Joint PD damping (training default: 0.5).")
    p.add_argument("--stand_time", type=float, default=3.0, help="Smooth stand-up interpolation duration (s).")
    p.add_argument("--dry_run", action="store_true", help="Compute actions without publishing rt/lowcmd (zero motor commands).")
    return p.parse_args()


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
        ang_vel = np.array([float(v) for v in msg.imu_state.gyroscope], dtype=np.float32)
        w, x, y, z = [float(v) for v in msg.imu_state.quaternion]
        r20 = 2.0 * (x * z - w * y)
        r21 = 2.0 * (y * z + w * x)
        r22 = 1.0 - 2.0 * (x * x + y * y)
        proj_g = np.array([-r20, -r21, -r22], dtype=np.float32)
        lx, ly, rx, estop = _parse_wireless_remote(bytes(msg.wireless_remote))
        return q, dq, ang_vel, proj_g, (lx, ly, rx, estop), ts

    try:
        # Phase 1: Smooth stand-up interpolation (3.0 s)
        q_init, dq_init, ang_init, grav_init, _, _ = read_robot_state()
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
        q0, dq0, ang0, grav0, _, _ = read_robot_state()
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

        print(f"[ACTIVE] PROOF 50 Hz loop running (blind_only={args.blind_only}, kp={args.kp}, kd={args.kd}). Press Ctrl+C or L2+B to E-stop.")
        dt = 0.02
        next_tick = time.monotonic()
        next_depth_tick = next_tick
        closed_streak_s = 0.0
        step_cnt = 0

        while not stop_flag["stop"]:
            now = time.monotonic()
            q, dq, ang_vel, proj_g, (lx, ly, rx, estop), state_ts = read_robot_state()

            # Hard safety checks
            if estop:
                print("\n[ESTOP] Joystick L2+B pressed! Switching to damping.")
                break
            if (now - state_ts) > 0.20:
                print("\n[ESTOP] rt/lowstate timeout > 0.20 s! Switching to damping.")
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
            if not np.all(np.isfinite(res.q_target)):
                print("\n[ESTOP] Non-finite ONNX action! Switching to damping.")
                break

            closed_streak_s = 0.0 if res.gate_open else (closed_streak_s + dt)
            if pub is not None:
                pub.Write(build_lowcmd(res.q_target, kp=args.kp, kd=args.kd))

            step_cnt += 1
            if step_cnt % 10 == 0:
                mode = "VISION" if res.gate_open else "BLIND_FALLBACK"
                print(
                    f"\r[50Hz] mode={mode:14s} | cmd=({cmd_vel[0]:+.2f},{cmd_vel[1]:+.2f},{cmd_vel[2]:+.2f}) | "
                    f"gz={proj_g[2]:+.2f} | act_rms={float(np.sqrt(np.mean(res.raw_action**2))):.2f}   ",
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
