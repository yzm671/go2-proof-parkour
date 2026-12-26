#!/usr/bin/env python3
"""Turn-key Unitree Go2 EDU + 30-deg RealSense D435i Sim2Real node for PROOF.

DESIGN PRINCIPLE:
  Run this script DIRECTLY as-is. Do NOT wrap it in custom controllers or add
  kinematic clamping on virtual PD targets (`q_target`). Every threshold below
  was validated end-to-end in MuJoCo Sim2Sim at the calibrated Go2 EDU D435i
  pose (z=62 mm, pitch=33.26 deg down, roll=-0.96 deg, 424x240 @ 30 fps) with
  ZERO false safety triggers across flat walking, 12-28 cm steps/platforms,
  hurdles, stairs, and OOD camera blackout fallback.

STATE MACHINE:
  1. WAIT_START : Sends passive damping (kp=0, kd=3.0) at 50 Hz; waits for
                  Remote `Start` OR terminal `Enter` (or `--auto_start`).
  2. STAND_UP   : 3.0 s cosine-eased stand-up from live q -> exact
                  DEFAULT_JOINT_POS (all calves = -1.500 rad) at kp=40, kd=1.5,
                  followed by 0.4 s settle + 0.4 s smooth gain ramp to kp=25, kd=0.5.
  3. WALK       : 50 Hz `actor.onnx` + 20 Hz D435i `depth_encoder.onnx` with:
                    - Smooth joystick slew-rate limiter
                    - Automatic OOD blind-fallback speed cap (<= 0.55 m/s)
                    - Physically faithful `MotorSafetyGuard` (smooth torque
                      envelope + real-angle soft wall; ONLY 6 real E-stops)
  4. LIE_DOWN   : Triggered anytime by pressing Remote `B` (without `L2`):
                  smooth 2.0 s cosine crouch -> passive damping -> clean exit.

HARD E-STOP (instant kp=0, kd=3.0 -> clean exit & black-box log flush):
  1. Remote `L2 + B` or Keyboard `Ctrl+C`
  2. Body tilt > 65 deg
  3. Measured `q_actual` outside Go2 URDF hard stop + 0.30 rad (encoder fault)
  4. Sustained measured `|tau_est|` overload (>= 0.60 s continuous stall)
  5. Motor temperature >= 78 C
  6. Non-finite sensor/action value OR `rt/lowstate` silent > 0.30 s (configurable)

AUTOMATIC FLIGHT RECORDER:
  Buffers the last 250 steps (5.0 s @ 50 Hz) in RAM (zero I/O during walking)
  and automatically writes `summary.json`, `telemetry.csv`, and `depth_tail.npz`
  (last 25 preprocessed 23x44 depth frames) on exit/stop under `--log_dir`.
"""

from __future__ import annotations

import argparse
from collections import deque
import csv
from dataclasses import dataclass
from datetime import datetime
import hashlib
import json
import math
import pathlib
import select
import signal
import socket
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

# Calibrated Go2 EDU + Unitree head-top D435i profile (measured 2026-12-20)
CALIBRATED_MOUNT_PROFILE = {
    "mount": "Unitree Go2 native head-top adjustable bracket (upright, centered)",
    "pos_base_m": [0.334, 0.017, 0.062],
    "pitch_down_deg": 33.26,
    "roll_deg": -0.96,
    "stream_w_h_fps": [424, 240, 30],
    "fx_fy_cx_cy": [211.8, 211.8, 213.2, 120.0],
    "near_occlusion_pct": 0.0,
}

# Safe nose-up crouched lying-down posture (SDK2 12-joint order).
# Front legs stay ~3 cm higher (hip_h=12.4 cm vs rear 9.3 cm -> ~-4.5 deg nose-up pitch,
# matching factory `mcf` lie-down) so the chin-mounted Unitree L1 spinning rotor NEVER
# contacts the floor/foam mat during crouch (preventing the 7 s L1 motor stall/reset!).
LIE_DOWN_JOINT_POS = np.array(
    [
        0.0, 1.18, -2.55,  # FR (nose-up clearance for chin L1)
        0.0, 1.18, -2.55,  # FL
        0.0, 1.30, -2.70,  # RR (rear touches down first)
        0.0, 1.30, -2.70,  # RL
    ],
    dtype=np.float32,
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
class RemoteState:
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    start: bool = False
    btn_a: bool = False
    btn_b: bool = False
    btn_x: bool = False
    btn_y: bool = False
    l2: bool = False
    estop: bool = False  # L2 + B


@dataclass
class GuardOutcome:
    q_cmd: np.ndarray
    torque_clipped_mask: np.ndarray
    soft_wall_mask: np.ndarray
    estop_reason: str | None = None


def cosine_alpha(t_ratio: float) -> float:
    """Zero-jerk cosine ease in [0, 1]."""
    u = float(np.clip(t_ratio, 0.0, 1.0))
    return 0.5 * (1.0 - math.cos(math.pi * u))


def parse_wireless_remote(raw_bytes: bytes) -> RemoteState:
    """Decode Unitree Go2 40-byte xRockerBtnDataStruct.

    Layout: <2s H 5f 16s  (head[2], btn(u16), lx, rx, ry, L2_analog, ly, idle[16]).
    Button bits: start=bit2, L2=bit5, A=bit8, B=bit9, X=bit10, Y=bit11.
    """
    if len(raw_bytes) < 24:
        return RemoteState()
    btn, lx, rx, ry, l2_analog, ly = struct.unpack_from("<Hfffff", raw_bytes, 2)
    start = bool(btn & (1 << 2))
    l2 = bool(btn & (1 << 5)) or (float(l2_analog) > 0.5)
    btn_a = bool(btn & (1 << 8))
    btn_b = bool(btn & (1 << 9))
    btn_x = bool(btn & (1 << 10))
    btn_y = bool(btn & (1 << 11))

    def dz(v: float) -> float:
        if not math.isfinite(v) or abs(v) < 0.08:
            return 0.0
        return float(np.clip(v, -1.0, 1.0))

    return RemoteState(
        lx=dz(lx),
        ly=dz(ly),
        rx=dz(rx),
        ry=dz(ry),
        start=start,
        btn_a=btn_a,
        btn_b=btn_b,
        btn_x=btn_x,
        btn_y=btn_y,
        l2=l2,
        estop=(l2 and btn_b),
    )


class NavUdpBridge:
    """Non-blocking loopback UDP bridge isolating 50 Hz motor control from high-level nav.

    Inbound (`127.0.0.1:rx_port`, Nav -> LowLevel JSON):
      {"seq": int, "ts": float, "nav_active": bool, "vx": float, "vy": float, "wz": float}
    Outbound (`127.0.0.1:tx_port`, LowLevel -> Nav JSON):
      {"t_s": float, "state": str, "auto_mode": bool, "gate_open": bool,
       "gate_closed_s": float, "tilt_deg": float, "cmd_vel": [vx, vy, wz],
       "max_tau_est": float, "nav_age_ms": float}
    """

    def __init__(
        self,
        *,
        host: str = "127.0.0.1",
        rx_port: int = 15001,
        tx_port: int = 15002,
        watchdog_s: float = 0.30,
    ) -> None:
        self.host = str(host)
        self.tx_port = int(tx_port)
        self.watchdog_s = float(watchdog_s)
        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind((self.host, int(rx_port)))
        self._rx_sock.setblocking(False)
        self.rx_port = int(self._rx_sock.getsockname()[1])

        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._tx_sock.setblocking(False)

        self._last_rx_mono = 0.0
        self._last_seq = -1
        self._nav_active = False
        self._last_cmd = np.zeros(3, dtype=np.float32)

    def poll(self, now_mono: float) -> tuple[bool, bool, np.ndarray, float]:
        """Drain UDP buffer and return (nav_fresh, nav_active, cmd_vel, age_ms)."""
        while True:
            try:
                data, _ = self._rx_sock.recvfrom(2048)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                msg = json.loads(data.decode("utf-8"))
                vx = float(msg.get("vx", 0.0))
                vy = float(msg.get("vy", 0.0))
                wz = float(msg.get("wz", 0.0))
                if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(wz)):
                    continue
                self._last_cmd = np.array([vx, vy, wz], dtype=np.float32)
                self._nav_active = bool(msg.get("nav_active", True))
                self._last_seq = int(msg.get("seq", self._last_seq + 1))
                self._last_rx_mono = float(now_mono)
            except Exception:
                continue

        if self._last_rx_mono <= 0.0:
            return False, False, np.zeros(3, dtype=np.float32), 9999.0
        age_s = max(0.0, float(now_mono) - self._last_rx_mono)
        fresh = age_s <= self.watchdog_s
        return fresh, (fresh and self._nav_active), self._last_cmd.copy(), age_s * 1000.0

    def publish_status(self, payload: dict) -> None:
        try:
            raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._tx_sock.sendto(raw, (self.host, self.tx_port))
        except OSError:
            pass

    def close(self) -> None:
        for sock in (self._rx_sock, self._tx_sock):
            try:
                sock.close()
            except Exception:
                pass


class CommandPriorityMux:
    """Ironclad 4-level safety command multiplexer (Python 3.8 compatible).

    Priority hierarchy during WALK (after L2+B hard E-stop & B smooth lie-down):
      1. Any joystick deflection (> 0.08 deadzone) OR Remote `Y` -> instant MANUAL override.
      2. Remote `A` held >= 0.20 s (10 ticks) with fresh nav heartbeat -> engage AUTO.
      3. In AUTO: apply external nav `(vx, vy, wz)` clipped to active speed limits
         (including automatic PROOF OOD blind speed cap). If nav heartbeat stalls
         (> watchdog_s), output (0, 0, 0) immediately and drop AUTO after 1.0 s.
      4. In MANUAL: apply joystick command clipped to active speed limits.
    """

    def __init__(
        self,
        *,
        max_vx: float = 0.85,
        max_vy: float = 0.35,
        max_wz: float = 0.80,
        ood_max_vx: float = 0.55,
        min_vx: float = -0.40,
        engage_hold_ticks: int = 10,
        stale_drop_s: float = 1.0,
        nav_enabled: bool = False,
    ) -> None:
        self.max_vx = float(max_vx)
        self.max_vy = float(max_vy)
        self.max_wz = float(max_wz)
        self.ood_max_vx = float(ood_max_vx)
        self.min_vx = float(min_vx)
        self.engage_hold_ticks = int(engage_hold_ticks)
        self.stale_drop_s = float(stale_drop_s)
        self.nav_enabled = bool(nav_enabled)

        self.auto_mode = False
        self._a_hold_ticks = 0
        self._stale_s = 0.0

    def reset(self) -> None:
        self.auto_mode = False
        self._a_hold_ticks = 0
        self._stale_s = 0.0

    def step(
        self,
        *,
        rem: RemoteState,
        nav_fresh: bool,
        nav_active: bool,
        nav_cmd: np.ndarray,
        closed_streak_s: float,
        dt: float = 0.02,
    ) -> tuple[np.ndarray, bool, str | None]:
        """Return (cmd_raw[3], auto_mode, transition_event)."""
        event = None
        vx_limit = self.ood_max_vx if closed_streak_s >= 0.5 else self.max_vx
        stick_active = (abs(rem.lx) > 0.0) or (abs(rem.ly) > 0.0) or (abs(rem.rx) > 0.0)

        # Level 2: Instant human takeover on any stick movement or Y button
        if stick_active or rem.btn_y:
            if self.auto_mode:
                self.auto_mode = False
                event = "manual_override"
            self._a_hold_ticks = 0
            self._stale_s = 0.0
        elif self.nav_enabled and (not self.auto_mode):
            if rem.btn_a and (not rem.l2) and (not rem.btn_b) and nav_fresh:
                self._a_hold_ticks += 1
                if self._a_hold_ticks >= self.engage_hold_ticks:
                    self.auto_mode = True
                    self._a_hold_ticks = 0
                    self._stale_s = 0.0
                    event = "auto_engaged"
            else:
                self._a_hold_ticks = 0

        if self.auto_mode:
            if not nav_fresh:
                self._stale_s += float(dt)
                if self._stale_s >= self.stale_drop_s:
                    self.auto_mode = False
                    self._stale_s = 0.0
                    event = "auto_dropped_watchdog"
                return np.zeros(3, dtype=np.float32), self.auto_mode, event
            self._stale_s = 0.0
            if not nav_active:
                return np.zeros(3, dtype=np.float32), self.auto_mode, event
            cmd = np.array(
                [
                    np.clip(float(nav_cmd[0]), self.min_vx, vx_limit),
                    np.clip(float(nav_cmd[1]), -self.max_vy, self.max_vy),
                    np.clip(float(nav_cmd[2]), -self.max_wz, self.max_wz),
                ],
                dtype=np.float32,
            )
            return cmd, self.auto_mode, event

        manual_cmd = np.array(
            [
                np.clip(rem.ly * self.max_vx, self.min_vx, vx_limit),
                np.clip(-rem.lx * self.max_vy, -self.max_vy, self.max_vy),
                np.clip(-rem.rx * self.max_wz, -self.max_wz, self.max_wz),
            ],
            dtype=np.float32,
        )
        return manual_cmd, self.auto_mode, event


class MotorSafetyGuard:
    """Physically faithful motor safety guard for low-gain PD (kp=25, kd=0.5).

    Validated across 70 s of MuJoCo Sim2Sim at the calibrated Go2 EDU D435i
    pose (flat walk, 12-28 cm steps/platforms, hurdles, stairs, OOD blackout)
    with ZERO false E-stops:
      1. Smoothly bounds `q_cmd` using the exact PD torque envelope around (q, dq).
         NEVER clamps virtual `q_target` to URDF kinematic limits!
      2. Engages soft-wall braking ONLY when measured `q_actual` is within
         `soft_margin_rad` (0.02 rad) of a URDF mechanical stop (NEVER E-stops).
      3. E-stops ONLY on real physical faults: measured `q_actual` beyond URDF
         hard stop + 0.30 rad (encoder fault), sustained measured `|tau_est|`
         stall >= 0.60 s, or motor over-temperature >= 78 C.
    """

    def __init__(
        self,
        *,
        kp: float = KP,
        kd: float = KD,
        tau_max_hip: float = 24.0,
        tau_max_thigh: float = 26.0,
        tau_max_calf: float = 35.0,
        tau_est_estop_hip_thigh: float = 23.5,
        tau_est_estop_calf: float = 40.0,
        overload_duration_s: float = 0.60,
        soft_margin_rad: float = 0.02,
        hard_margin_rad: float = 0.30,
        max_temp_c: float = 78.0,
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
        self._overload_s = np.zeros(12, dtype=np.float64)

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

        # 1. Hard E-stop ONLY on extreme encoder / mechanical failure (+0.30 rad past URDF stop)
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

        # 3. Hard E-stop ONLY on sustained measured tau_est stall (>= 0.60 s continuous)
        if tau_est is not None:
            tau_arr = np.abs(np.asarray(tau_est, dtype=np.float32))
            over = tau_arr > self.tau_est_limit
            self._overload_s = np.where(over, self._overload_s + float(dt), 0.0)
            tripped = self._overload_s >= (self.overload_duration_s - 1e-6)
            if np.any(tripped):
                idx = int(np.flatnonzero(tripped)[0])
                return GuardOutcome(
                    q_actual.copy(),
                    np.zeros(12, dtype=bool),
                    np.zeros(12, dtype=bool),
                    f"sustained_tau_est_overload({JOINT_NAMES[idx]}={tau_arr[idx]:.1f} Nm for {self._overload_s[idx]:.2f}s)",
                )

        # 4. Smooth PD torque-envelope saturation (NEVER E-stops):
        #    tau_pd = kp * (q_cmd - q) - kd * dq  in [-tau_max, +tau_max]
        q_env_lo = q_actual + (-self.tau_max + self.kd * dq_actual) / max(self.kp, 1e-6)
        q_env_hi = q_actual + (self.tau_max + self.kd * dq_actual) / max(self.kp, 1e-6)
        q_cmd = np.clip(q_des, q_env_lo, q_env_hi)
        torque_clipped = np.abs(q_cmd - q_des) > 1e-5

        # 5. Real-position soft wall (engages ONLY when measured q_actual is within 0.02 rad of stop)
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


class FlightRecorder:
    """Zero-jitter in-RAM ring buffer (250 frames = 5.0 s @ 50 Hz) + depth tail."""

    def __init__(self, max_frames: int = 250, max_depth_frames: int = 25) -> None:
        self.frames: deque[dict] = deque(maxlen=max_frames)
        self.depth_frames: deque[np.ndarray] = deque(maxlen=max_depth_frames)
        self.depth_ts: deque[float] = deque(maxlen=max_depth_frames)
        self.total_walk_ticks = 0
        self.gate_open_ticks = 0
        self.torque_clip_ticks = 0
        self.soft_wall_ticks = 0
        self.max_tilt_deg = 0.0
        self.max_lowstate_age_ms = 0.0
        self.max_tau_est_nm = 0.0
        self.max_temp_c = 0.0

    def record_depth(self, t_s: float, depth_norm_23x44: np.ndarray) -> None:
        self.depth_frames.append(np.asarray(depth_norm_23x44, dtype=np.float32).copy())
        self.depth_ts.append(float(t_s))

    def record_tick(
        self,
        *,
        t_s: float,
        state: str,
        lowstate_age_ms: float,
        depth_age_ms: float,
        gate_open: bool,
        cmd_vel: np.ndarray,
        tilt_deg: float,
        proj_g: np.ndarray,
        ang_vel: np.ndarray,
        q: np.ndarray,
        dq: np.ndarray,
        q_policy: np.ndarray,
        q_cmd: np.ndarray,
        tau_est: np.ndarray,
        foot_force: np.ndarray,
        max_temp_c: float,
        clip_mask: np.ndarray,
        wall_mask: np.ndarray,
        depth_stats: tuple[float, float, float],
    ) -> None:
        if state in ("WALK", "AUTO_WALK"):
            self.total_walk_ticks += 1
            if gate_open:
                self.gate_open_ticks += 1
            if np.any(clip_mask):
                self.torque_clip_ticks += 1
            if np.any(wall_mask):
                self.soft_wall_ticks += 1
        self.max_tilt_deg = max(self.max_tilt_deg, float(tilt_deg))
        self.max_lowstate_age_ms = max(self.max_lowstate_age_ms, float(lowstate_age_ms))
        self.max_tau_est_nm = max(self.max_tau_est_nm, float(np.max(np.abs(tau_est))))
        self.max_temp_c = max(self.max_temp_c, float(max_temp_c))

        clip_bits = int(sum((1 << i) for i in range(12) if bool(clip_mask[i])))
        wall_bits = int(sum((1 << i) for i in range(12) if bool(wall_mask[i])))
        row = {
            "t_s": round(t_s, 4),
            "state": state,
            "lowstate_age_ms": round(lowstate_age_ms, 1),
            "depth_age_ms": round(depth_age_ms, 1),
            "gate_open": int(gate_open),
            "cmd_vx": round(float(cmd_vel[0]), 4),
            "cmd_vy": round(float(cmd_vel[1]), 4),
            "cmd_wz": round(float(cmd_vel[2]), 4),
            "tilt_deg": round(float(tilt_deg), 2),
            "gx": round(float(proj_g[0]), 4),
            "gy": round(float(proj_g[1]), 4),
            "gz": round(float(proj_g[2]), 4),
            "wx": round(float(ang_vel[0]), 4),
            "wy": round(float(ang_vel[1]), 4),
            "wz": round(float(ang_vel[2]), 4),
            "max_temp_c": round(float(max_temp_c), 1),
            "clip_bits": clip_bits,
            "wall_bits": wall_bits,
            "depth_min_m": round(float(depth_stats[0]), 3),
            "depth_mean_m": round(float(depth_stats[1]), 3),
            "depth_valid_pct": round(float(depth_stats[2]), 1),
        }
        for i in range(4):
            row[f"foot_{i}"] = int(foot_force[i])
        for i in range(12):
            row[f"q_{i}"] = round(float(q[i]), 4)
            row[f"dq_{i}"] = round(float(dq[i]), 3)
            row[f"qp_{i}"] = round(float(q_policy[i]), 4)
            row[f"qc_{i}"] = round(float(q_cmd[i]), 4)
            row[f"tau_{i}"] = round(float(tau_est[i]), 2)
        self.frames.append(row)

    def flush(self, out_dir: pathlib.Path, *, stop_reason: str, meta: dict) -> pathlib.Path:
        out_dir.mkdir(parents=True, exist_ok=True)
        summary = {
            "stop_reason": stop_reason,
            "walk_elapsed_s": round(self.total_walk_ticks * 0.02, 3),
            "gate_open_pct": round(100.0 * self.gate_open_ticks / max(self.total_walk_ticks, 1), 1),
            "torque_clip_ticks": self.torque_clip_ticks,
            "soft_wall_ticks": self.soft_wall_ticks,
            "max_tilt_deg": round(self.max_tilt_deg, 2),
            "max_lowstate_age_ms": round(self.max_lowstate_age_ms, 1),
            "max_tau_est_nm": round(self.max_tau_est_nm, 2),
            "max_temp_c": round(self.max_temp_c, 1),
            "calibrated_mount": CALIBRATED_MOUNT_PROFILE,
            **meta,
        }
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

        if self.frames:
            fieldnames = list(self.frames[0].keys())
            with (out_dir / "telemetry.csv").open("w", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=fieldnames)
                writer.writeheader()
                writer.writerows(self.frames)

        if self.depth_frames:
            np.savez_compressed(
                out_dir / "depth_tail.npz",
                depth_norm=np.stack(list(self.depth_frames), axis=0),
                t_s=np.array(list(self.depth_ts), dtype=np.float32),
            )
        return out_dir


def _sha256_file(path: pathlib.Path) -> str:
    if not path.exists():
        return "missing"
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def run_self_test() -> None:
    """Offline unit tests verifying 10/10 real-robot safety, remote, and logging checks."""
    guard = MotorSafetyGuard(kp=25.0, kd=0.5)
    dq0 = np.zeros(12, dtype=np.float32)

    # 1. Stance calf push-off (real trace 00:15: q=-1.39, q_des=-0.57 -> 20.5 Nm, unclipped!)
    q = DEFAULT_JOINT_POS.copy(); q[2] = -1.39
    qd = DEFAULT_JOINT_POS.copy(); qd[2] = -0.57
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and np.isclose(out.q_cmd[2], -0.57) and not out.torque_clipped_mask[2]

    # 2. Step landing impact (real trace 22:48: FL_calf q=-1.31, q_des=-0.375 -> 23.4 Nm, unclipped!)
    q = DEFAULT_JOINT_POS.copy(); q[5] = -1.31
    qd = DEFAULT_JOINT_POS.copy(); qd[5] = -0.375
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and np.isclose(out.q_cmd[5], -0.375) and not out.torque_clipped_mask[5]

    # 3. Swing calf high flexion (real trace 00:01: RR_calf q=-2.00, q_des=-2.77 -> -19.25 Nm, unclipped!)
    q = DEFAULT_JOINT_POS.copy(); q[8] = -2.00
    qd = DEFAULT_JOINT_POS.copy(); qd[8] = -2.77
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and np.isclose(out.q_cmd[8], -2.77) and not out.torque_clipped_mask[8]

    # 4. Single-tick large thigh request (real trace 00:13 -> smoothly clipped to 26 Nm, NO E-stop!)
    q = DEFAULT_JOINT_POS.copy(); q[4] = 0.80
    qd = DEFAULT_JOINT_POS.copy(); qd[4] = 2.20
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and out.torque_clipped_mask[4]
    assert np.isclose(25.0 * (out.q_cmd[4] - q[4]), 26.0, atol=1e-3)

    # 5. Dynamic climbing flex (+0.084 rad past nominal URDF calf stop, seen in MuJoCo stairs/gaps -> NO E-stop, soft wall brakes!)
    q = DEFAULT_JOINT_POS.copy(); q[2] = -0.83776 + 0.084
    qd = DEFAULT_JOINT_POS.copy(); qd[2] = -0.50
    out = guard.apply(qd, q, dq0)
    assert out.estop_reason is None and out.soft_wall_mask[2] and np.isclose(out.q_cmd[2], -0.83776 - 0.02)

    # 6. Broken encoder (> +0.30 rad past URDF stop) -> hard E-stop!
    q = DEFAULT_JOINT_POS.copy(); q[2] = -0.83776 + 0.35
    out = guard.apply(DEFAULT_JOINT_POS, q, dq0)
    assert out.estop_reason is not None and "actual_q_hard_limit" in out.estop_reason

    # 7. Sustained real tau_est stall (0.10 s ok, 0.60 s E-stops!)
    guard.reset()
    tau = np.zeros(12, dtype=np.float32); tau[2] = 42.0
    for step in range(30):
        out = guard.apply(DEFAULT_JOINT_POS, DEFAULT_JOINT_POS, dq0, dt=0.02, tau_est=tau)
        if step < 29:
            assert out.estop_reason is None
        else:
            assert out.estop_reason is not None and "sustained_tau_est_overload" in out.estop_reason

    # 8. Motor over-temperature >= 78 C -> E-stop!
    guard.reset()
    temps = np.full(12, 45.0, dtype=np.float32); temps[1] = 79.0
    out = guard.apply(DEFAULT_JOINT_POS, DEFAULT_JOINT_POS, dq0, motor_temps=temps)
    assert out.estop_reason is not None and "motor_over_temp" in out.estop_reason

    # 9. Wireless remote parser (Start, B, L2+B, deadzone)
    raw_start = struct.pack("<2sH5f16s", b"\x00\x00", (1 << 2), 0.02, -0.5, 0.0, 0.0, 0.8, b"\x00" * 16)
    rs = parse_wireless_remote(raw_start)
    assert rs.start and not rs.btn_b and not rs.estop and rs.lx == 0.0 and np.isclose(rs.ly, 0.8)
    raw_estop = struct.pack("<2sH5f16s", b"\x00\x00", (1 << 9), 0.0, 0.0, 0.0, 0.9, 0.0, b"\x00" * 16)
    re_ = parse_wireless_remote(raw_estop)
    assert re_.btn_b and re_.l2 and re_.estop

    # 10. Cosine ease & FlightRecorder sanity
    assert np.isclose(cosine_alpha(0.0), 0.0) and np.isclose(cosine_alpha(0.5), 0.5) and np.isclose(cosine_alpha(1.0), 1.0)
    rec = FlightRecorder(max_frames=10, max_depth_frames=5)
    rec.record_depth(0.0, np.zeros((23, 44), dtype=np.float32))
    rec.record_tick(
        t_s=0.02, state="WALK", lowstate_age_ms=4.0, depth_age_ms=20.0, gate_open=True,
        cmd_vel=np.array([0.7, 0.0, 0.0]), tilt_deg=5.0, proj_g=np.array([0.0, 0.0, -1.0]),
        ang_vel=np.zeros(3), q=DEFAULT_JOINT_POS, dq=dq0, q_policy=DEFAULT_JOINT_POS,
        q_cmd=DEFAULT_JOINT_POS, tau_est=np.zeros(12), foot_force=np.array([40, 40, 40, 40]),
        max_temp_c=42.0, clip_mask=np.zeros(12, dtype=bool), wall_mask=np.zeros(12, dtype=bool),
        depth_stats=(0.45, 0.95, 98.0),
    )
    assert len(rec.frames) == 1 and len(rec.depth_frames) == 1

    # 11. CommandPriorityMux: require 10-tick A hold + fresh nav to engage AUTO
    mux = CommandPriorityMux(max_vx=0.90, ood_max_vx=0.55, nav_enabled=True)
    rem_a = RemoteState(btn_a=True)
    nav_v = np.array([0.75, 0.10, -0.20], dtype=np.float32)
    for _ in range(12):
        cmd, auto, _ = mux.step(rem=rem_a, nav_fresh=False, nav_active=True, nav_cmd=nav_v, closed_streak_s=0.0)
        assert not auto and np.allclose(cmd, 0.0)
    for step in range(10):
        cmd, auto, ev = mux.step(rem=rem_a, nav_fresh=True, nav_active=True, nav_cmd=nav_v, closed_streak_s=0.0)
        if step < 9:
            assert not auto
        else:
            assert auto and ev == "auto_engaged" and np.allclose(cmd, nav_v)

    # 12. CommandPriorityMux: instant human takeover on stick movement or Y button
    cmd, auto, ev = mux.step(
        rem=RemoteState(ly=0.5), nav_fresh=True, nav_active=True, nav_cmd=nav_v, closed_streak_s=0.0
    )
    assert (not auto) and ev == "manual_override" and np.isclose(cmd[0], 0.45)
    for _ in range(10):
        mux.step(rem=rem_a, nav_fresh=True, nav_active=True, nav_cmd=nav_v, closed_streak_s=0.0)
    assert mux.auto_mode
    cmd, auto, ev = mux.step(
        rem=RemoteState(btn_y=True), nav_fresh=True, nav_active=True, nav_cmd=nav_v, closed_streak_s=0.0
    )
    assert (not auto) and ev == "manual_override" and np.allclose(cmd, 0.0)

    # 13. CommandPriorityMux: watchdog stale -> immediate 0 cmd, drops AUTO after 1.0 s
    for _ in range(10):
        mux.step(rem=rem_a, nav_fresh=True, nav_active=True, nav_cmd=nav_v, closed_streak_s=0.0)
    assert mux.auto_mode
    for step in range(50):
        cmd, auto, ev = mux.step(
            rem=RemoteState(), nav_fresh=False, nav_active=False, nav_cmd=nav_v, closed_streak_s=0.0, dt=0.02
        )
        assert np.allclose(cmd, 0.0)
        if step == 49:
            assert (not auto) and ev == "auto_dropped_watchdog"

    # 14. CommandPriorityMux: OOD blind speed cap still applies in AUTO mode!
    for _ in range(10):
        mux.step(rem=rem_a, nav_fresh=True, nav_active=True, nav_cmd=nav_v, closed_streak_s=0.0)
    cmd, auto, _ = mux.step(
        rem=RemoteState(), nav_fresh=True, nav_active=True, nav_cmd=np.array([0.90, 0.0, 0.0], np.float32),
        closed_streak_s=0.80,
    )
    assert auto and np.isclose(cmd[0], 0.55)

    # 15. Live loopback NavUdpBridge round-trip (cmd RX + status TX + watchdog)
    rx_status = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx_status.bind(("127.0.0.1", 0))
    rx_status.settimeout(0.5)
    tx_port = int(rx_status.getsockname()[1])
    bridge = NavUdpBridge(host="127.0.0.1", rx_port=0, tx_port=tx_port, watchdog_s=0.30)
    sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        t0 = time.monotonic()
        sender.sendto(json.dumps({"seq": 1, "ts": t0, "nav_active": True, "vx": 0.72, "vy": -0.05, "wz": 0.15}).encode(), ("127.0.0.1", bridge.rx_port))
        time.sleep(0.01)
        fresh, active, ncmd, age_ms = bridge.poll(t0 + 0.02)
        assert fresh and active and np.allclose(ncmd, [0.72, -0.05, 0.15]) and age_ms < 50.0
        fresh2, active2, _, _ = bridge.poll(t0 + 0.50)
        assert (not fresh2) and (not active2)
        bridge.publish_status({"state": "WALK", "gate_open": True, "auto_mode": True})
        st_raw, _ = rx_status.recvfrom(1024)
        st = json.loads(st_raw.decode("utf-8"))
        assert st["state"] == "WALK" and st["gate_open"] is True and st["auto_mode"] is True
    finally:
        bridge.close()
        sender.close()
        rx_status.close()

    print("GO2 PROOF DEPLOY SELF-TEST (15/15 SCENARIOS): PASS")


def parse_args():
    p = argparse.ArgumentParser(description="Turn-key Unitree Go2 EDU Sim2Real runner for PROOF RSSM ONNX policy.")
    p.add_argument("--iface", type=str, default=None, help="Ethernet NIC connected to Go2 (e.g. eth0 / enp3s0).")
    p.add_argument("--self_test", action="store_true", help="Run 10 offline unit tests and exit.")
    p.add_argument("--release_sport", action="store_true", help="Call MotionSwitcherClient.ReleaseMode() before low-level control.")
    p.add_argument("--restore_sport", action="store_true", help="Restore factory Go2 Sport/MCF mode (robot must be lying down!) and exit.")
    p.add_argument("--auto_start", action="store_true", help="Skip WAIT_START prompt and immediately stand up (only when hoisted!).")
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
    p.add_argument("--ood_max_vx", type=float, default=0.55, help="Auto speed cap (m/s) when PROOF gate is closed.")
    p.add_argument("--kp", type=float, default=KP, help="Joint PD stiffness (training default: 25.0).")
    p.add_argument("--kd", type=float, default=KD, help="Joint PD damping (training default: 0.5).")
    p.add_argument("--tau_max_hip", type=float, default=24.0, help="Smooth PD torque-envelope cap for hip joints (Nm).")
    p.add_argument("--tau_max_thigh", type=float, default=26.0, help="Smooth PD torque-envelope cap for thigh joints (Nm).")
    p.add_argument("--tau_max_calf", type=float, default=35.0, help="Smooth PD torque-envelope cap for calf joints (Nm).")
    p.add_argument("--max_tilt_deg", type=float, default=65.0, help="Hard body-tilt E-stop angle (deg; default 65).")
    p.add_argument("--lowstate_timeout", type=float, default=0.30, help="rt/lowstate timeout before damping E-stop (s; default 0.30 for WSL2).")
    p.add_argument("--stand_time", type=float, default=3.0, help="Cosine stand-up duration (s).")
    p.add_argument("--nav_udp", action="store_true", help="Enable loopback UDP bridge for high-level autonomous navigation.")
    p.add_argument("--nav_rx_port", type=int, default=15001, help="Loopback UDP port receiving high-level cmd_vel JSON.")
    p.add_argument("--nav_tx_port", type=int, default=15002, help="Loopback UDP port publishing low-level status JSON.")
    p.add_argument("--nav_watchdog", type=float, default=0.30, help="External nav command watchdog timeout (s).")
    p.add_argument("--log_dir", type=str, default=str(_REPO_ROOT / "logs/go2_runs"), help="Directory to write black-box flight recorder logs.")
    p.add_argument("--dry_run", action="store_true", help="Compute actions without publishing rt/lowcmd (zero motor commands).")
    args = p.parse_args()
    if not args.self_test and not args.iface:
        p.error("--iface is required unless --self_test is set.")
    return args


def _handle_motion_switcher(action: str) -> None:
    """Safely release or restore Unitree Go2 high-level Sport/MCF mode."""
    from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient

    msc = MotionSwitcherClient()
    msc.SetTimeout(5.0)
    msc.Init()
    code, current = msc.CheckMode()
    print(f"[MSC] Current mode: code={code}, result={current}")
    if action == "release":
        if isinstance(current, dict) and current.get("name", "") == "":
            print("[MSC] High-level mode is already released.")
            return
        res = msc.ReleaseMode()
        rc = res[0] if isinstance(res, tuple) else res
        print(f"[MSC] ReleaseMode() -> code={rc}")
        time.sleep(0.5)
    elif action == "restore":
        for mode_name in ("mcf", "normal"):
            res = msc.SelectMode(mode_name)
            rc = res[0] if isinstance(res, tuple) else res
            print(f"[MSC] SelectMode('{mode_name}') -> code={rc}")
            if rc == 0:
                time.sleep(0.5)
                print(f"[MSC] Verified mode: {msc.CheckMode()}")
                return
            time.sleep(1.2)


class D435iDepthThread:
    """Resilient 30 fps RealSense D435i capture thread (auto-recovers on transient timeout)."""

    def __init__(self, width: int, height: int, fps: int) -> None:
        self.width = width
        self.height = height
        self.fps = fps
        self._lock = threading.Lock()
        self._latest_norm = np.zeros((23, 44), dtype=np.float32)
        self._latest_stats = (0.0, 0.0, 0.0)  # min_m, mean_m, valid_pct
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

    def get_latest(self) -> tuple[np.ndarray, float, tuple[float, float, float]]:
        with self._lock:
            return self._latest_norm.copy(), self._latest_ts, self._latest_stats

    def _run(self) -> None:
        import pyrealsense2 as rs

        pipe = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)
        try:
            profile = pipe.start(cfg)
            depth_scale = float(profile.get_device().first_depth_sensor().get_depth_scale())
        except Exception as exc:
            print(f"\n[D435i] Failed to start stream ({exc}); controller will run in OOD blind fallback.", file=sys.stderr)
            return

        try:
            while not self._stop_evt.is_set():
                try:
                    frames = pipe.wait_for_frames(timeout_ms=500)
                except RuntimeError:
                    # Transient USB hiccup: keep retrying while 50 Hz loop cleanly falls back to blind mode
                    continue
                df = frames.get_depth_frame()
                if not df:
                    continue
                raw_m = np.asanyarray(df.get_data(), dtype=np.float32) * depth_scale
                valid = np.isfinite(raw_m) & (raw_m > 0.05) & (raw_m < 4.0)
                valid_pct = float(100.0 * np.mean(valid))
                if np.any(valid):
                    v = raw_m[valid]
                    stats = (float(np.percentile(v, 5)), float(np.mean(v)), valid_pct)
                else:
                    stats = (0.0, 0.0, 0.0)
                norm = preprocess_depth_frame(raw_m)
                with self._lock:
                    self._latest_norm = norm
                    self._latest_stats = stats
                    self._latest_ts = time.monotonic()
        except Exception as exc:
            print(f"\n[D435i] Stream error ({exc}); policy safely falling back to blind mode.", file=sys.stderr)
        finally:
            try:
                pipe.stop()
            except Exception:
                pass


def _stdin_enter_pressed() -> bool:
    """Non-blocking check for Enter key on POSIX/WSL terminals."""
    try:
        if sys.stdin and sys.stdin.isatty():
            r, _, _ = select.select([sys.stdin], [], [], 0.0)
            if r:
                sys.stdin.readline()
                return True
    except Exception:
        pass
    return False


def main():
    args = parse_args()
    if args.self_test:
        run_self_test()
        return

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.default import unitree_go_msg_dds__LowCmd_
    from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowCmd_, LowState_
    from unitree_sdk2py.utils.crc import CRC

    ChannelFactoryInitialize(0, args.iface)

    if args.restore_sport:
        _handle_motion_switcher("restore")
        return
    if args.release_sport and not args.dry_run:
        _handle_motion_switcher("release")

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
            cmd.motor_cmd[i].mode = 0x01
            cmd.motor_cmd[i].q = 2.146e9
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

    stop_flag = {"stop": False, "reason": "sigint"}

    def _sig_handler(_signum, _frame):
        stop_flag["stop"] = True
        stop_flag["reason"] = "keyboard_sigint"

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

    onnx_dir = pathlib.Path(args.onnx_dir)
    print(f"[INIT] rt/lowstate connected! Loading PROOF ONNX controller from {onnx_dir.name}...")
    ctrl = ProofOnnxController(onnx_dir, num_threads=1)
    guard = MotorSafetyGuard(
        kp=args.kp,
        kd=args.kd,
        tau_max_hip=args.tau_max_hip,
        tau_max_thigh=args.tau_max_thigh,
        tau_max_calf=args.tau_max_calf,
    )
    recorder = FlightRecorder(max_frames=250, max_depth_frames=25)
    nav_bridge = None
    if args.nav_udp:
        nav_bridge = NavUdpBridge(
            rx_port=args.nav_rx_port,
            tx_port=args.nav_tx_port,
            watchdog_s=args.nav_watchdog,
        )
        print(
            f"[INIT] Nav UDP bridge active: RX=127.0.0.1:{nav_bridge.rx_port}, "
            f"TX=127.0.0.1:{nav_bridge.tx_port}, watchdog={args.nav_watchdog:.2f}s"
        )
    mux = CommandPriorityMux(
        max_vx=args.max_vx,
        max_vy=args.max_vy,
        max_wz=args.max_wz,
        ood_max_vx=args.ood_max_vx,
        nav_enabled=bool(args.nav_udp),
    )

    cam_thread = None
    if not args.blind_only:
        cam_thread = D435iDepthThread(args.d435_width, args.d435_height, args.d435_fps)
        cam_thread.start()
        print("[INIT] Waiting up to 3.0 s for first D435i depth frame...")
        t0 = time.monotonic()
        while (time.monotonic() - t0) < 3.0:
            _, ts, st = cam_thread.get_latest()
            if ts > 0.0:
                print(f"[INIT] D435i stream active (valid={st[2]:.1f}%, mean={st[1]:.2f} m).")
                break
            time.sleep(0.05)

    def read_robot_state():
        with state_lock:
            msg = state_buf["msg"]
            ts = state_buf["ts"]
        q = np.array([float(msg.motor_state[i].q) for i in range(12)], dtype=np.float32)
        dq = np.array([float(msg.motor_state[i].dq) for i in range(12)], dtype=np.float32)
        tau_est = np.array([float(getattr(msg.motor_state[i], "tau_est", 0.0)) for i in range(12)], dtype=np.float32)
        temps = np.array([float(getattr(msg.motor_state[i], "temperature", 0.0)) for i in range(12)], dtype=np.float32)
        ff_raw = getattr(msg, "foot_force", [0, 0, 0, 0])
        foot_force = np.array([int(ff_raw[i]) for i in range(4)], dtype=np.int32)
        ang_vel = np.array([float(v) for v in msg.imu_state.gyroscope], dtype=np.float32)
        w, x, y, z = [float(v) for v in msg.imu_state.quaternion]
        r20 = 2.0 * (x * z - w * y)
        r21 = 2.0 * (y * z + w * x)
        r22 = 1.0 - 2.0 * (x * x + y * y)
        proj_g = np.array([-r20, -r21, -r22], dtype=np.float32)
        tilt_deg = math.degrees(math.acos(float(np.clip(-proj_g[2], -1.0, 1.0))))
        remote = parse_wireless_remote(bytes(msg.wireless_remote))
        return q, dq, tau_est, temps, foot_force, ang_vel, proj_g, tilt_deg, remote, ts

    t_run0 = time.monotonic()
    stop_reason = "unknown"
    dt = 0.02

    try:
        # ---- STATE 1: WAIT_START (Passive Damping) ----
        if not args.auto_start:
            print("[WAIT_START] Robot in passive damping (kp=0, kd=3.0). Press Remote [Start] or terminal [Enter] to stand up (L2+B or Ctrl+C to abort)...")
            while not stop_flag["stop"]:
                send_damping()
                _, _, _, _, _, _, _, _, rem, _ = read_robot_state()
                if rem.estop:
                    stop_reason = "remote_l2_b_before_start"
                    print("\n[ESTOP] L2+B pressed before start.")
                    return
                if rem.start or _stdin_enter_pressed():
                    break
                time.sleep(dt)
            if stop_flag["stop"]:
                stop_reason = stop_flag["reason"]
                return

        # ---- STATE 2: STAND_UP (Cosine 3.0 s -> 0.4 s settle -> 0.4 s gain ramp) ----
        q_init, _, _, _, _, _, _, _, _, _ = read_robot_state()
        print(f"[STAND_UP] Smoothly standing up over {args.stand_time:.1f} s to DEFAULT_JOINT_POS (dry_run={args.dry_run})...")
        t_st0 = time.monotonic()
        settle_s = 0.40
        ramp_s = 0.40
        total_stand_s = max(args.stand_time, 1.0) + settle_s + ramp_s
        next_tick = time.monotonic()

        while not stop_flag["stop"]:
            now = time.monotonic()
            elapsed = now - t_st0
            q, dq, tau_est, temps, foot_force, ang_vel, proj_g, tilt_deg, rem, state_ts = read_robot_state()

            if rem.estop:
                stop_reason = "remote_l2_b_during_stand"
                print("\n[ESTOP] L2+B pressed during stand-up!")
                return
            if (now - state_ts) > args.lowstate_timeout:
                stop_reason = f"stale_lowstate_stand({(now - state_ts)*1000:.0f}ms)"
                print(f"\n[ESTOP] {stop_reason}")
                return
            if tilt_deg > args.max_tilt_deg:
                stop_reason = f"body_tilt_stand({tilt_deg:.1f}deg)"
                print(f"\n[ESTOP] {stop_reason}")
                return

            if elapsed <= args.stand_time:
                a = cosine_alpha(elapsed / max(args.stand_time, 0.5))
                q_des = (1.0 - a) * q_init + a * DEFAULT_JOINT_POS
                kp_cur, kd_cur = max(args.kp, 40.0), 1.5
            elif elapsed <= args.stand_time + settle_s:
                q_des = DEFAULT_JOINT_POS
                kp_cur, kd_cur = max(args.kp, 40.0), 1.5
            else:
                g = cosine_alpha((elapsed - args.stand_time - settle_s) / ramp_s)
                q_des = DEFAULT_JOINT_POS
                kp_cur = (1.0 - g) * max(args.kp, 40.0) + g * args.kp
                kd_cur = (1.0 - g) * 1.5 + g * args.kd

            if pub is not None:
                pub.Write(build_lowcmd(q_des, kp=kp_cur, kd=kd_cur))

            if elapsed >= total_stand_s:
                break

            next_tick += dt
            if next_tick < now - 0.1:
                next_tick = now
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        if stop_flag["stop"]:
            stop_reason = stop_flag["reason"]
            return

        # ---- STATE 3: WALK (50 Hz PROOF ONNX + 20 Hz D435i) ----
        q0, dq0, _, _, _, ang0, grav0, _, _, _ = read_robot_state()
        if args.blind_only or cam_thread is None:
            init_depth = np.zeros((23, 44), dtype=np.float32)
        else:
            init_depth, d_ts0, _ = cam_thread.get_latest()
            if d_ts0 == 0.0:
                init_depth = np.zeros((23, 44), dtype=np.float32)
        ctrl.reset(
            ang_vel_b=ang0,
            proj_gravity_b=grav0,
            cmd_vel=np.zeros(3, dtype=np.float32),
            q=q0,
            dq=dq0,
            init_depth_norm=init_depth,
        )
        guard.reset()
        mux.reset()

        nav_hint = " Hold [A] 0.2s for AUTO nav, move stick or [Y] for instant MANUAL override." if args.nav_udp else ""
        print(
            f"[WALK] 50 Hz PROOF active (blind={args.blind_only}, kp={args.kp}, kd={args.kd}, "
            f"tau_env=({args.tau_max_hip:.0f},{args.tau_max_thigh:.0f},{args.tau_max_calf:.0f})Nm, "
            f"tilt<{args.max_tilt_deg:.0f}deg, lowstate<{args.lowstate_timeout:.2f}s). "
            f"Press [B] for smooth lie-down, [L2+B] or Ctrl+C for instant E-stop.{nav_hint}"
        )

        next_tick = time.monotonic()
        next_depth_tick = next_tick
        closed_streak_s = 0.0
        b_hold_ticks = 0
        cmd_vel = np.zeros(3, dtype=np.float32)
        max_step_cmd = np.array([1.6 * dt, 1.0 * dt, 2.0 * dt], dtype=np.float32)
        step_cnt = 0
        want_lie_down = False
        last_depth_stats = (0.0, 0.0, 0.0)
        last_depth_age_ms = 0.0

        while not stop_flag["stop"]:
            now = time.monotonic()
            q, dq, tau_est, temps, foot_force, ang_vel, proj_g, tilt_deg, rem, state_ts = read_robot_state()
            lowstate_age_ms = (now - state_ts) * 1000.0

            # Hard safety checks (ONLY real physical faults!)
            if rem.estop:
                stop_reason = "remote_l2_b_estop"
                print("\n[ESTOP] Joystick L2+B pressed! Switching to damping.")
                break
            if (now - state_ts) > args.lowstate_timeout:
                stop_reason = f"stale_lowstate({lowstate_age_ms:.0f}ms)"
                print(f"\n[ESTOP] rt/lowstate timeout ({lowstate_age_ms:.0f} ms > {args.lowstate_timeout*1000:.0f} ms)! Switching to damping.")
                break
            if tilt_deg > args.max_tilt_deg:
                stop_reason = f"body_tilt({tilt_deg:.1f}deg)"
                print(f"\n[ESTOP] Body tilt {tilt_deg:.1f} deg > {args.max_tilt_deg:.0f} deg! Switching to damping.")
                break

            # Smooth lie-down request (Remote B held >= 0.10 s without L2)
            if rem.btn_b and not rem.l2:
                b_hold_ticks += 1
                if b_hold_ticks >= 5:
                    want_lie_down = True
                    stop_reason = "controlled_lie_down"
                    print("\n[LIE_DOWN] Remote B pressed -> smoothly crouching to rest...")
                    break
            else:
                b_hold_ticks = 0

            # 20 Hz depth encoder update (stale > 0.25 s -> clean PROOF OOD blind fallback, NEVER E-stops)
            if now >= next_depth_tick:
                if args.blind_only or cam_thread is None:
                    ctrl.force_depth_override(0.0)
                    last_depth_age_ms = -1.0
                    last_depth_stats = (0.0, 0.0, 0.0)
                else:
                    d_norm, d_ts, d_stats = cam_thread.get_latest()
                    last_depth_age_ms = (now - d_ts) * 1000.0 if d_ts > 0.0 else 9999.0
                    last_depth_stats = d_stats
                    if d_ts == 0.0 or (now - d_ts) > 0.25:
                        ctrl.force_depth_override(0.0)
                        recorder.record_depth(now - t_run0, np.zeros((23, 44), dtype=np.float32))
                    else:
                        ctrl.update_depth_norm(d_norm)
                        recorder.record_depth(now - t_run0, d_norm)
                next_depth_tick += 0.05
                if next_depth_tick < now - 0.15:
                    next_depth_tick = now + 0.05

            # Priority MUX (L2+B > B > stick/Y manual override > Remote A AUTO nav)
            if nav_bridge is not None:
                nav_fresh, nav_active, nav_cmd, nav_age_ms = nav_bridge.poll(now)
            else:
                nav_fresh, nav_active, nav_cmd, nav_age_ms = False, False, np.zeros(3, dtype=np.float32), 9999.0

            cmd_raw, auto_mode, mux_event = mux.step(
                rem=rem,
                nav_fresh=nav_fresh,
                nav_active=nav_active,
                nav_cmd=nav_cmd,
                closed_streak_s=closed_streak_s,
                dt=dt,
            )
            if mux_event is not None:
                print(f"\n[MUX] {mux_event} (auto_mode={auto_mode}, nav_age={nav_age_ms:.0f}ms)")
            cmd_vel = cmd_vel + np.clip(cmd_raw - cmd_vel, -max_step_cmd, max_step_cmd)

            res = ctrl.step(ang_vel, proj_g, cmd_vel, q, dq)
            out = guard.apply(res.q_target, q, dq, dt=dt, tau_est=tau_est, motor_temps=temps)

            recorder.record_tick(
                t_s=now - t_run0,
                state="AUTO_WALK" if auto_mode else "WALK",
                lowstate_age_ms=lowstate_age_ms,
                depth_age_ms=last_depth_age_ms,
                gate_open=res.gate_open,
                cmd_vel=cmd_vel,
                tilt_deg=tilt_deg,
                proj_g=proj_g,
                ang_vel=ang_vel,
                q=q,
                dq=dq,
                q_policy=res.q_target,
                q_cmd=out.q_cmd,
                tau_est=tau_est,
                foot_force=foot_force,
                max_temp_c=float(np.max(temps)),
                clip_mask=out.torque_clipped_mask,
                wall_mask=out.soft_wall_mask,
                depth_stats=last_depth_stats,
            )

            if out.estop_reason is not None:
                stop_reason = f"guard:{out.estop_reason}"
                print(f"\n[ESTOP] MotorSafetyGuard: {out.estop_reason}! Switching to damping.")
                break

            closed_streak_s = 0.0 if res.gate_open else (closed_streak_s + dt)
            if pub is not None:
                pub.Write(build_lowcmd(out.q_cmd, kp=args.kp, kd=args.kd))

            # Publish 25 Hz low-level status (incl. PROOF gate_open!) to high-level nav stack
            if nav_bridge is not None and (step_cnt % 2 == 0):
                nav_bridge.publish_status(
                    {
                        "t_s": round(now - t_run0, 4),
                        "state": "WALK",
                        "auto_mode": bool(auto_mode),
                        "gate_open": bool(res.gate_open),
                        "gate_closed_s": round(closed_streak_s, 3),
                        "tilt_deg": round(tilt_deg, 2),
                        "cmd_vel": [round(float(cmd_vel[0]), 4), round(float(cmd_vel[1]), 4), round(float(cmd_vel[2]), 4)],
                        "max_tau_est": round(float(np.max(np.abs(tau_est))), 2),
                        "nav_age_ms": round(float(nav_age_ms), 1),
                    }
                )

            step_cnt += 1
            if step_cnt % 10 == 0:
                mode = "VISION" if res.gate_open else "BLIND_FALLBACK"
                src = "AUTO" if auto_mode else "MAN "
                print(
                    f"\r[50Hz] {src} {mode:14s} | cmd=({cmd_vel[0]:+.2f},{cmd_vel[1]:+.2f},{cmd_vel[2]:+.2f}) | "
                    f"tilt={tilt_deg:4.1f}deg | tau_pk={float(np.max(np.abs(tau_est))):4.1f}Nm | "
                    f"ls={lowstate_age_ms:4.0f}ms | clip={recorder.torque_clip_ticks} wall={recorder.soft_wall_ticks}   ",
                    end="",
                    flush=True,
                )

            next_tick += dt
            if next_tick < now - 0.1:
                next_tick = now
            sleep_s = next_tick - time.monotonic()
            if sleep_s > 0.0:
                time.sleep(sleep_s)

        if stop_flag["stop"] and stop_reason == "unknown":
            stop_reason = stop_flag["reason"]

        # ---- STATE 4: LIE_DOWN (Smooth 2.0 s nose-up crouch + 0.4 s soft kp release on Remote B) ----
        if want_lie_down and not stop_flag["stop"]:
            q_start, _, _, _, _, _, _, _, _, _ = read_robot_state()
            t_ld0 = time.monotonic()
            lie_s = 2.0
            relax_s = 0.4
            while not stop_flag["stop"]:
                elapsed = time.monotonic() - t_ld0
                _, _, _, _, _, _, _, _, rem, _ = read_robot_state()
                if rem.estop:
                    stop_reason = "remote_l2_b_during_lie_down"
                    break
                if elapsed <= lie_s:
                    a = cosine_alpha(elapsed / lie_s)
                    q_des = (1.0 - a) * q_start + a * LIE_DOWN_JOINT_POS
                    kp_ld, kd_ld = 35.0, 1.5
                else:
                    r = min(1.0, (elapsed - lie_s) / relax_s)
                    q_des = LIE_DOWN_JOINT_POS
                    kp_ld = 35.0 * (1.0 - r)
                    kd_ld = 1.5 + 1.5 * r
                if pub is not None:
                    pub.Write(build_lowcmd(q_des, kp=kp_ld, kd=kd_ld))
                if elapsed >= (lie_s + relax_s):
                    break
                time.sleep(dt)
    finally:
        print("\n[EXIT] Sending passive damping (kp=0, kd=3.0)...")
        for _ in range(15):
            send_damping()
            time.sleep(0.01)
        if cam_thread is not None:
            cam_thread.stop()
        if nav_bridge is not None:
            nav_bridge.publish_status({"state": "EXIT", "auto_mode": False, "gate_open": False, "stop_reason": stop_reason})
            nav_bridge.close()

        run_tag = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_dir = pathlib.Path(args.log_dir) / run_tag
        saved = recorder.flush(
            out_dir,
            stop_reason=stop_reason,
            meta={
                "model_name": onnx_dir.name,
                "actor_sha256": _sha256_file(onnx_dir / "actor.onnx"),
                "depth_encoder_sha256": _sha256_file(onnx_dir / "depth_encoder.onnx"),
                "blind_only": bool(args.blind_only),
                "dry_run": bool(args.dry_run),
                "kp": float(args.kp),
                "kd": float(args.kd),
                "tau_env_nm": [float(args.tau_max_hip), float(args.tau_max_thigh), float(args.tau_max_calf)],
                "max_tilt_limit_deg": float(args.max_tilt_deg),
                "lowstate_timeout_s": float(args.lowstate_timeout),
            },
        )
        print(
            f"[LOG] Saved flight recorder ({len(recorder.frames)} frames, {len(recorder.depth_frames)} depth frames) "
            f"-> {saved} (stop_reason={stop_reason})"
        )


if __name__ == "__main__":
    main()
