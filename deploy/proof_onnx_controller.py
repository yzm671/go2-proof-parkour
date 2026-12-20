#!/usr/bin/env python3
"""Standalone pure NumPy + ONNX Runtime controller for PROOF RSSM/GRU Vision Student.

Zero PyTorch / IsaacLab / MuJoCo dependencies — designed to be shared identically
between MuJoCo Sim2Sim verification and real Unitree Go2 EDU + RealSense D435i
Sim2Real deployment (50 Hz actor + 20 Hz depth encoder).

Exact observation & action contract (verified against actor.onnx & training env):
  - Joint order (Unitree SDK2 order, 12 DoF):
      [FR_hip, FR_thigh, FR_calf,
       FL_hip, FL_thigh, FL_calf,
       RR_hip, RR_thigh, RR_calf,
       RL_hip, RL_thigh, RL_calf]
  - Default joint positions (rad):
      [-0.1, 0.8, -1.5,   0.1, 0.8, -1.5,   -0.1, 1.0, -1.5,   0.1, 1.0, -1.5]
  - Action scales: hip=0.125, thigh=0.25, calf=0.25; clipped to [-10.0, 10.0]
  - PD control: kp=25.0, kd=0.5, torque_limit=30.0 Nm (at 200+ Hz low-level loop)
  - Proprioception `prop` (450 dims, term-major, 10 frames oldest -> newest):
      [0:30]    base_ang_vel (10x3, body frame, rad/s)
      [30:60]   projected_gravity (10x3, body frame, unit vector)
      [60:90]   velocity_commands (10x3, [vx, vy, wz])
      [90:210]  joint_pos_rel (10x12, q - q_default)
      [210:330] joint_vel_rel (10x12, dq)
      [330:450] last_action (10x12, previous clipped policy output)
  - Depth preprocessing (`depth_encoder.onnx`, 20 Hz):
      48x27 metric depth (m) -> crop 2px border -> 23x44 -> 3x3 Gaussian blur
      (sigma=1.0, reflect pad) -> clip [0.1, 2.0] m -> normalize [0.0, 1.0].
      Input tensor shape [1, 2, 23, 44]: channel 0 = frame(t - 2), channel 1 = frame(t).
"""

from __future__ import annotations

import pathlib
from dataclasses import dataclass

import numpy as np
import onnxruntime as ort

JOINT_NAMES: tuple[str, ...] = (
    "FR_hip_joint",
    "FR_thigh_joint",
    "FR_calf_joint",
    "FL_hip_joint",
    "FL_thigh_joint",
    "FL_calf_joint",
    "RR_hip_joint",
    "RR_thigh_joint",
    "RR_calf_joint",
    "RL_hip_joint",
    "RL_thigh_joint",
    "RL_calf_joint",
)

DEFAULT_JOINT_POS = np.array(
    [
        -0.1, 0.8, -1.5,  # FR
        0.1, 0.8, -1.5,   # FL
        -0.1, 1.0, -1.5,  # RR
        0.1, 1.0, -1.5,   # RL
    ],
    dtype=np.float32,
)

ACTION_SCALE = np.array(
    [
        0.125, 0.25, 0.25,  # FR
        0.125, 0.25, 0.25,  # FL
        0.125, 0.25, 0.25,  # RR
        0.125, 0.25, 0.25,  # RL
    ],
    dtype=np.float32,
)

KP = 25.0
KD = 0.5
TORQUE_LIMIT = 30.0
ACTION_CLIP = 10.0

PROP_HISTORY_LEN = 10
DEPTH_MIN_M = 0.1
DEPTH_MAX_M = 2.0
DEPTH_RAW_H = 27
DEPTH_RAW_W = 48
DEPTH_CROP = 2  # (up, down, left, right) = (2, 2, 2, 2) -> (23, 44)
DEPTH_HISTORY_LEN = 4
DEPTH_HISTORY_SKIP = 2


def _make_gaussian_kernel_3x3(sigma: float = 1.0) -> np.ndarray:
    coords = np.array([-1.0, 0.0, 1.0], dtype=np.float32)
    w = np.exp(-0.5 * (coords / sigma) ** 2)
    k = np.outer(w, w)
    k /= k.sum()
    return k.astype(np.float32)


_GAUSS_K3 = _make_gaussian_kernel_3x3(1.0)


def _reflect_conv3x3(img: np.ndarray, kernel: np.ndarray) -> np.ndarray:
    """Exact NumPy equivalent of F.pad(..., mode='reflect') + F.conv2d(3x3)."""
    p = np.pad(img, ((1, 1), (1, 1)), mode="reflect")
    h, w = img.shape
    out = np.zeros((h, w), dtype=np.float32)
    for dy in range(3):
        for dx in range(3):
            out += kernel[dy, dx] * p[dy : dy + h, dx : dx + w]
    return out


def preprocess_depth_frame(raw_depth_m: np.ndarray) -> np.ndarray:
    """Convert raw metric depth image (meters) to normalized (23, 44) float32 in [0, 1].

    Accepts (27, 48) directly, or resizes arbitrary real-camera resolutions (e.g.
    240x424 from RealSense D435i) to (27, 48) via bilinear/area resize first.
    Zero/NaN/Inf pixels (RealSense invalid returns or far sky) are mapped to
    DEPTH_MAX_M (2.0 m), matching IsaacLab's ``depth_clipping_behavior='max'``.
    """
    d = np.asarray(raw_depth_m, dtype=np.float32)
    if d.ndim == 3:
        d = d[..., 0]
    # Replace NaN / Inf / non-positive invalid depth returns with max range (2.0 m)
    invalid = (~np.isfinite(d)) | (d <= 0.0)
    if np.any(invalid):
        d = np.where(invalid, DEPTH_MAX_M, d)

    if d.shape != (DEPTH_RAW_H, DEPTH_RAW_W):
        try:
            import cv2

            interp = cv2.INTER_AREA if d.shape[0] > DEPTH_RAW_H else cv2.INTER_LINEAR
            d = cv2.resize(d, (DEPTH_RAW_W, DEPTH_RAW_H), interpolation=interp)
        except ImportError:
            # Pure NumPy fallback nearest/block resize
            ys = np.linspace(0, d.shape[0] - 1, DEPTH_RAW_H).round().astype(np.int32)
            xs = np.linspace(0, d.shape[1] - 1, DEPTH_RAW_W).round().astype(np.int32)
            d = d[np.ix_(ys, xs)]

    # Clip to max_distance before blur (matches RayCasterCamera max_distance=2.0)
    d = np.clip(d, 0.0, DEPTH_MAX_M)
    # 1. Crop 2 px border on all sides -> (23, 44)
    c = DEPTH_CROP
    d = d[c : DEPTH_RAW_H - c, c : DEPTH_RAW_W - c]
    # 2. 3x3 Gaussian blur (sigma=1.0, reflect padding)
    d = _reflect_conv3x3(d, _GAUSS_K3)
    # 3. Clip to [0.1, 2.0] m and normalize to [0.0, 1.0]
    d = np.clip(d, DEPTH_MIN_M, DEPTH_MAX_M)
    d = (d - DEPTH_MIN_M) / (DEPTH_MAX_M - DEPTH_MIN_M)
    return d.astype(np.float32)


@dataclass
class StepResult:
    q_target: np.ndarray          # (12,) target joint angles in SDK2 order (rad)
    raw_action: np.ndarray        # (12,) clipped raw action in [-10, 10]
    gate_open: bool               # True if PROOF vision gate is open (gate >= 0.5)
    gate_value: float             # 1.0 or 0.0 from actor.onnx gate_out
    latest_depth_norm: np.ndarray # (23, 44) float32 depth frame currently fed to encoder


class ProofOnnxController:
    """Pure ONNX Runtime stateful controller for PROOF RSSM/GRU Vision Student."""

    def __init__(
        self,
        onnx_dir: str | pathlib.Path,
        *,
        num_threads: int = 1,
        default_joint_pos: np.ndarray = DEFAULT_JOINT_POS,
        action_scale: np.ndarray = ACTION_SCALE,
    ) -> None:
        onnx_dir = pathlib.Path(onnx_dir)
        enc_path = onnx_dir / "depth_encoder.onnx"
        act_path = onnx_dir / "actor.onnx"
        if not enc_path.exists() or not act_path.exists():
            raise FileNotFoundError(f"Missing depth_encoder.onnx or actor.onnx in {onnx_dir}")

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = num_threads
        opts.inter_op_num_threads = num_threads
        self.enc_sess = ort.InferenceSession(str(enc_path), sess_options=opts, providers=["CPUExecutionProvider"])
        self.act_sess = ort.InferenceSession(str(act_path), sess_options=opts, providers=["CPUExecutionProvider"])

        self.act_in_specs = [(i.name, list(i.shape), i.type) for i in self.act_sess.get_inputs()]
        self.act_out_names = [o.name for o in self.act_sess.get_outputs()]

        self.default_joint_pos = np.asarray(default_joint_pos, dtype=np.float32).copy()
        self.action_scale = np.asarray(action_scale, dtype=np.float32).copy()

        # History & recurrent buffers (initialized cleanly on reset())
        self._hist_ang_vel = np.zeros((PROP_HISTORY_LEN, 3), dtype=np.float32)
        self._hist_gravity = np.zeros((PROP_HISTORY_LEN, 3), dtype=np.float32)
        self._hist_cmd = np.zeros((PROP_HISTORY_LEN, 3), dtype=np.float32)
        self._hist_jpos = np.zeros((PROP_HISTORY_LEN, 12), dtype=np.float32)
        self._hist_jvel = np.zeros((PROP_HISTORY_LEN, 12), dtype=np.float32)
        self._hist_act = np.zeros((PROP_HISTORY_LEN, 12), dtype=np.float32)
        self._last_action = np.zeros(12, dtype=np.float32)

        self._depth_ring = np.zeros((DEPTH_HISTORY_LEN, 23, 44), dtype=np.float32)
        self._depth_latent = np.zeros((1, 64), dtype=np.float32)
        self._state: dict[str, np.ndarray] = {}
        self._reset_recurrent_state()
        self._initialized = False

    def _reset_recurrent_state(self) -> None:
        self._state = {}
        for name, shape, typ in self.act_in_specs:
            if name == "obs":
                continue
            resolved = [int(d) if isinstance(d, int) else 1 for d in shape]
            dtype = np.bool_ if "bool" in typ else np.float32
            self._state[name] = np.zeros(resolved, dtype=dtype)

    def reset(
        self,
        *,
        ang_vel_b: np.ndarray | None = None,
        proj_gravity_b: np.ndarray | None = None,
        cmd_vel: np.ndarray | None = None,
        q: np.ndarray | None = None,
        dq: np.ndarray | None = None,
        init_depth_norm: np.ndarray | None = None,
    ) -> None:
        """Reset all observation histories, depth ring buffer, and RSSM/gate states."""
        self._reset_recurrent_state()
        self._last_action.fill(0.0)
        self._hist_act.fill(0.0)

        if ang_vel_b is not None:
            self._hist_ang_vel[:] = np.asarray(ang_vel_b, dtype=np.float32)
        else:
            self._hist_ang_vel.fill(0.0)

        if proj_gravity_b is not None:
            self._hist_gravity[:] = np.asarray(proj_gravity_b, dtype=np.float32)
        else:
            self._hist_gravity[:] = np.array([0.0, 0.0, -1.0], dtype=np.float32)

        if cmd_vel is not None:
            self._hist_cmd[:] = np.asarray(cmd_vel, dtype=np.float32)
        else:
            self._hist_cmd.fill(0.0)

        if q is not None:
            self._hist_jpos[:] = np.asarray(q, dtype=np.float32) - self.default_joint_pos
        else:
            self._hist_jpos.fill(0.0)

        if dq is not None:
            self._hist_jvel[:] = np.asarray(dq, dtype=np.float32)
        else:
            self._hist_jvel.fill(0.0)

        if init_depth_norm is not None:
            frame = np.asarray(init_depth_norm, dtype=np.float32)
            self._depth_ring[:] = frame[None, :, :]
        else:
            self._depth_ring.fill(0.0)

        self._encode_depth_ring()
        self._initialized = True

    def _encode_depth_ring(self) -> None:
        # Select [frame(t - skip), frame(t)] = [ring[-1 - skip], ring[-1]]
        idx_old = DEPTH_HISTORY_LEN - 1 - DEPTH_HISTORY_SKIP  # index 1
        idx_new = DEPTH_HISTORY_LEN - 1                       # index 3
        pair = np.stack([self._depth_ring[idx_old], self._depth_ring[idx_new]], axis=0)  # (2, 23, 44)
        depth_in = pair[None, :, :, :].astype(np.float32)
        self._depth_latent = self.enc_sess.run(None, {"depth_image": depth_in})[0].astype(np.float32)

    def update_depth_raw(self, raw_depth_m: np.ndarray) -> np.ndarray:
        """Preprocess a new 20 Hz metric depth frame (m) and update depth_image_latent."""
        norm = preprocess_depth_frame(raw_depth_m)
        return self.update_depth_norm(norm)

    def update_depth_norm(self, depth_norm_23x44: np.ndarray) -> np.ndarray:
        """Push an already-normalized (23, 44) [0, 1] depth frame at 20 Hz and run encoder."""
        frame = np.asarray(depth_norm_23x44, dtype=np.float32)
        self._depth_ring[:-1] = self._depth_ring[1:]
        self._depth_ring[-1] = frame
        self._encode_depth_ring()
        return frame

    def force_depth_override(self, value: float) -> None:
        """Overwrite entire depth history with constant value (e.g. 0.0 blackout or 1.0 saturation)."""
        self._depth_ring.fill(float(value))
        self._encode_depth_ring()

    def _push_prop(
        self,
        ang_vel_b: np.ndarray,
        proj_gravity_b: np.ndarray,
        cmd_vel: np.ndarray,
        q: np.ndarray,
        dq: np.ndarray,
    ) -> np.ndarray:
        if not self._initialized:
            self.reset(ang_vel_b=ang_vel_b, proj_gravity_b=proj_gravity_b, cmd_vel=cmd_vel, q=q, dq=dq)
        else:
            self._hist_ang_vel[:-1] = self._hist_ang_vel[1:]
            self._hist_ang_vel[-1] = np.clip(ang_vel_b, -100.0, 100.0)

            self._hist_gravity[:-1] = self._hist_gravity[1:]
            self._hist_gravity[-1] = proj_gravity_b

            self._hist_cmd[:-1] = self._hist_cmd[1:]
            self._hist_cmd[-1] = cmd_vel

            self._hist_jpos[:-1] = self._hist_jpos[1:]
            self._hist_jpos[-1] = np.clip(q - self.default_joint_pos, -100.0, 100.0)

            self._hist_jvel[:-1] = self._hist_jvel[1:]
            self._hist_jvel[-1] = np.clip(dq, -100.0, 100.0)

            self._hist_act[:-1] = self._hist_act[1:]
            self._hist_act[-1] = np.clip(self._last_action, -ACTION_CLIP, ACTION_CLIP)

        # Term-major concatenation matching actor.onnx prop[450]
        return np.concatenate(
            [
                self._hist_ang_vel.reshape(-1),  # 30
                self._hist_gravity.reshape(-1),  # 30
                self._hist_cmd.reshape(-1),      # 30
                self._hist_jpos.reshape(-1),     # 120
                self._hist_jvel.reshape(-1),     # 120
                self._hist_act.reshape(-1),      # 120
            ],
            axis=0,
        ).astype(np.float32)

    def step(
        self,
        ang_vel_b: np.ndarray,
        proj_gravity_b: np.ndarray,
        cmd_vel: np.ndarray,
        q: np.ndarray,
        dq: np.ndarray,
    ) -> StepResult:
        """Run one 50 Hz control step using actor.onnx and return joint targets + gate status."""
        prop = self._push_prop(ang_vel_b, proj_gravity_b, cmd_vel, q, dq)
        packed_obs = np.concatenate([prop[None, :], self._depth_latent], axis=-1).astype(np.float32)
        feed = {"obs": packed_obs, **self._state}
        outs = self.act_sess.run(None, feed)
        out_map = dict(zip(self.act_out_names, outs))

        for name in list(self._state.keys()):
            out_key = name[:-3] + "_out" if name.endswith("_in") else name
            if out_key in out_map:
                self._state[name] = out_map[out_key]

        raw_action = np.clip(out_map["actions"][0].astype(np.float32), -ACTION_CLIP, ACTION_CLIP)
        self._last_action = raw_action.copy()
        q_target = self.default_joint_pos + self.action_scale * raw_action

        gate_val = float(out_map["gate_out"].reshape(-1)[0]) if "gate_out" in out_map else 1.0
        return StepResult(
            q_target=q_target,
            raw_action=raw_action,
            gate_open=(gate_val >= 0.5),
            gate_value=gate_val,
            latest_depth_norm=self._depth_ring[-1].copy(),
        )
