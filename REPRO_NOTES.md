# Unitree Go2 PROOF Reproduction Notes

> **Deploying to physical Unitree Go2 EDU (WSL / Orin NX)?** Start with **[DEPLOY_GO2_SIM2REAL.md](DEPLOY_GO2_SIM2REAL.md)** — it contains the full Sim2Real contract, bundled champion ONNX weights (`deploy/models/`), read-only D435i calibration script, and step-by-step bring-up checklist.

Based on [syw-robotics/proof-loco](https://github.com/syw-robotics/proof-loco) (PROOF: *Perceptive Robustness via Out-of-Distribution Fallback for Legged Locomotion*, CoRL 2026, [arXiv:2611.18305](https://arxiv.org/abs/2611.18305)).

## Target Hardware Configuration
- **Robot**: Unitree Go2 EDU (`unitree_sdk2` low-level 50 Hz control, `kp=25.0`, `kd=0.5`, simulated joint torque limit `30 Nm`; action order: `FR, FL, RR, RL` × `hip, thigh, calf`; action scales: hip `0.125`, thigh/calf `0.25`).
- **Depth Camera**: Intel RealSense D435i mounted at Unitree Go2 native head-top mounting holes, pitched **30° downward** below horizontal.
  - Default simulated depth optical origin (left IR imager) in `base` frame (`+X` forward, `+Y` left, `+Z` up):
    - `pos = (0.334, 0.017, 0.089) m`
    - `pitch = +30 deg` (downward, `xyzw` quaternion `(0.0, 0.258819, 0.0, 0.965926)`)
    - `FOV = 87 x 58 deg`, `48 x 27` -> border-crop 2 px -> `44 x 23`, clipped to `[0.1, 2.0] m`, normalized to `[0, 1]`, updated at `20 Hz` (2-frame skip history, `images[:, -1]` latest).
  - Domain randomization during student distillation covers `±8 mm` translation, `±2 deg` roll/yaw, and `±6 deg` pitch (`events_cfg.py`).
  - After physical mounting, exact extrinsics should be verified/refined via ground-plane depth fit + dual-IMU gravity alignment before final hardware testing.

## Training & Evaluation Pipeline (`scripts/ops/`)
1. **Isolated environment setup**: `bash scripts/ops/setup_env.sh`
   - Installs Isaac Lab 3.0 (`ovphysx` + `viser`), LocoLab, Z-RL, `proof_parkour`, and `z_rl_proof` in Python 3.12 via `uv`.
   - Automatically aligns `torch==2.11.0` / `torchvision==0.26.0` to `cu128` on drivers `< 580` (CUDA 12.x) or keeps `cu130` on drivers `>= 580`, and uses `warp-lang==1.20.1+cu12` on CUDA 12.x drivers.
2. **Stage 0 (Smoke Test)**: `smoke_teacher` (`256` envs, `20` iters) & `smoke_student` (`128` envs, `10` iters).
3. **Stage 1 (Teacher Pretrain)**: `Proof-Heightmap-Parkour-PPO-Go2`, `4096` envs, `1500` iters, `--pretrain_terrain`.
4. **Stage 2 (Teacher Parkour)**: `Proof-Heightmap-Parkour-PPO-Go2`, `4096` envs, `8500` iters (`1500 -> 10000`), `--resume`.
   - Evaluated via `scripts/ops/eval_teacher_ckpts.py` across `Lv.3-7` and `Lv.7-9`: **`model_9999.pt`** won #1 on `Lv.7-9` (`score=96.25`, parkour `98.8%`, all-terrain `98.6%`, blind non-parkour `96.4%`, torque `4.6/20.3 Nm`, action rate `1.29`).
5. **Stage 3 (30° D435i RSSM Student Distillation)**: `Proof-Vision-Parkour-RSSM-Distill-Go2`, `4096` envs, `10000` iters from Teacher `model_9999.pt`.
   - Evaluated via `scripts/ops/eval_student_ckpts.py` across 13 checkpoints (`model_4000`..`model_9999`, 220 envs, clean 30° depth + sudden mid-walk OOD blackout/saturation/noise + gate ablation):
     - **Primary Champion (`model_8000.pt`, combined #1)**:
       - `Lv.3-7` (`score=96.40`, #1): clean parkour `93.8%`, all-terrain `96.8%`, clean gate open `100.0%`, OOD non-parkour survival **`99.3%`**, OOD gate closed **`100.0%`** across all 3 failure modes (`blackout_0`, `saturate_1`, `heavy_noise`, `0 ms` median latency), torque `4.5/20.5 Nm`, action rate `1.23`.
       - `Lv.7-9` (`score=93.01`, #2): clean parkour `90.0%` (`high_stairs 100%`, `climb 90%`, `hurdle 90%`), OOD non-parkour survival **`97.9%`**, OOD gate closed **`100.0%`** across all 3 failure modes.
     - **Extreme-Parkour Backup (`model_9999.pt`, `Lv.7-9` #1)**:
       - `Lv.7-9` (`score=93.15`, #1): clean parkour `92.5%` (`hurdle 100%`, `high_stairs 100%`), OOD non-parkour survival `93.6%`, gate closed `99.4%`, action rate `1.25`.
6. **ONNX Export & Verification**:
   - Export: `bash scripts/ops/run_proof_stage.sh export_student Proof-Vision-Parkour-RSSM-Distill-Go2-Play <STUDENT_CKPT>`
   - Parity & Latency Check: `python scripts/ops/verify_student_onnx.py`
   - Verified on `model_8000.pt` & `model_9999.pt` (80-step recurrent rollout with OOD blackout at step 40):
     - `depth_encoder.onnx` (`614 KB`): max abs diff `5.36e-7` vs PyTorch, `0.22 ms` p50 (1-thread CPU).
     - `actor.onnx` (`1.65 MB`): max abs diff `1.88e-6` vs PyTorch, `0.27 ms` p50 (1-thread CPU), `80/80 (100%)` exact gate match (`total ~0.50 ms` vs `20 ms` 50 Hz budget).

## Exported ONNX Interface (Sim2Real Deployment Contract)
- **`depth_encoder.onnx`** (run at `20 Hz` on D435i thread):
  - Input: `depth_image` (`float32`, `[1, 2, 23, 44]`, normalized `[0, 1]` from `[0.1, 2.0] m`, channel `-1` = newest frame, channel `0` = 2 frames earlier)
  - Output: `depth_image_latent` (`float32`, `[1, 64]`)
- **`actor.onnx`** (run at `50 Hz` on Go2 low-level control loop):
  - Inputs:
    - `obs` (`float32`, `[1, 514]` = `concat(prop[450], depth_image_latent[64])`)
    - `deter_in` (`float32`, `[1, 128]`), `stoch_in` (`float32`, `[1, 32]`)
    - `gate_in` (`float32`, `[1, 1]`), `gate_valid_in` (`float32`, `[1, 1]`), `gate_open_in` (`bool`, `[1, 1]`)
  - Outputs:
    - `actions` (`float32`, `[1, 12]`, SDK2 joint order `FR, FL, RR, RL` × `hip, thigh, calf`)
    - `deter_out`, `stoch_out`, `gate_out`, `gate_valid_out`, `gate_open_out`, `gate_in_out` (feed back `*_out` to `*_in` each step; `gate_out == 0.0` indicates active blind OOD fallback)

## Independent MuJoCo Sim2Sim Verification (`deploy/`)
- **`deploy/proof_onnx_controller.py`**: Standalone pure NumPy + ONNX Runtime controller (zero PyTorch / IsaacLab / MuJoCo dependencies; directly reusable on Unitree Go2 EDU / Orin NX). Implements exact 10-frame term-major `prop[450]` history, 20 Hz 2-frame-skip depth ring buffer, `48x27 -> 23x44` crop + 3×3 reflect Gaussian blur + `[0.1, 2.0] m` normalization, and explicit RSSM `(deter, stoch)` + hysteresis gate loop.
- **`deploy/sim2sim_mujoco.py`**: Independent MuJoCo 4.x rigid-body simulator (`200 Hz` PD torque loop `kp=25, kd=0.5, ±30 Nm`, full IIT Go2 inertias & collisions, live `20 Hz` 30° head-mounted EGL pinhole depth camera with exact `0.05 m` metric near plane).
- **Verified 4/4 Pass on `student_rssm_30deg_model_8000` (10 s per track, `cmd_vx=0.90 m/s`)**:
  - `gap_leap` (`0.48 / 0.54 / 0.56 m` consecutive chasms): **10/10 s survived**, `8.67 m`, `0.87 m/s`, torque `4.6 / 18.2 Nm`, `clean_gate=100%`.
  - `platform_climb` (`24 cm` & `28 cm` vertical boxes): **10/10 s survived**, `8.03 m`, `max_z=0.66 m`, `0.82 m/s`, torque `4.8 / 24.9 Nm`, `clean_gate=100%`.
  - `hurdle_stairs` (`22 cm` & `26 cm` hurdles + 5-step up/down 25° stairs): **10/10 s survived**, `8.09 m`, `max_z=1.07 m`, `0.84 m/s`, torque `4.9 / 22.1 Nm`, `clean_gate=100%`.
  - `ood_fallback` (sudden full blackout `depth=0.0` at `t=2.0 s` before 26.5° up/down stairs + rough discrete blocks): **10/10 s survived**, `7.58 m`, `max_z=1.03 m`, `clean_gate=100%` before blackout, **`ood_closed=100%` in `0.0 ms`** (1 control step).

