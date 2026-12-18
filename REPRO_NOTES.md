# Unitree Go2 PROOF Reproduction Notes

Based on [syw-robotics/proof-loco](https://github.com/syw-robotics/proof-loco) (PROOF: *Perceptive Robustness via Out-of-Distribution Fallback for Legged Locomotion*, CoRL 2026, [arXiv:2611.18305](https://arxiv.org/abs/2611.18305)).

## Target Hardware Configuration
- **Robot**: Unitree Go2 EDU (`unitree_sdk2` low-level 50 Hz control, `kp=25.0`, `kd=0.5`, torque limit `30 Nm` in sim).
- **Depth Camera**: Intel RealSense D435i mounted at Unitree Go2 native head-top mounting holes, pitched **30° downward** below horizontal.
  - Default simulated depth optical origin (left IR imager) in `base` frame (`+X` forward, `+Y` left, `+Z` up):
    - `pos = (0.334, 0.017, 0.089) m`
    - `pitch = +30 deg` (downward)
    - `FOV = 87 x 58 deg`, `48 x 27` -> border-crop 2 px -> `44 x 23`, clipped to `[0.1, 2.0] m`, normalized to `[0, 1]`, updated at `20 Hz` (2-frame skip history).
  - Domain randomization during student distillation covers `±8 mm` translation, `±2 deg` roll/yaw, and `±6 deg` pitch (`events_cfg.py`).
  - After physical mounting, exact extrinsics can be verified/refined via ground-plane depth fit + dual-IMU alignment before final student distillation or sim2real deployment.

## Training Pipeline (`scripts/ops/`)
1. **Isolated environment setup**: `bash scripts/ops/setup_env.sh`
   - Installs Isaac Lab 3.0 (`ovphysx` + `viser`), LocoLab, Z-RL, `proof_parkour`, and `z_rl_proof` in Python 3.12 via `uv`.
   - Automatically aligns `torch==2.11.0` / `torchvision==0.26.0` to `cu128` on drivers `< 580` (CUDA 12.x) or keeps `cu130` on drivers `>= 580`.
2. **Stage 0 (Smoke Test)**: `smoke_teacher` (`256` envs, `20` iters) & `smoke_student` (`128` envs, `10` iters) to verify `ovphysx`, Warp ray-casting, and cuDNN.
3. **Stage 1 (Teacher Pretrain)**: `Proof-Heightmap-Parkour-PPO-Go2`, `4096` envs, `1500` iters, `--pretrain_terrain`.
4. **Stage 2 (Teacher Parkour)**: `Proof-Heightmap-Parkour-PPO-Go2`, `4096` envs, `8500` iters, `--resume`.
5. **Stage 3 (Student Vision Distillation, 30° D435i)**:
   - GRU student: `Proof-Vision-Parkour-Distill-Go2`, `4096` envs, `10000` iters.
   - RSSM student: `Parkour-Vision-Parkour-RSSM-Distill-Go2`, `4096` envs, `10000` iters.
6. **ONNX Export**: `export_student` exports `depth_encoder.onnx` + `actor.onnx` (and combined policy) for onboard deployment.
