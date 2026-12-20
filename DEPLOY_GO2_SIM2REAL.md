# Unitree Go2 EDU + 30° RealSense D435i — PROOF Sim2Real Deployment Guide

> **LATEST TURN-KEY RUNBOOK**: For direct execution on our calibrated Unitree Go2 EDU (`z = 62 mm, pitch = 33.26°, roll = -0.96°`), follow **[`SIM2REAL_RUNBOOK.md`](SIM2REAL_RUNBOOK.md)** and run `deploy/go2_proof_deploy.py` **verbatim** (do NOT wrap it in a custom controller or add extra safety guards!).

> **Handoff note for Codex / WSL deployment engineer**: This repository is **100% self-contained for Sim2Real deployment**. Both exported ONNX model bundles, the Sim2Sim-verified pure-NumPy/ONNX controller, the independent MuJoCo Sim2Sim test suite, the read-only D435i calibration script, and the safety-first `unitree_sdk2py` deployment runner are already committed in `deploy/`. Do **not** alter the verified observation layout, joint order, action scales, or depth preprocessing unless physical calibration shows mounting outside the training tolerance.

---

## 1. Repository Deployment Map

```text
deploy/
├── models/
│   ├── student_rssm_30deg_model_8000/   # PRIMARY CHAMPION (recommended for Go2!)
│   │   ├── depth_encoder.onnx           # 597 KB | 20 Hz | [1, 2, 23, 44] -> [1, 64]
│   │   ├── actor.onnx                   # 1.58 MB | 50 Hz | [1, 514] + states -> actions[1, 12] + gate_out
│   │   └── model_info.json              # Verified ONNX specs, parity & camera mount metadata
│   └── student_rssm_30deg_model_9999/   # BACKUP (Lv.7-9 extreme parkour #1)
│       ├── depth_encoder.onnx
│       ├── actor.onnx
│       └── model_info.json
├── proof_onnx_controller.py             # Pure NumPy + ONNX Runtime controller (zero PyTorch/IsaacLab/MuJoCo)
├── sim2sim_mujoco.py                    # Independent MuJoCo 4.x Sim2Sim test & video/viewer runner
├── calibrate_d435i_readonly.py          # STRICTLY READ-ONLY D435i pose, latency, occlusion & ONNX gate dry-run
└── go2_proof_deploy.py                  # Safety-first Unitree Go2 EDU (unitree_sdk2py + pyrealsense2) node
```

### Why `student_rssm_30deg_model_8000` is the Primary Champion
- **IsaacLab `ovphysx` evaluation (220 envs, `±8 mm / ±6°` camera DR)**:
  - `Lv.3–7`: `#1` overall (`96.40`), clean parkour `93.8%`, all-terrain `96.8%`, clean gate open `100.0%`, **OOD fallback survival `99.3%`**, **OOD gate closure `100.0%`** across all 3 failure modes (`blackout_0`, `saturate_1`, `heavy_noise`, median `0 ms` latency).
  - `Lv.7–9`: `#2` overall (`93.01`), clean parkour `90.0%` (`high_stairs 100%`, `climb 90%`, `hurdle 90%`), **OOD fallback survival `97.9%`**, **OOD gate closure `100.0%`**.
- **PyTorch vs ONNX Runtime parity (80-step recurrent rollout + OOD blackout)**:
  - `depth_encoder.onnx`: max abs error `5.36e-7`, 1-thread CPU latency **`0.22 ms` p50**.
  - `actor.onnx`: max abs error `1.88e-6`, 1-thread CPU latency **`0.27 ms` p50**, **`80/80 (100%)` exact gate match** (total `0.50 ms` vs `20 ms` 50 Hz budget).
- **Independent MuJoCo 4.2 Sim2Sim (`deploy/sim2sim_mujoco.py`, pure ONNX + live 30° EGL depth)**:
  - **4/4 tracks passed (`10.0/10.0 s` each, `cmd_vx=0.90 m/s`)**:
    - `gap_leap` (`0.48 / 0.54 / 0.56 m` chasms): `8.67 m`, peak torque `18.2 Nm`, `clean_gate=100%`.
    - `platform_climb` (`24 & 28 cm` vertical boxes): `8.03 m`, `max_z=0.66 m`, peak torque `24.9 Nm`, `clean_gate=100%`.
    - `hurdle_stairs` (`22 & 26 cm` hurdles + 5-step up/down 25° stairs): `8.09 m`, `max_z=1.07 m`, peak torque `22.1 Nm`, `clean_gate=100%`.
    - `ood_fallback` (sudden `depth=0.0` blackout at `t=2.0 s` before 26.5° up/down stairs + rubble): `7.58 m`, `max_z=1.03 m`, **`ood_closed=100%` in `0.0 ms`** (single control step).

---

## 2. Bit-Exact Sim2Real Contract (DO NOT MODIFY)

If you run `deploy/go2_proof_deploy.py` directly, `ProofOnnxController` already enforces every rule below. If Codex ports this to C++ (e.g., `unitree_sdk2` + `onnxruntime` C++ + `librealsense2`), match these constants **exactly**:

### 2.1 Hardware & Camera Mounting
- **Robot**: Unitree Go2 EDU (`rt/lowstate` / `rt/lowcmd`, 50 Hz policy, `kp = 25.0`, `kd = 0.5`, torque limit `30.0 Nm`).
  - Go2 built-in LiDAR (L1) and built-in monocular RGB are **NOT** used by the policy.
- **Depth Camera**: Intel RealSense **D435i** mounted at **Unitree Go2 native head-top mounting holes**, pitched **30° downward** below horizontal:
  - Nominal depth optical origin (left IR imager) in `base` frame (`+X` forward, `+Y` left, `+Z` up):
    - `pos = (0.334, 0.017, 0.089) m`
    - `pitch = +30.0°` downward
  - Trained domain randomization envelope: `±8 mm` xyz, `±6°` pitch (`24°–36°`), `±2°` roll/yaw.

### 2.2 Joint Order, Default Angles & Action Mapping
Exact Unitree SDK2 12-joint order (`0..11`):
```text
idx:   0        1         2        3        4         5        6        7         8        9        10        11
name:  FR_hip   FR_thigh  FR_calf  FL_hip   FL_thigh  FL_calf  RR_hip   RR_thigh  RR_calf  RL_hip   RL_thigh  RL_calf
q_def: -0.10    +0.80     -1.50    +0.10    +0.80     -1.50    -0.10    +1.00     -1.50    +0.10    +1.00     -1.50
scale: 0.125    0.250     0.250    0.125    0.250     0.250    0.125    0.250     0.250    0.125    0.250     0.250
```
- Action clipping: `a = clip(raw_action, -10.0, 10.0)` (store `a` as `last_action`!)
- Target joint angle: `q_target = q_def + scale * a`
- Low-level motor command (`rt/lowcmd` mode `0x01`): `q = q_target`, `dq = 0`, `kp = 25.0`, `kd = 0.5`, `tau = 0`.

### 2.3 Proprioception `prop` (450 dims, **TERM-MAJOR**, oldest -> newest)
> **CRITICAL**: `prop` is **NOT** frame-major `[f0(45)..f9(45)]`! It is **term-major** across 10 history frames (`0.20 s` at `50 Hz`, oldest first, newest last):
- `prop[0:30]` (`10 × 3`): `base_ang_vel` in body frame (`rad/s`, directly from `imu_state.gyroscope`, clipped `[-100, 100]`)
- `prop[30:60]` (`10 × 3`): `projected_gravity` in body frame `R_wb^T @ [0, 0, -1]` (from `imu_state.quaternion [w,x,y,z]`; upright = `[0, 0, -1]`)
- `prop[60:90]` (`10 × 3`): `velocity_commands` `[vx, vy, wz]`
- `prop[90:210]` (`10 × 12`): `joint_pos_rel = q - q_def` (clipped `[-100, 100]`)
- `prop[210:330]` (`10 × 12`): `joint_vel_rel = dq` (clipped `[-100, 100]`)
- `prop[330:450]` (`10 × 12`): `last_action` (previous clipped action `[-10, 10]`, initialized to `0.0` on reset)

### 2.4 Depth Image Preprocessing (`depth_encoder.onnx`, 20 Hz)
1. Capture metric depth in meters (`z16 * depth_scale`) from D435i (e.g., `424×240 @ 30 fps`).
2. Map invalid/zero/NaN pixels to `2.0 m` (`DEPTH_MAX_M`), resize to `48 × 27` (`W=48, H=27`, `INTER_AREA`), clip `[0.0, 2.0] m`.
3. Crop 2 px on all 4 borders -> `23 × 44` (`d[2:25, 2:46]`).
4. Apply 3×3 Gaussian blur (`sigma = 1.0`, `reflect` border padding).
5. Clip to `[0.1, 2.0] m` and normalize to `[0.0, 1.0]`: `(d - 0.1) / 1.9`.
6. Maintain a 4-frame `20 Hz` ring buffer `[r0, r1, r2, r3]` (`r3` newest) and feed `[1, 2, 23, 44]` = `[r1, r3]` (2-frame skip = `0.10 s` apart, channel `1` = newest) into `depth_encoder.onnx` -> `depth_image_latent [1, 64]`.
   - If the depth stream drops/stalls (`> 0.25 s`), overwrite the ring buffer with `0.0` so PROOF cleanly triggers OOD blind fallback (`gate_out -> 0.0`).

### 2.5 `actor.onnx` Recurrent & PROOF Gate Loop (50 Hz)
- **Inputs**:
  - `obs`: `float32 [1, 514]` = `concat(prop[450], depth_image_latent[64])`
  - `deter_in`: `float32 [1, 128]` (zeros on reset, then feed `deter_out`)
  - `stoch_in`: `float32 [1, 32]` (zeros on reset, then feed `stoch_out`)
  - `gate_in`: `float32 [1, 1]` (zeros on reset, then feed `gate_out`)
  - `gate_valid_in`: `float32 [1, 1]` (zeros on reset, then feed `gate_valid_out`)
  - `gate_open_in`: `bool [1, 1]` (`False` on reset, then feed `gate_open_out`)
- **Outputs**:
  - `actions [1, 12]`, `deter_out [1, 128]`, `stoch_out [1, 32]`, `gate_out [1, 1]`, `gate_valid_out [1, 1]`, `gate_open_out [1, 1]`, `gate_in_out [1, 1]`.
- **Hardware Safety Link**: When `gate_out == 0.0` for `> 0.5 s`, cap forward speed (`<= 0.55 m/s`) and warn operator that the robot is in **blind proprioceptive fallback mode** (safe on flat ground, stairs, slopes, rubble — do NOT drive into wide gaps/high walls while blind!).

### 2.6 Low-Gain PD Safety Guard Contract (CRITICAL — Do NOT Clamp `q_target` to URDF Limits!)
- Because PROOF runs low-gain PD (`kp = 25.0, kd = 0.5`), the policy **intentionally** outputs virtual targets `q_target` outside URDF mechanical stops (for example, `calf q_target = -0.57 rad` while physical `q_actual = -1.39 rad` to produce a normal `20.5 Nm` stance push-off torque).
- **NEVER** clamp `q_target` to URDF joint limits (`[-2.7227, -0.83776]`) and **NEVER** E-stop on `q_target` alone or single-tick PD torque estimates!
- Instead, use `MotorSafetyGuard` in `deploy/go2_proof_deploy.py` (see full root-cause report & upgrade checklist in [`CODEX_FIX_PLAN.md`](CODEX_FIX_PLAN.md)):
  1. Smoothly saturate `q_cmd` to the exact PD torque envelope around measured `(q, dq)` (`hip 24 Nm`, `thigh 26 Nm`, `calf 35 Nm`; no E-stop).
  2. Engage soft-wall braking **only when measured `q_actual`** is within `0.05 rad` of a URDF mechanical stop.
  3. E-stop only on physical faults: `L2+B` / `Ctrl+C`, body tilt `> 60°`, measured `q_actual` past URDF limit `+0.08 rad`, sustained measured `|tau_est|` stall `> 0.50 s`, motor temp `>= 75°C`, or `rt/lowstate` timeout (`0.25 s` recommended on WSL2).

---

## 3. Step-by-Step WSL & Go2 EDU Bring-Up Checklist

### Step 0 — Clone & Verify Pure-ONNX Controller Offline (WSL)
```bash
git clone https://github.com/yzm671/go2-proof-parkour.git
cd go2-proof-parkour

# Minimal deployment dependencies (skip IsaacLab / PyTorch entirely!)
pip install numpy onnxruntime opencv-python pyrealsense2
# Plus unitree_sdk2py (already installed in your WSL/Orin env, or from unitree_sdk2_python)

# 1-second offline smoke test of the exported champion ONNX controller:
python3 -c "
import numpy as np
from deploy.proof_onnx_controller import ProofOnnxController, DEFAULT_JOINT_POS, preprocess_depth_frame
ctrl = ProofOnnxController('deploy/models/student_rssm_30deg_model_8000')
ctrl.reset(q=DEFAULT_JOINT_POS, init_depth_norm=preprocess_depth_frame(np.full((27,48), 0.9, np.float32)))
for _ in range(5): r = ctrl.step(np.zeros(3), np.array([0,0,-1.0]), np.array([0.8,0,0]), DEFAULT_JOINT_POS, np.zeros(12))
assert r.gate_open, 'Expected gate open on clean depth'
ctrl.force_depth_override(0.0)
for _ in range(5): r2 = ctrl.step(np.zeros(3), np.array([0,0,-1.0]), np.array([0.8,0,0]), DEFAULT_JOINT_POS, np.zeros(12))
assert not r2.gate_open, 'Expected gate closed on blackout'
print('OFFLINE ONNX CONTROLLER SMOKE TEST: PASS')
"
```

### Step 1 — (Optional) Re-run Independent MuJoCo Sim2Sim Locally
If `mujoco`, `scipy`, `trimesh`, and `imageio[ffmpeg]` are installed on the WSL PC:
```bash
python3 deploy/sim2sim_mujoco.py \
  --onnx_dir deploy/models/student_rssm_30deg_model_8000 \
  --tracks gap_leap platform_climb hurdle_stairs ood_fallback \
  --duration 10.0 --cmd_vx 0.90 \
  --output_video sim2sim_check.mp4
# Add --viewer to open interactive MuJoCo 3D viewer on the first track
```

### Step 2 — WSL Hardware Connectivity Check (Before Powering Low-Level Control)
- **Go2 Ethernet**: Connect Go2 EDU to the PC (typically static IP `192.168.123.xxx/24`, Go2 onboard PC at `192.168.123.18` / `192.168.123.161`). Verify `ip a` and `ping 192.168.123.18` inside WSL (use WSL2 `networkingMode=mirrored` so DDS multicast `rt/lowstate` & `rt/lowcmd` pass cleanly!).
  - *Tip*: For best real-time jitter (< 2 ms) and zero cable drag during parkour, deploying directly on the **Go2 EDU onboard Jetson Orin NX** (connected via USB3 directly to D435i) is strongly recommended for untethered parkour; running from WSL over Ethernet + `usbipd` is fine for tethered bench calibration and initial walking tests.
- **D435i USB3 in WSL**: If running from Windows WSL2, attach the D435i via `usbipd attach --wsl --busid <BUSID>` and confirm `rs-enumerate-devices` sees USB 3.x (`424x240 @ 30 fps`).
- **Disable Go2 Sport Mode (`motion_switcher`)** ONLY when ready for Step 4 low-level `rt/lowcmd` control (keep Sport Mode active / robot standing normally during Step 3 read-only calibration!).

### Step 3 — Strictly Read-Only D435i Calibration & Hand-Cover Gate Dry-Run
Place Go2 standing normally on clear flat ground (`0.4–1.8 m` clear ahead), **do NOT disable Sport Mode yet**, and run:
```bash
python3 deploy/calibrate_d435i_readonly.py \
  --go2_iface <YOUR_NIC> \
  --base_height_m 0.33 \
  --dry_run_onnx deploy/models/student_rssm_30deg_model_8000 \
  --dry_run_seconds 15
```
Verify all 4 checks print **`PASS`**:
1. Stream rate `>= 20 Hz` (`~30 Hz`), frame `dt p99 < 50 ms`.
2. Relative pitch within `30.0° ± 6.0°` (`24°–36°`) and roll within `±2.0°`. If outside range, adjust the vendor bracket screw and re-run!
3. Near self-occlusion (`< 0.22 m`) in cropped `44×23` `< 5%`.
4. During the 15 s dry-run, `GATE=OPEN (VISION)` on clear floor -> cover lens with your hand -> immediately flips to `GATE=CLOSED (OOD FALLBACK)` -> uncover -> flips back to `OPEN`!

### Step 4 — Tethered Hardware Test 1: Pure Blind Mode (`--blind_only`)
**Suspend / hoist Go2 with a safety gantry or spotter first!** Confirm `rt/lowstate` works in `--dry_run`, then disable Unitree high-level Sport Mode and test **pure proprioception first** (zero vision):
```bash
# 4a. Dry-run (reads rt/lowstate + joystick, publishes ZERO motor commands):
python3 deploy/go2_proof_deploy.py --iface <YOUR_NIC> --blind_only --dry_run

# 4b. Live tethered blind-walking test (smooth 3s stand-up -> pure proprioceptive walk):
python3 deploy/go2_proof_deploy.py --iface <YOUR_NIC> --blind_only --max_vx 0.60
```
Verify smooth stand-up, upright stance stability, joystick `ly` forward/backward, `lx` strafe, `rx` yaw, and instant damping E-stop via **`L2 + B`** or **`Ctrl+C`**. Only proceed to Step 5 once blind flat-ground walking & mild stairs feel rock solid!

### Step 5 — Tethered Hardware Test 2: Full 30° D435i Vision Parkour + OOD Fallback
```bash
python3 deploy/go2_proof_deploy.py \
  --iface <YOUR_NIC> \
  --onnx_dir deploy/models/student_rssm_30deg_model_8000 \
  --max_vx 0.85 \
  --ood_max_vx 0.55
```
1. Walk on flat ground first and confirm terminal shows `mode=VISION`.
2. Cover D435i briefly with your hand while walking on flat ground / mild stairs -> confirm instant switch to `mode=BLIND_FALLBACK` with smooth gait continuity.
3. Progressively test low curb (`10–15 cm`) -> stairs -> `20–25 cm` platform climb -> gaps (with spotter & soft landing mat!).
4. Optional: compare against backup weights `--onnx_dir deploy/models/student_rssm_30deg_model_9999` on extreme hurdles/high stairs.

---

## 4. Direct Handoff Checklist for Codex on the WSL Machine

When starting a Codex session on the target WSL machine, you can paste:
> *"Please read `DEPLOY_GO2_SIM2REAL.md` and `deploy/proof_onnx_controller.py`. Help me verify the WSL Ethernet/USB connection to our Unitree Go2 EDU + 30° D435i, run `deploy/calibrate_d435i_readonly.py` first (read-only), and then adapt/launch `deploy/go2_proof_deploy.py` (or port `ProofOnnxController` 1:1 into our C++ `unitree_sdk2` deployment stack on Orin NX) while strictly preserving the verified ONNX contract in Section 2."*
