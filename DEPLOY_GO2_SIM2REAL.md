# Unitree Go2 EDU + 30° RealSense D435i — PROOF Sim2Real Deployment Guide

This repository is **100% self-contained for Sim2Real deployment** of our reproduced PROOF RSSM Vision Student policy (`student_rssm_30deg_model_8000`) on a physical **Unitree Go2 EDU** with an **Intel RealSense D435i** mounted on the Unitree native head-top adjustable bracket (~30° downward pitch). Both exported ONNX bundles, the pure-NumPy/ONNX controller, the independent MuJoCo Sim2Sim test suite, the read-only D435i calibration script, and the turn-key `unitree_sdk2py` deployment runner are included under `deploy/`.

---

## 1. Repository Deployment Map

```text
deploy/
├── models/
│   ├── student_rssm_30deg_model_8000/   # PRIMARY CHAMPION (verified Sim2Sim + Sim2Real)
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
└── go2_proof_deploy.py                  # Turn-key Unitree Go2 EDU (unitree_sdk2py + pyrealsense2) node
```

### Verification Summary (`student_rssm_30deg_model_8000`)
- **IsaacLab `ovphysx` evaluation (220 envs, `±8 mm / ±6°` camera DR)**:
  - `Lv.3–7`: `#1` overall (`96.40`), clean parkour `93.8%`, all-terrain `96.8%`, clean gate open `100.0%`, **OOD fallback survival `99.3%`**, **OOD gate closure `100.0%`** across `blackout_0`, `saturate_1`, and `heavy_noise` (median `0 ms` latency).
  - `Lv.7–9`: `#2` overall (`93.01`), clean parkour `90.0%` (`high_stairs 100%`, `climb 90%`, `hurdle 90%`), **OOD fallback survival `97.9%`**, **OOD gate closure `100.0%`**.
- **PyTorch vs ONNX Runtime parity (80-step recurrent rollout + OOD blackout)**:
  - `depth_encoder.onnx`: max abs error `5.36e-7`, 1-thread CPU latency **`0.22 ms` p50**.
  - `actor.onnx`: max abs error `1.88e-6`, 1-thread CPU latency **`0.27 ms` p50**, **`80/80 (100%)` exact gate match** (total `0.50 ms` vs `20 ms` 50 Hz budget).
- **Independent MuJoCo 4.2 Sim2Sim (`deploy/sim2sim_mujoco.py`, pure ONNX + live 30° EGL depth)**:
  - Nominal pose (`z=89 mm, pitch=30°`): **4/4 tracks passed** (`gap_leap` `8.67 m`, `platform_climb` `8.03 m`, `hurdle_stairs` `8.09 m`, `ood_fallback` `7.58 m`, `ood_closed=100%` in `0.0 ms`).
  - Calibrated hardware pose (`z=62 mm, pitch=33.26°, roll=-0.96°, VFOV=59.07°`) + `MotorSafetyGuard`: **PASS** with **0 false safety triggers** on flat walk (`0.55 m/s`), `12/15/18 cm` single steps (`0.65–0.80 m/s`), `24/28 cm` platform climbs (`0.85 m/s`), hurdles + 5-step stairs (`0.85 m/s`), and OOD blackout (`0.70 m/s`).
- **Physical Unitree Go2 EDU Sim2Real (Onboard Jetson Orin NX, branch `logs/go2-20261221`)**:

| Trial | Mode | Walk Duration | Stop Reason | Gate Open | Peak Tilt (tail) | Peak `|tau_est|` | Max `lowstate` Age | False Guard Trips |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `192525` | Dry-run (D435i live) | `99.2 s` | `keyboard_sigint` | `100.0%` | `5.7°` | `0.3 Nm` | `6.6 ms` | **0** |
| `193246` | Blind walk (`--blind_only`) | `225.7 s` | `controlled_lie_down` | `0.0%` | `6.5°` | `20.4 Nm` | `3.8 ms` | **0** |
| `194115` | Vision + hand-cover OOD | `61.1 s` | `controlled_lie_down` | `83.2%` | `5.0°` | `19.6 Nm` | `5.4 ms` | **0** |
| `194936` | Live vision step climbing | `26.8 s` | `controlled_lie_down` | `93.0%` | `23.3°` | `27.0 Nm` | `4.0 ms` | **0** |

---

## 2. Bit-Exact Sim2Real Contract (DO NOT MODIFY)

If you run `deploy/go2_proof_deploy.py` directly, `ProofOnnxController` enforces every rule below automatically. If porting to C++ (`unitree_sdk2` + `onnxruntime` + `librealsense2`), preserve these constants **exactly**:

### 2.1 Hardware & Camera Mounting
- **Robot**: Unitree Go2 EDU (`rt/lowstate` / `rt/lowcmd`, 50 Hz policy, `kp = 25.0`, `kd = 0.5`, training torque limit `30.0 Nm`).
  - Go2 built-in LiDAR (L1) and built-in monocular RGB are **NOT** used by the policy.
- **Depth Camera**: Intel RealSense **D435i** mounted upright and centered on the **Unitree Go2 native head-top bracket**, pitched ~30° downward:
  - Training nominal in `base` frame (`+X` forward, `+Y` left, `+Z` up): `pos = (0.334, 0.017, 0.089) m`, `pitch = +30.0°` downward (DR: `±8 mm` xyz, `±6°` pitch, `±2°` roll/yaw).
  - Verified hardware mount calibration: `z ≈ 0.062 m`, `pitch = 33.26°` down, `roll = -0.96°`, `424×240 @ 30 fps` (`fx = fy = 211.8`, `0.00%` self-occlusion).

### 2.2 Joint Order, Default Angles & Action Mapping
Exact Unitree SDK2 12-joint order (`0..11`):
```text
idx:   0        1         2        3        4         5        6        7         8        9        10        11
name:  FR_hip   FR_thigh  FR_calf  FL_hip   FL_thigh  FL_calf  RR_hip   RR_thigh  RR_calf  RL_hip   RL_thigh  RL_calf
q_def: -0.10    +0.80     -1.50    +0.10    +0.80     -1.50    -0.10    +1.00     -1.50    +0.10    +1.00     -1.50
scale: 0.125    0.250     0.250    0.125    0.250     0.250    0.125    0.250     0.250    0.125    0.250     0.250
```
- Action clipping: `a = clip(raw_action, -10.0, 10.0)` (always store `a` as `last_action`!).
- Virtual target joint angle: `q_target = q_def + scale * a`.
- Low-level motor command (`rt/lowcmd` mode `0x01`): `q = q_cmd`, `dq = 0`, `kp = 25.0`, `kd = 0.5`, `tau = 0`.

### 2.3 Proprioception `prop` (450 dims, **TERM-MAJOR**, oldest -> newest)
> **CRITICAL**: `prop` is **NOT** frame-major! It is **term-major** across 10 history frames (`0.20 s` at `50 Hz`, oldest first, newest last):
- `prop[0:30]` (`10 × 3`): `base_ang_vel` in body frame (`rad/s`, directly from `imu_state.gyroscope`, clipped `[-100, 100]`)
- `prop[30:60]` (`10 × 3`): `projected_gravity` in body frame `R_wb^T @ [0, 0, -1]` (from `imu_state.quaternion [w,x,y,z]`; upright = `[0, 0, -1]`)
- `prop[60:90]` (`10 × 3`): `velocity_commands` `[vx, vy, wz]`
- `prop[90:210]` (`10 × 12`): `joint_pos_rel = q - q_def` (clipped `[-100, 100]`)
- `prop[210:330]` (`10 × 12`): `joint_vel_rel = dq` (clipped `[-100, 100]`)
- `prop[330:450]` (`10 × 12`): `last_action` (previous clipped policy output `[-10, 10]`, initialized to `0.0` on reset)

### 2.4 Depth Image Preprocessing (`depth_encoder.onnx`, 20 Hz)
1. Capture metric depth in meters (`z16 * depth_scale`) from D435i (`424×240 @ 30 fps`).
2. Map invalid/zero/NaN pixels to `2.0 m` (`DEPTH_MAX_M`), resize to `48 × 27` (`W=48, H=27`, `INTER_AREA`), clip `[0.0, 2.0] m`.
3. Crop 2 px on all 4 borders -> `23 × 44` (`d[2:25, 2:46]`).
4. Apply 3×3 Gaussian blur (`sigma = 1.0`, `reflect` border padding).
5. Clip to `[0.1, 2.0] m` and normalize to `[0.0, 1.0]`: `(d - 0.1) / 1.9`.
6. Maintain a 4-frame `20 Hz` ring buffer `[r0, r1, r2, r3]` (`r3` newest) and feed `[1, 2, 23, 44]` = `[r1, r3]` (2-frame skip = `0.10 s` apart, channel `1` = newest) into `depth_encoder.onnx` -> `depth_image_latent [1, 64]`.
   - If the depth stream drops/stalls (`> 0.25 s`), overwrite the ring buffer with `0.0` so PROOF cleanly triggers OOD blind fallback (`gate_out -> 0.0`).

### 2.5 `actor.onnx` Recurrent & PROOF Gate Loop (50 Hz)
- **Inputs**: `obs [1, 514]` (`concat(prop[450], depth_image_latent[64])`), `deter_in [1, 128]`, `stoch_in [1, 32]`, `gate_in [1, 1]`, `gate_valid_in [1, 1]`, `gate_open_in [1, 1]` (`bool`).
- **Outputs**: `actions [1, 12]`, `deter_out`, `stoch_out`, `gate_out`, `gate_valid_out`, `gate_open_out`, `gate_in_out`.
- **Automatic OOD Fallback Speed Cap**: When `gate_out == 0.0` for `> 0.5 s`, forward command speed is capped to `<= 0.55 m/s` (safe on flat ground, stairs, slopes, rubble; do not drive into wide gaps while blind).

### 2.6 Low-Gain PD Safety Guard Contract (CRITICAL)
Because PROOF runs low-gain PD (`kp = 25.0, kd = 0.5`), the policy **intentionally** outputs virtual targets `q_target` outside URDF mechanical limits (e.g., `calf q_target = -0.57 rad` while physical `q_actual = -1.39 rad` to produce a normal `20.5 Nm` stance push-off torque).
- **NEVER** clamp virtual `q_target` to URDF kinematic limits (`[-2.7227, -0.83776]`) and **NEVER** E-stop on `q_target` or single-tick PD torque estimates.
- `MotorSafetyGuard` in `deploy/go2_proof_deploy.py` implements the verified protection stack:
  1. **Smooth PD torque-envelope saturation** on `q_cmd` around measured `(q, dq)` (`hip 24 Nm`, `thigh 26 Nm`, `calf 35 Nm`; saturate only, never E-stops).
  2. **Real-position soft wall** engaging **only when measured `q_actual`** is within `0.02 rad` of a URDF stop (brakes outward push, never E-stops).
  3. **Hard E-stop (passive damping `kp=0, kd=3.0`) ONLY on 6 real physical faults**:
     - Remote `L2 + B` or keyboard `Ctrl+C`
     - Body tilt `> 65°`
     - Measured `q_actual` past URDF stop `+0.30 rad` (encoder fault)
     - Sustained measured `|tau_est|` stall (`hip/thigh > 23.5 Nm` or `calf > 40.0 Nm`) for `>= 0.60 s` continuously
     - Motor temperature `>= 78°C`
     - Non-finite values or `rt/lowstate` timeout (`> 0.30 s` default; onboard Jetson Orin NX sees `2–7 ms`)

---

## 3. Running on Unitree Go2 EDU (Recommended: Onboard Jetson Orin NX)

> Running directly on Go2 EDU's onboard **Jetson Orin NX** (`< 7 ms` DDS jitter, USB3 direct to D435i, zero Ethernet tether drag) is strongly recommended over WSL2 bridged Ethernet.

### Step 0 — Install Minimal Dependencies & Run Offline Self-Test
```bash
git clone https://github.com/yzm671/go2-proof-parkour.git
cd go2-proof-parkour
pip install numpy onnxruntime opencv-python pyrealsense2
# Plus unitree_sdk2py

# Verify MotorSafetyGuard, remote parser & flight recorder offline (10/10 PASS):
python3 deploy/go2_proof_deploy.py --self_test
```

### Step 1 — (Optional) Read-Only D435i Pose & Gate Check
Place Go2 standing normally on flat ground (keep Sport Mode active):
```bash
python3 deploy/calibrate_d435i_readonly.py \
  --go2_iface <IFACE> \
  --base_height_m 0.33 \
  --dry_run_onnx deploy/models/student_rssm_30deg_model_8000 \
  --dry_run_seconds 15
```

### Step 2 — Dry-Run Telemetry Check (Zero Motor Commands)
```bash
python3 deploy/go2_proof_deploy.py --iface <IFACE> --dry_run --auto_start
```

### Step 3 — Live Deployment (Blind Walk -> Full 30° D435i Vision Parkour)
Lay Go2 down first before releasing Sport Mode (`--release_sport`).

- **Pure Blind Mode (`--blind_only`)**:
```bash
python3 deploy/go2_proof_deploy.py \
  --iface <IFACE> \
  --release_sport \
  --blind_only \
  --max_vx 0.60
```

- **Full 30° D435i Vision + Automatic OOD Fallback**:
```bash
python3 deploy/go2_proof_deploy.py \
  --iface <IFACE> \
  --release_sport \
  --onnx_dir deploy/models/student_rssm_30deg_model_8000 \
  --max_vx 0.85 \
  --ood_max_vx 0.55
```

- **Wireless Remote Controls**:
  - **`Start`** (or terminal **`Enter`**): smooth 3.0 s cosine stand-up to `DEFAULT_JOINT_POS` -> smooth gain handover to 50 Hz policy.
  - **Left stick (`ly/lx`) / Right stick (`rx`)**: forward/strafe/yaw (use `vx = 0.65–0.85 m/s` when climbing `10–25 cm` steps).
  - **`B`** (hold `0.1 s`, without `L2`): smooth 2.0 s controlled lie-down -> passive damping -> clean exit.
  - **`L2 + B`** or **`Ctrl+C`**: instant passive damping E-stop.
- **Flight Recorder**: Every exit automatically writes the last 5.0 s of telemetry (`summary.json`, `telemetry.csv`, `depth_tail.npz`) under `logs/go2_runs/<timestamp>/`.
- **Restore Factory Sport Mode** (only after robot is lying down):
```bash
python3 deploy/go2_proof_deploy.py --iface <IFACE> --restore_sport
```
