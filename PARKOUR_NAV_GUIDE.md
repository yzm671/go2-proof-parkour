# Unitree Go2 EDU — Parkour-Aware & Gate-Aware 3D Autonomous Navigation (`feat/parkour-nav`)

This branch builds a **Parkour-Aware & PROOF Gate-Aware 3D Autonomous Navigation** stack on top of our verified 50 Hz PROOF low-level controller (`student_rssm_30deg_model_8000`) while keeping `main` untouched as the pure locomotion baseline.

---

## 1. Architecture Overview

- **Layer 1 — Real-Time Low-Level (`deploy/go2_proof_deploy.py --nav_udp`, 50 Hz, zero ROS2 dependencies)**:
  - Preserves the exact Sim2Real-verified PROOF ONNX loop & `MotorSafetyGuard`.
  - Adds non-blocking loopback UDP IPC (`127.0.0.1:15001` RX `cmd_vel`, `127.0.0.1:15002` TX live `gate_open` / `tilt` / `auto_mode` status) with a **`0.30 s` deadman watchdog**.
  - **4-Level Safety Priority MUX**:
    1. `L2 + B` / `Ctrl+C`: Instant passive damping E-stop.
    2. `B` (hold `0.1 s`): Smooth 2.0 s cosine `LIE_DOWN`.
    3. **Any joystick deflection (`> 0.08`) or `Y`**: Millisecond instant takeover back to `MANUAL`.
    4. **`A` (hold `0.2 s` while nav heartbeat is fresh)**: Engage `AUTO` mode.
- **Layer 2 — 3D LiDAR-Inertial SLAM (Jetson Orin NX, Phase 2)**:
  - Subscribes directly to raw `rt/utlidar/cloud` + `rt/utlidar/imu` via `Point-LIO` (`point_lio_unilidar`) so 3D odometry stays 100% alive after `ReleaseMode()` disables factory Sport odometry.
  - Exact Go2 URDF `radar_joint` extrinsic (`base -> radar`): `xyz = (0.28945, 0.0, -0.046825) m`, `rpy = (0.0, 2.8782, 0.0) rad`.
- **Layer 3 — Pure Python 3.8 / NumPy Autonomy Stack (`deploy/nav/`, 10–20 Hz)**:
  - `elevation_map.py`: `6 m × 6 m @ 5 cm` robot-centric rolling elevation grid + `16 m × 16 m @ 10 cm` global persistent grid with self-body masking, ceiling removal (`> z_base + 0.65 m`), and hollow table/overhang detection.
  - `traversability.py`: **4-Tier Parkour Costmap** (`conservative 22 cm` / `standard 36 cm` / `aggressive 42 cm`) + **PROOF Gate-Aware Switching** (when `gate_open == False`, all high steps `> 14 cm` dynamically flip to LETHAL + inflated so A* and MPPI reroute onto safe flat paths!).
  - `global_astar.py`: Weighted 8-connected A* on the `16 m × 16 m` persistent map (`< 5 ms`).
  - `mppi_planner.py`: Vectorized 5-point-footprint MPPI (`K = 256` rollouts × `T = 20` steps, **`2.6–3.6 ms` on CPU**) with step-face head-on alignment (`|Δyaw| ≤ 20°` Tier 2, `≤ 12°` Tier 3) and climb approach momentum rewards.
  - `ros2_nav_node.py`: ROS 2 (Foxy & Humble / Python 3.8) bridge connecting `Point-LIO` + RViz2/Foxglove `/goal_pose` to `go2_proof_deploy.py --nav_udp` and publishing `/nav/traversability_grid`, `/nav/global_path`, `/nav/mppi_path`.

---

## 2. Verified MuJoCo Sim2Sim Results (Calibrated Go2 Pose `z = 62 mm, pitch = 33.26°, roll = -0.96°`)

All tracks run 100% closed-loop with **simulated 10 Hz L1 3D LiDAR (`mj_multiRay`) + live 20 Hz calibrated 30° D435i EGL depth + `student_rssm_30deg_model_8000` + `MotorSafetyGuard`** (zero teleop, zero ground-truth heightmap cheating):

### 2.1 High-Platform Autonomous Climb Ceiling Sweep (`profile = aggressive`, goal ON TOP of platform)

| Platform Height | Reached Goal on Top | Time | Final `z` (`max z`) | Peak Tilt | Fell / Guard Trip | MPPI Latency |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `25 cm` | **PASS** | `8.2 s` | `0.57 m` (`0.62 m`) | `28.1°` | `False` / `None` | `3.2 ms` |
| `30 cm` | **PASS** | `8.0 s` | `0.62 m` (`0.66 m`) | `32.9°` | `False` / `None` | `2.6 ms` |
| `35 cm` | **PASS** | `9.6 s` | `0.66 m` (`0.71 m`) | `34.1°` | `False` / `None` | `2.6 ms` |
| `40 cm` | **PASS** | `9.1 s` | `0.72 m` (`0.77 m`) | `38.6°` | `False` / `None` | `2.7 ms` |
| **`42 cm`** | **PASS** | **`8.9 s`** | **`0.74 m` (`0.79 m`)** | **`39.2°`** | **`False` / `None`** | **`2.8 ms`** |
| `45 cm` (`> 42 cm` ceiling) | Safely rejected as wall | — | `0.37 m` (`0.38 m`) | `15.3°` | `False` / `None` | `2.2 ms` |

### 2.2 Four-Track Indoor Autonomous Parkour Suite (`4/4 PASS`)

| Benchmark Track | Behavior Verified | Reached | Time | Final Dist | Peak `z` | Peak Tilt | Fell / Guard | MPPI |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `indoor_wall_and_box` | Detour around `0.90 m` wall + climb over `20 cm` box shortcut | **PASS** | `8.8 s` | `0.30 m` | `0.57 m` | `23.2°` | `False` / `None` | `3.1 ms` |
| `indoor_high_platform (40 cm)` | Head-on align + sprint climb `40 cm` box & stop on top | **PASS** | `9.1 s` | `0.31 m` | `0.77 m` | `38.6°` | `False` / `None` | `3.4 ms` |
| `indoor_corridor_stairs` | 90° indoor corridor turn + 5-step ascending stairs (`70 cm`) | **PASS** | `9.4 s` | `0.33 m` | `1.05 m` | `33.3°` | `False` / `None` | `2.8 ms` |
| `indoor_gate_reroute` | D435i blackout at `1.2 s` -> live OOD reroute around `24 cm` box | **PASS** | `17.5 s` | `0.34 m` | `0.36 m` | `7.7°` | `False` / `None` | `3.6 ms` |

---

## 3. Hardware Bring-Up Commands (Jetson Orin NX, Python 3.8 / ARM64)

### Step 1 — Offline Self-Tests (Zero Hardware)
```bash
git fetch origin
git checkout feat/parkour-nav
python3 deploy/go2_proof_deploy.py --self_test     # 15/15 PASS
python3 deploy/nav/test_nav_offline.py              # 5/5 PASS
```

### Step 2 — Phase 0 Bench Test: Verify `AUTO <-> MANUAL` Takeover & `0.30 s` Watchdog (Flat Ground)
```bash
# Terminal 1 (Low-level 50 Hz PROOF + UDP bridge):
python3 deploy/go2_proof_deploy.py --iface <IFACE> --release_sport --nav_udp --max_vx 0.60

# Press Remote [Start] to stand up, then in Terminal 2:
python3 deploy/nav/fake_nav_sender.py --vx 0.30 --wz 0.0
```
- Hold **`A`** for `0.2 s` -> Go2 enters `AUTO` and walks gently at `0.30 m/s`.
- Nudge any joystick stick or press **`Y`** -> instant return to `MANUAL`.
- Press `Ctrl+C` in Terminal 2 while in `AUTO` -> Go2 smoothly brakes to `0` within `0.30 s`.

### Step 3 — Phase 2 Read-Only Jetson OS & L1 LiDAR Probe (Before Installing `Point-LIO`)
```bash
python3 deploy/nav/probe_jetson_l1.py --iface <IFACE> --seconds 5 --out /tmp/jetson_l1_probe.json
```
Share the printed JSON so we pick the exact `Point-LIO` (`point_lio_unilidar`) build path (native ROS 2 Foxy vs Docker ROS 2 Humble).

### Step 4 — Phase 3 Full Closed-Loop Autonomous Navigation (Once `Point-LIO` Is Publishing `/Odometry` & `/cloud_registered`)
```bash
# Terminal 1 (Low-level 50 Hz PROOF):
python3 deploy/go2_proof_deploy.py --iface <IFACE> --release_sport --nav_udp --max_vx 0.85

# Terminal 2 (High-level Parkour-Aware & Gate-Aware Autonomy; start with conservative -> standard -> aggressive):
python3 deploy/nav/ros2_nav_node.py --profile conservative
```
Click a goal in RViz2 / Foxglove (`/goal_pose`), hold **`A`** `0.2 s` to engage `AUTO`, and keep a thumb near the joystick / `L2+B` at all times.
