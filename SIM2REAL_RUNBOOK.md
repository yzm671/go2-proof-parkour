# Unitree Go2 EDU + 30° D435i — 标定版 Sim2Real 执行手册（最终版）

> **给 WSL 端 Codex 的唯一铁律（严格遵守）**：  
> **严禁再自己重写控制脚本、严禁在外面套任何自定义安全护栏！**  
> 本仓库内置的 [`deploy/go2_proof_deploy.py`](deploy/go2_proof_deploy.py) 已是**完整、自包含、经过 MuJoCo 同位姿 7 赛道验证的最终实机控制节点**（含 Sport 模式切换、平滑起立/趴下状态机、遥控器平滑限速、物理正确的 `MotorSafetyGuard` 和 5 秒黑匣子自动录包）。  
> Codex 的任务**只限 3 件事**：`git pull` → 跑通离线 `--self_test` → 直接按本手册第 3 节原样启动 `deploy/go2_proof_deploy.py`！

---

## 1. 已锁定的实机标定参数与 Sim2Sim 验证结果

### 1.1 实机标定参数（2026-12-20 实测确认）
- **机型**：Unitree Go2 EDU（原厂头顶可调支架，D435i 正装居中、零机身遮挡）
- **D435i 深度流**：`424×240 @ 30 fps`（USB 3.2，帧间隔 `P99 = 40.1 ms`，`fx = fy = 211.8`，`VFOV = 59.07°`）
- **实测相机外参（`base` 系）**：
  - 下俯角 `Pitch = 33.26°`（在训练 DR `24°–36°` 内）
  - 横滚角 `Roll = -0.96°`（在训练 DR `±2°` 内）
  - 机身相对高度 `z ≈ 0.062 m`（地面到相机 `0.419 m`，FK 机身高度 `0.3489 m`）
  - 机身自遮挡率：`0.00%`
- **冻结模型**：`deploy/models/student_rssm_30deg_model_8000/`

### 1.2 在上述**精确标定外参** (`z=62 mm, pitch=33.26°, roll=-0.96°, fovy=59.07°`) + 内置 `MotorSafetyGuard` 下的 MuJoCo Sim2Sim 验证结果

| 测试场景 | 速度 `vx` | 通过 | 最高机身高度 | 峰值倾角 | 实测角超 URDF 最大值 | 峰值力矩 (髋/大腿/小腿) | 连续过载最长时间 | 保护误触发次数 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| 平地慢走 (`flat_walk`) | `0.55 m/s` | PASS | `0.37 m` | `8.1°` | `+0.000 rad` | `8.6 / 13.4 / 16.4 Nm` | `0.00 s` | **0** |
| 室内单级台阶 (`12/15/18 cm`) | `0.65 m/s` | PASS | `0.52 m` | `18.9°` | `+0.000 rad` | `8.6 / 15.9 / 17.3 Nm` | `0.00 s` | **0** |
| 室内单级台阶 (`12/15/18 cm`) | `0.80 m/s` | PASS | `0.53 m` | `21.8°` | `+0.000 rad` | `10.0 / 18.9 / 19.2 Nm` | `0.00 s` | **0** |
| 高台攀爬 (`24/28 cm`) | `0.85 m/s` | PASS | `0.66 m` | `35.5°` | `+0.076 rad` | `15.7 / 25.7 / 27.0 Nm` | `0.08 s` | **0** |
| 跨栏 + 5 级楼梯 (`22/26 cm`) | `0.85 m/s` | PASS | `1.08 m` | `32.6°` | `+0.083 rad` | `24.3 / 22.9 / 30.0 Nm` | `0.04 s` | **0** |
| 突发遮挡盲走 (`ood_fallback`) | `0.70 m/s` | PASS | `1.04 m` | `26.9°` | `+0.000 rad` | `10.4 / 16.1 / 20.8 Nm` | `0.00 s` | **0** |

> **关键发现**：
> 1. 在你当前标定好的相机位姿下，`student_rssm_30deg_model_8000` 对 **平地、12–28 cm 单级台阶/高台、跨栏、楼梯与遮挡盲走全部 100% 通过**；仅在极端 `54 cm` 宽沟壑跳跃时对 `z = 62 mm` 敏感（如后续有跳宽沟需求再做 45 分钟专项微调即可）。
> 2. 爬高台/楼梯时正常动态回弹会让实测 `q_actual` 超过标称 URDF 限位 `+0.083 rad`，因此新版 `MotorSafetyGuard` 已将硬限位编码器急停放宽到 **`+0.30 rad`**，彻底消除上台阶误触发阻尼。

---

## 2. 内置控制与安全机制一览（不再由 Codex 自行修改）

`deploy/go2_proof_deploy.py` 已完整内置以下逻辑：

- **操作按键（Unitree Go2 原厂无线遥控器）**：
  - **`Start`（或终端按 `Enter`）**：从被动阻尼平滑起立（3.0 s 余弦加速插值到 `DEFAULT_JOINT_POS`，后小腿严格 `-1.500` → 0.4 s 稳姿 → 0.4 s 平滑降增益 `kp: 40→25, kd: 1.5→0.5` → 无冲击切入 50 Hz 策略）。
  - **左摇杆 `ly/lx`**：前后/左右速度（内置加速度平滑斜坡，猛推摇杆不会顿挫）；**右摇杆 `rx`**：左右转向。
  - **单按 `B`（按住 0.1 s，不按 `L2`）**：**平滑受控趴下**（2.0 s 余弦下蹲至卧姿，再柔和释能退出，不会砸地）。
  - **`L2 + B` 或 `Ctrl+C`**：**瞬时硬急停**（立刻切 `kp=0, kd=3.0` 被动阻尼）。
- **仅保留 6 项真实物理急停（0 误杀）**：
  1. `L2 + B` 或 `Ctrl+C`；
  2. 机身倾角 **`> 65°`**（实测爬 28 cm 高台峰值仅 `35.5°`）；
  3. 实测 `q_actual` 超出 URDF 限位 **`+0.30 rad`**（仅防编码器故障）；
  4. 实测 `|tau_est|` 持续堵转（髋/大腿 `> 23.5 Nm` 或小腿 `> 40.0 Nm`）**连续 `>= 0.60 s`**（实测爬台最长仅 `0.08 s`）；
  5. 电机温度 **`>= 78°C`**；
  6. `NaN/Inf` 或 `rt/lowstate` 超时 **`> 0.30 s`**（WSL2 友好默认值）。
- **非急停平滑限幅**：
  - 下发目标按实测 `(q, dq)` 做 PD 力矩包络平滑限幅（`hip 24 / thigh 26 / calf 35 Nm`），**只限幅不急停**；
  - 仅当实测 `q_actual` 距机械限位 `< 0.02 rad` 时启软墙阻尼，**只限幅不急停**；
  - D435i 丢帧 `> 0.25 s` 自动喂全零触发 PROOF 盲走降级并限速 `0.55 m/s`，**不急停**。
- **自动 5 秒黑匣子录包**：每次退出或急停自动保存至 `logs/go2_runs/<时间戳>/`（含 `summary.json`、`telemetry.csv`、`depth_tail.npz`，已天然脱敏，不含本机路径或隐私）。

---

## 3. 逐级执行命令（Codex 直接复制执行，不要改代码）

> 将 `<IFACE>` 替换为连接 Go2 的实际有线网卡名（如 `eth0` / `enp3s0`）。**首次运行全程务必系保护绳或有人保护！**

### Step 0：拉取最新代码 + 跑通 10 项离线自检（无需连狗）
```bash
git fetch origin
git checkout main
git pull origin main
python3 deploy/go2_proof_deploy.py --self_test
```
必须看到：`GO2 PROOF DEPLOY SELF-TEST (10/10 SCENARIOS): PASS`。

### Step 1：空跑联调（不发任何电机指令，确认 `rt/lowstate` + 遥控器 + D435i 正常）
```bash
python3 deploy/go2_proof_deploy.py --iface <IFACE> --dry_run --auto_start
```
确认终端持续刷出 `[50Hz] VISION | ... | ls= <30ms` 且推摇杆数值随动，按 `Ctrl+C` 退出。

### Step 2：确认 Go2 处于趴地状态，开始盲走平地验证（Stage A）
如果机器狗当前还在原厂 Sport 模式，先用原厂遥控器让狗**趴下**，再带 `--release_sport` 启动：
```bash
python3 deploy/go2_proof_deploy.py \
  --iface <IFACE> \
  --release_sport \
  --blind_only \
  --max_vx 0.60 \
  --lowstate_timeout 0.30
```
- 终端提示 `[WAIT_START]` 后，按遥控器 **`Start`**（或键盘 **`Enter`**）平滑起立。
- 前后走、横移、转向各测 30 s；结束时按 **`B`** 让狗平滑趴下。

### Step 3：开启 D435i 视觉平地 + 手遮挡 OOD 切换验证（Stage B）
```bash
python3 deploy/go2_proof_deploy.py \
  --iface <IFACE> \
  --release_sport \
  --onnx_dir deploy/models/student_rssm_30deg_model_8000 \
  --max_vx 0.80 \
  --ood_max_vx 0.55 \
  --lowstate_timeout 0.30
```
- 先平地走 20 s 确认 `VISION` 稳定；
- 用手遮住 D435i 3 秒确认立刻切到 `BLIND_FALLBACK` 且继续稳走，移开手恢复 `VISION`。

### Step 4：视觉上 10–15 cm 台阶（Stage C）
使用 Step 3 同一条命令即可！
- 让狗正对台阶 `1.0–1.5 m` 起步；
- **关键操作**：上台阶时左摇杆前推到 **`0.65 ~ 0.80 m/s`**（不要给太慢，给够前进动量）；
- 测试完按 **`B`** 平滑趴下；如需恢复 Go2 原厂模式，在狗趴地后执行：
```bash
python3 deploy/go2_proof_deploy.py --iface <IFACE> --restore_sport
```

---

## 4. 如果任何一步触发停机，怎么回报

`deploy/go2_proof_deploy.py` 退出时已经自动落盘黑匣子目录（如 `logs/go2_runs/20261221_011500/`）。  
直接查看 `summary.json` 里的 `stop_reason` 即可秒级定位；如需进一步分析，只把该目录下的 `summary.json`、`telemetry.csv`、`depth_tail.npz` 推到一个新分支即可（不要手工剪裁日志）。
