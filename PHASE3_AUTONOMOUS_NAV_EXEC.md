# Phase 3 实机闭环自主跑酷导航与门控感知动态重规划执行文档（Unitree Go2 EDU + D435i + Point-LIO + PROOF）

> **里程碑前置状态（已全部实机验收 PASS）**：
> - **Phase 0**（遥控四级 MUX `AUTO <-> MANUAL` + `300 ms` 看门狗 + 实机 UDP `gate_open` 广播）：**PASS**（`PHASE2_POINTLIO_EXEC.md` §10.3）
> - **Phase 1**（纯 NumPy 2.5D 高程图 + 四级跑酷/门控可通行性 + 全局 A* + 向量化 MPPI，ARM64 + MuJoCo `25–42 cm` 攀爬 5/5）：**PASS**
> - **Phase 2**（原生 Foxy `Point-LIO` 24 维 Input 模型 + 250 Hz 零加速度陀螺仪中继 + Go2 下巴正立外参共轭 + 抬头护雷达趴地 + `SlamHealthGuard`）：**正式结项 PASS**（§16.2：`d0 = 0.08 m`、4×90° 右转零振荡、`max_lowstate_age_ms = 7.9 ms`、趴下退出后 9 s 零冻结、`NO_ORPHAN_OK`、`CheckMode: mcf`）!
>
> **分支与安全红线**：
> - 所有代码仅位于 **`feat/parkour-nav`** 分支，**严禁修改 `main` 分支**。
> - **死人开关原则**：自主导航仅在**按住遥控器 `A` 键**时生效；**松开 `A` / 推任意摇杆 / 按 `Y`** 毫秒级切回人工控制，**按 `B`** 抬头平滑趴下，**按 `L2+B`** 瞬时阻尼急停！
> - **隐私脱敏红线**：本仓库公开，回填日志禁止出现内网/公网 IP、主机用户名、密码或本机隐私路径。

---

## 阶段总览（渐进式风险递增，上一阶段通过再进下一阶段）

| 阶段 | 核心目标 | 场地/障碍物 | 导航档位 | 关键验收指标 |
|---|---|---|---|---|
| **3.0** | 同步 Phase 3 工具 + **安装 D435i** + 5 s 深度视觉干跑自检 | 空旷平地，狗趴地不动 | `--dry_run` | D435i `30 Hz`、有效像素 `> 85%`、`gate_open = True`、自检全绿 |
| **3.1** | **平地端到端闭环自主导航**（`+1.2 m` 直线 Go-To-Goal + 人工接管验证） | 空旷平地（无障碍） | `conservative` | 按住 `A` 自主走到目标并平滑停稳（`dist <= 0.30 m`），`gate_open > 90%`，`max_lowstate_age_ms < 10 ms`，`Y` 瞬间接管 |
| **3.2** | **跑酷感知跨越 vs 墙体避障**（跨上 `15–20 cm` 稳固箱体/台阶） | 路径正中放 `15–20 cm` 稳固防滑箱体/台阶 | `conservative` → `standard` | A*/MPPI 规划正面垂直对准台阶，PROOF 自主攀爬越障到达目标，0 摔倒 / 0 侧撞 |
| **3.3** | **论文核心亮点：PROOF 门控感知（OOD 遮挡）动态重规划** | `18–25 cm` 高台 + 侧方绕行通道 | `standard` | 视觉正常时**直爬越障**；用手/纸板遮挡 D435i 触发 `gate_open=False` 后，系统瞬间将高台升为 `LETHAL` 并**自动盲走绕行**抵达目标！ |

---

## 3.0 阶段：安装 D435i + 同步 3 个文件 + 视觉干跑自检（零行走风险）

### 3.0.1 硬件安装核对
1. 将 **RealSense D435i** 装回 Go2 头顶宇树原厂支架，**保持与之前标定一致的下俯角约 `30°–33°`、水平居中、无视场近场遮挡**，使用 USB 3.0 线接入 Jetson Orin NX。
2. 确认 Go2 停在空旷平地，当前为原厂 `mcf` 模式。

### 3.0.2 在 WSL 上拉取最新 `feat/parkour-nav` 并拷贝 3 个更新文件到 Jetson（无需重编译）

```bash
# 在 WSL 电脑上执行
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
git log -n 2 --oneline

# 仅拷贝 3 个文件到 Jetson（复用已编译的 ~/cyclonedds010_ws 和 ~/pointlio_foxy_ws，不要重编译！）
scp deploy/nav/ros2_nav_node.py     <JETSON>:<JETSON_REPO>/deploy/nav/ros2_nav_node.py
scp deploy/nav/send_goal.py         <JETSON>:<JETSON_REPO>/deploy/nav/send_goal.py
scp deploy/slam/run_native_foxy.sh  <JETSON>:<JETSON_REPO>/deploy/slam/run_native_foxy.sh

# 机载离线自检（应全部 PASS 且零 RuntimeWarning）
ssh <JETSON> "cd <JETSON_REPO> && bash -n deploy/slam/run_native_foxy.sh && /usr/bin/python3 deploy/nav/send_goal.py --self_test && /usr/bin/python3 -W error::RuntimeWarning deploy/nav/ros2_nav_node.py --self_test"
```

### 3.0.3 机载 5 秒 D435i 深度相机与 PROOF 视觉门控干跑自检（不释放 `mcf`、不给电机发力！）

```bash
# 1. 快速确认 D435i USB 3.0 枚举与 424x240@30fps 深度流正常
ssh <JETSON> '<PROOF_VENV_PYTHON> -c "
import time, numpy as np, pyrealsense2 as rs
pipe = rs.pipeline(); cfg = rs.config()
cfg.enable_stream(rs.stream.depth, 424, 240, rs.format.z16, 30)
prof = pipe.start(cfg); scale = prof.get_device().first_depth_sensor().get_depth_scale()
t0 = time.monotonic(); cnt = 0; valids = []; mins = []
while time.monotonic() - t0 < 2.0:
    df = pipe.wait_for_frames(1000).get_depth_frame()
    if not df: continue
    arr = np.asanyarray(df.get_data(), dtype=np.float32) * scale
    ok = np.isfinite(arr) & (arr > 0.05) & (arr < 4.0)
    cnt += 1; valids.append(100.0 * np.mean(ok))
    if np.any(ok): mins.append(float(np.percentile(arr[ok], 5)))
pipe.stop()
print(f\"[D435i_OK] fps={cnt/(time.monotonic()-t0):.1f}Hz | valid={np.mean(valids):.1f}% | p5_dist={np.mean(mins):.2f}m\")
"'

# 2. 确认 PROOF 干跑模式下可正常开启视觉门控（dry_run 不动电机、不释放 mcf；约 3 秒后按 Ctrl+C 退出即可，或用 timeout）
ssh <JETSON> "cd <JETSON_REPO> && timeout -s INT 6 <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --dry_run --auto_start --nav_udp || true"
```
> **3.0 通过标准**：`D435i_OK` 输出 `fps >= 25 Hz`、`valid >= 80%`、`p5_dist >= 0.25 m`（无支架近场遮挡），且 `--dry_run` 打印 `VISION`（证明 `gate_open = True` 正常开启）！

---

## 3.1 阶段：【首次实机端到端闭环自主导航】空旷平地 `+1.2 m` 自主 Go-To-Goal（`conservative` 档）

**场地准备**：确保 Go2 正前方有至少 **`2.2 m × 1.5 m`** 空旷平地，两侧留安全余量，遥控器随时待命（松开 `A` 或按 `Y` 立刻切人工，按 `L2+B` 瞬时急停）。

1. **终端 1（Jetson，核 `0–1`）**启动带 D435i 视觉的 50 Hz PROOF 底层控制器（**去掉 `--blind_only`**，保留保守限速 `--max_vx 0.65`）：
   ```bash
   cd <JETSON_REPO>
   taskset -c 0,1 <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --max_vx 0.65
   ```
2. **终端 2（Jetson，核 `2–3`）**启动完整自主导航栈（24 维 Point-LIO + 高程图 + 四级可通行性 + A* + MPPI，`conservative` 档）：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh full_nav conservative 2>&1 | tee /tmp/phase3_s31_nav.log
   ```
   等连续出现 **3 行 `[NAV_IDLE]`**（确认 `odom_1s ≈ 15 Hz`, `age < 100 ms`）。
3. **起立并核对视觉门控**：
   - 遥控器按 **`START`** 让 Go2 站稳；
   - 观察终端 1 显示 **`VISION`**，终端 2 显示 **`gate=OPEN`**（若因狗头前有人短暂关闭，让人员退开 `> 1.0 m` 即自动恢复 `OPEN`）。
4. **终端 3（Jetson 或通过 SSH）发送前方 `+1.2 m` 相对目标点**：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh send_goal --rel_x 1.2 --rel_y 0.0
   ```
   此时终端 2 立即切换打印 **`[NAV] active=True gate=OPEN ... cmd=(+0.xx, +0.xx, +0.xx)`**（但因尚未按 `A`，Go2 仍稳稳原地等待！）。
5. **按住遥控器 `A` 键启动自主行走**：
   - **持续按住 `A`**：观察终端 1 打印 `[MUX] auto_engaged` 并切换 `AUTO VISION`，Go2 自主平滑向前行走 `1.2 m`，抵达目标 `<= 0.30 m` 范围内后终端 2 打印 **`[NAV] GOAL REACHED!`** 并置 `active=False`，Go2 自动平滑减速停稳！
   - **顺带验证人工瞬间接管**：再发一个 `--rel_x -1.0 --rel_y 0.0`（或侧向 `--rel_x 0.8 --rel_y 0.4`）目标，按住 `A` 行走半程后**直接按 `Y` 或拨动摇杆**，确认毫秒级切回 `manual_override`！
6. **收尾**：遥控器按 **`B`** 抬头平滑趴下退出终端 1 → 终端 2 按 **`Ctrl+C`** 并核查 `pgrep -af "pointlio_mapping|go2_imu_relay" || echo "NO_ORPHAN_OK"` → 执行 `--restore_sport` 恢复原厂 `mcf` 并复查 `CheckMode`。

> **3.1 通过标准**：
> - 自主抵达目标触发 `[NAV] GOAL REACHED!`（`dist <= 0.30 m`）并自动停稳；
> - `gate_open_pct > 85%`、`max_lowstate_age_ms < 10 ms`、`0` 次 `[SLAM_FAULT]`、`0` 次安全误触发、`stop_reason = controlled_lie_down`、`NO_ORPHAN_OK`。

---

## 3.2 阶段（可选，3.1 通过后即可做）：跑酷感知台阶跨越（`15–20 cm` 稳固箱体，`conservative` 档）

1. 在 Go2 正前方约 **`0.9–1.1 m`** 处放置一个**稳固防滑的 `15–20 cm` 高平顶台阶/木箱**（宽 `>= 0.7 m`、深 `>= 0.5 m`，确保踩踏不滑动、不倾翻；`conservative` 档支持最高 `22 cm`，若箱高 `23–30 cm` 则将终端 2 改为 `full_nav standard` 并将终端 1 `--max_vx` 提至 `0.80`）。
2. 启动终端 1（PROOF + D435i）与终端 2（`full_nav conservative`），按 `START` 起立静站 2 秒让 2.5D 高程图扫清台阶前沿（观察 `[NAV_IDLE]` 或 `[NAV]` 中 `cells(s=..., pk=...)` 出现非零跑酷台阶栅格！）。
3. 发送越过台阶后的目标点（如箱在 `+1.0 m` 处，发 `--rel_x 1.8 --rel_y 0.0`），**按住 `A` 键**：观察 A* 与 MPPI 规划正面垂直对准台阶并给足攀爬动量，PROOF 自主跨上并越过台阶抵达目标！

---

## 3.3 阶段（核心高光演示，3.2 通过后执行）：PROOF 门控感知（手遮 D435i）实时动态重规划！

1. 在 Go2 正前方 `1.0 m` 处放置 **`18–22 cm` 高台阶**（位于 `conservative` / `standard` 档的 `Tier 2` 视觉跑酷区，但高于盲走安全上限 `12–14 cm`），并在台阶左侧或右侧留出 **`>= 0.9 m` 宽平地绕行通道**。
2. 终端 1 启动 PROOF + D435i，终端 2 启动 `full_nav standard`（`--max_vx 0.75`），`START` 站稳后发送台阶后方 `+2.0 m` 目标点：
   - **对照 A（不遮挡，`gate=OPEN`）**：按住 `A`，验证 Go2 **直线攀爬越过台阶**；
   - **对照 B（实时手/纸板遮挡 D435i，`gate=CLOSED`）**：在 Go2 接近台阶前（或出发前）用手掌/纸板完全遮挡 D435i，终端 2 立即打印 `PROOF gate changed -> gate_open=False; triggering instant reroute!`，高台瞬间升格为 `LETHAL` 并膨胀，按住 `A` 观察 Go2 **自动切换盲走限速并平滑绕过箱体**安全抵达目标！

---

## 3.4 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

- **3.0 同步 3 文件 + D435i 安装与视觉干跑自检**：
  - 状态：`[ ] PASS / [ ] FAIL`
  - 自检与 D435i 输出摘要：
    ```text
    <粘贴 bash -n + send_goal 4/4 + ros2_nav_node 8/8 + D435i_OK + dry_run VISION 输出>
    ```
- **3.1 平地 `+1.2 m` 端到端闭环自主导航（`conservative`）**：
  - 状态：`[ ] PASS / [ ] SKIPPED / [ ] FAIL`
  - 核心指标：
    - `GOAL REACHED` 最终距离 `dist` / 用时 / 是否平滑停稳 / `Y` 人工接管验证
    - `summary.json`：`walk_elapsed_s` / `gate_open_pct` / `max_lowstate_age_ms` / `stop_reason` / 安全触发次数
    - `NO_ORPHAN_OK` & `CheckMode: mcf`
  - `summary.json` 与 `phase3_s31_nav.log` 关键采样（脱敏）：
    ```text
    <粘贴脱敏记录>
    ```
- **3.2 / 3.3 跑酷越障与门控遮挡动态重规划（若本次暂未执行标 `PENDING`）**：
  - 3.2 状态：`[ ] PASS / [ ] PENDING / [ ] FAIL`
  - 3.3 状态：`[ ] PASS / [ ] PENDING / [ ] FAIL`
  - 关键记录（脱敏）：
    ```text
    <粘贴脱敏记录或 PENDING 说明>
    ```

回填完成后执行：
```bash
git add PHASE3_AUTONOMOUS_NAV_EXEC.md
git commit -m "docs(nav): record Phase 3 D435i check and real-robot autonomous navigation results"
git push origin feat/parkour-nav
```
