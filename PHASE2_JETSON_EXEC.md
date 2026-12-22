# Phase 2 机载 Jetson Orin NX 探测与 Phase 0 验证任务单（分支 `feat/parkour-nav`）

> **致在另一台电脑 / Go2 机载 Jetson Orin NX 上执行的助手（严格遵守以下规则）**：
> 1. **严禁修改 `main` 分支**，所有操作与结果提交均只在 **`feat/parkour-nav`** 分支上进行。
> 2. **严禁重写或修改 `deploy/go2_proof_deploy.py` 或 `deploy/nav/` 中的任何代码！** 若执行报错，直接如实把报错信息贴入第 5 节回填区即可。
> 3. **隐私脱敏**：回填到第 5 节并 push 到公开 GitHub 仓库前，**必须去除**所有 IP 地址、SSH 账号密码、主机名、个人绝对路径（如 `/home/<user>/...` 替换为 `<WORKSPACE>`）。
> 4. **安全底线**：任务 1–3 **严禁向电机发送任何力矩/运动指令**；任务 3 必须在**机器狗完全趴地静止**状态下执行；任务 4（可选）仅在操作者明确同意且现场有保护时才执行。

---

## 任务 1：在 Go2 机载 Jetson Orin NX 上拉取分支并跑离线自检（零硬件风险）

在 Go2 EDU 机载 **Jetson Orin NX** 的仓库目录执行：

```bash
git fetch origin
git checkout feat/parkour-nav
git pull origin feat/parkour-nav

python3 deploy/go2_proof_deploy.py --self_test
python3 deploy/nav/test_nav_offline.py
```

**需要记录到第 5.1 节**：
- 两条命令的完整输出（确认 `15/15 PASS` 和 `5/5 PASS`，以及 ARM64 Orin NX 上实测的 `map / astar / mppi` 毫秒耗时）。

---

## 任务 2：只读探测 Jetson Orin NX 环境与 Unitree L1 雷达（Sport 模式正常开启状态）

保持 Go2 处于正常上电状态（**不要**释放 Sport 模式，绝不发电机指令），将 `<IFACE>` 替换为机载板连接 Go2 主控的实际网卡名（通常为 `eth0`）：

```bash
python3 deploy/nav/probe_jetson_l1.py --iface <IFACE> --seconds 5
```

同时检查机载板上是否已有 ROS 2 环境或现成 SLAM 源码（只读命令）：

```bash
ls -la /opt/ros 2>/dev/null || echo "no /opt/ros"
find ~ -maxdepth 3 -iname "*lio*" -o -iname "*unilidar*" -o -iname "*slam*" 2>/dev/null | sed "s|$HOME|~|g"
```

**需要记录到第 5.2 节**：
- `probe_jetson_l1.py` 的完整 JSON 输出（脱敏处理，不含 IP）；
- `/opt/ros` 与已有 SLAM 目录检查结果。

---

## 任务 3（关键验证）：释放 Sport 模式后，验证 L1 原始点云与 IMU 是否持续出流

> **安全要求**：请先用原厂遥控器让 Go2 **完全趴地静止**！本步骤**不发送任何 `rt/lowcmd`**，仅切换模式并只读监听 5 秒，随后立即恢复原厂模式。

```bash
# 1. 释放原厂高阶 Sport/MCF 模式（狗必须在趴地静止状态！）
python3 -c "
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, '<IFACE>')
msc = MotionSwitcherClient(); msc.SetTimeout(5.0); msc.Init()
print('Before:', msc.CheckMode())
print('Release:', msc.ReleaseMode())
time.sleep(0.5)
print('After:', msc.CheckMode())
"

# 2. 在已释放 Sport 模式下，只读监听 L1 雷达 5 秒（核心检查 cloud_hz & imu_hz 是否仍 > 0！）
python3 deploy/nav/probe_jetson_l1.py --iface <IFACE> --seconds 5

# 3. 立刻恢复原厂模式（狗仍在趴地静止状态）
python3 deploy/go2_proof_deploy.py --iface <IFACE> --restore_sport
```

**需要记录到第 5.3 节**：
- `ReleaseMode()` 前后的状态与释放后 `probe_jetson_l1.py` 的 `utlidar` 字段（重点看 `cloud_hz`、`cloud_deskewed_hz`、`imu_hz`、`lowstate_hz`、`cloud_fields`）。

---

## 任务 4（可选，仅在现场操作者确认要做平地测试时执行）：Phase 0 地面 `AUTO ↔ MANUAL` 接管与看门狗验证

> 如果本次只做只读探测，直接跳过任务 4，在 5.4 节填 `SKIPPED` 即可。

如现场在空旷平地、有保护下进行验证：
1. 终端 1（狗趴地启动）：
   ```bash
   python3 deploy/go2_proof_deploy.py --iface <IFACE> --release_sport --nav_udp --max_vx 0.60
   ```
2. 按遥控器 **`Start`** 让狗平滑起立进入 `WALK (MAN)`；
3. 终端 2 启动极低速测试发包：
   ```bash
   python3 deploy/nav/fake_nav_sender.py --vx 0.30 --wz 0.0
   ```
4. 依次验证 3 项：
   - 长按遥控器 **`A`** `0.2 s` → 终端切换 `AUTO`，狗以 `0.30 m/s` 慢速前走；
   - 轻推摇杆或按 **`Y`** → 瞬间切回 `MAN`（人工接管）；
   - 再次长按 **`A`** 进 `AUTO` 后，在终端 2 按 `Ctrl+C` → 狗在 `0.30 s` 内平稳刹停站稳；
5. 单按 **`B`** 让狗平滑趴下退出，并记录自动生成的 `logs/go2_runs/<时间戳>/summary.json` 到第 5.4 节。

---

## 5. 实机执行结果回填（执行完毕后填写本节并 push 到 `feat/parkour-nav`）

> 填完后执行：
> ```bash
> git add PHASE2_JETSON_EXEC.md
> git commit -m "Record Jetson Orin NX Phase 2 environment & L1 LiDAR probe results"
> git push origin feat/parkour-nav
> ```

### 5.1 任务 1：Jetson Orin NX 离线自检结果
```text
(在此粘贴 deploy/go2_proof_deploy.py --self_test 与 deploy/nav/test_nav_offline.py 的输出)
```

### 5.2 任务 2：Sport 模式下 Jetson 环境与 L1 雷达只读探测
```json
{
  "todo": "在此粘贴 probe_jetson_l1.py 输出（脱敏）"
}
```
```text
(在此粘贴 /opt/ros 与已有 SLAM 目录检查输出)
```

### 5.3 任务 3：`ReleaseMode()` 释放 Sport 模式后的 L1 雷达出流验证
```json
{
  "todo": "在此粘贴释放 Sport 模式后的 probe_jetson_l1.py 输出的 utlidar 部分"
}
```

### 5.4 任务 4（可选）：Phase 0 `--nav_udp` 接管与看门狗实机结果
- 状态：`PENDING / PASS / SKIPPED`
- `AUTO` 切入 / 摇杆接管 / `0.30 s` 看门狗刹停现象与 `summary.json`：
```text
(选填)
```
