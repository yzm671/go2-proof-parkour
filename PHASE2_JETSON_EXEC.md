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

在 WSL 检出 `feat/parkour-nav` 的 `a7fd1a2`，通过 SCP 将 `deploy/` 同步至 Jetson 独立工作目录。21 个文件的 SHA-256 校验全部一致。以下命令均在机载板执行，使用已有的 PROOF Python 虚拟环境。两项自检均返回 0。

`python3 deploy/go2_proof_deploy.py --self_test`

```text
GO2 PROOF DEPLOY SELF-TEST (15/15 SCENARIOS): PASS
```

`python3 deploy/nav/test_nav_offline.py`

```text
DEPLOY/NAV OFFLINE TESTS (5/5): PASS | map=13.36ms astar=8.85ms mppi=6.09ms | A* max|y|: VISION=0.05m (straight climb) vs BLIND=1.85m (safe detour)!
```

### 5.2 任务 2：Sport 模式下 Jetson 环境与 L1 雷达只读探测

机载网卡为 `eth10`。采样前查询原厂模式的结果如下。

```text
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

`python3 deploy/nav/probe_jetson_l1.py --iface eth10 --seconds 5`

```json
{
  "system": {
    "os_release": "PRETTY_NAME=\"Ubuntu 20.04.5 LTS\"",
    "l4t_jetpack": "# R35 (release), REVISION: 3.1, GCID: 32827747, BOARD: t186ref, EABI: aarch64, DATE: Sun Mar 19 15:19:21 UTC 2023",
    "arch": "aarch64",
    "python": "3.8.10",
    "cpu_count": 4,
    "disk_root": "/dev/nvme0n1p1  469G   26G  424G   6% /",
    "mem": "Mem:           15Gi       869Mi        13Gi        12Mi       641Mi        13Gi",
    "ros2_opt_distros": [
      "foxy",
      "noetic"
    ],
    "colcon": "yes",
    "docker": "Docker version 24.0.5, build 24.0.5-0ubuntu1~20.04.1",
    "nvidia_docker": "yes",
    "cmake": "cmake version 3.16.3",
    "gpp": "g++ (Ubuntu 9.4.0-1ubuntu1~20.04.2) 9.4.0",
    "py_numpy": "1.24.4",
    "py_onnxruntime": "1.18.1",
    "py_cv2": "4.10.0",
    "py_pyrealsense2": "installed",
    "py_unitree_sdk2py": "installed",
    "py_rclpy": "missing",
    "py_torch": "missing"
  },
  "utlidar": {
    "duration_s": 5.0,
    "cloud_msgs": 0,
    "cloud_deskewed_msgs": 0,
    "imu_msgs": 0,
    "lowstate_msgs": 0,
    "last_cloud_points": 0,
    "cloud_frame_id": "",
    "cloud_point_step": 0,
    "cloud_fields": [],
    "imu_frame_id": "",
    "error": "unitree_sdk2py_import_failed: cannot import name 'Imu_' from 'unitree_sdk2py.idl.sensor_msgs.msg.dds_' (<WORKSPACE>/.venv/lib/python3.8/site-packages/unitree_sdk2py/idl/sensor_msgs/msg/dds_/__init__.py)"
  }
}
```

**未取得话题频率。** 探针进程返回 0，但机载虚拟环境中的 `unitree_sdk2py` 1.0.1 未提供探针需要的 `Imu_`。导入失败发生在创建订阅之前。两次输出中的 `duration_s` 均为请求时长，计数 0 是初始值，不能据此判断雷达或机身状态停流。

以下依次为 `/opt/ros` 列表和任务 2 指定的主目录搜索结果。可见 Foxy 与 Noetic 目录，以及 49 个 `lio_sam_ros2` 和 14 个 `UnitreeSlam` 历史日志文件。本次搜索未列出对应源码目录。日志文件名无法证明当前可运行 SLAM。Docker 输出只反映客户端版本，Python 模块结果只适用于本次探针环境。

```text
total 16
drwxr-xr-x  4 <OWNER> <GROUP> 4096 Nov  6  2023 .
drwxr-xr-x  6 <OWNER> <GROUP> 4096 Feb 21  2024 ..
drwxr-xr-x 10 <OWNER> <GROUP> 4096 Aug 24 15:42 foxy
drwxr-xr-x  7 <OWNER> <GROUP> 4096 Sep  1  2023 noetic
~/.ros/log/lio_sam_ros2_imageProjection_13349_1699348410466.log
~/.ros/log/lio_sam_ros2_lidar_checkout_21823_1699348525845.log
~/.ros/log/lio_sam_ros2_imuPreintegration_13020_1699348294232.log
~/.ros/log/lio_sam_ros2_imageProjection_10382_1699347975811.log
~/.ros/log/lio_sam_ros2_mapOptmization_10848_1699348198125.log
~/.ros/log/UnitreeSlam_21611_1699348476182.log
~/.ros/log/UnitreeSlam_4394_12782444.log
~/.ros/log/lio_sam_ros2_featureExtraction_4427_1699347679380.log
~/.ros/log/lio_sam_ros2_imageProjection_10153_1699347969849.log
~/.ros/log/lio_sam_ros2_lidar_checkout_13343_1699348410451.log
~/.ros/log/lio_sam_ros2_featureExtraction_13351_1699348410541.log
~/.ros/log/lio_sam_ros2_mapOptmization_16758_1699348433072.log
~/.ros/log/UnitreeSlam_10273_1699347960510.log
~/.ros/log/lio_sam_ros2_lidar_checkout_13016_1699348294213.log
~/.ros/log/UnitreeSlam_2801_20032515.log
~/.ros/log/UnitreeSlam_12662_1699348141407.log
~/.ros/log/lio_sam_ros2_featureExtraction_10155_1699347969986.log
~/.ros/log/lio_sam_ros2_imuPreintegration_4423_1699347679333.log
~/.ros/log/lio_sam_ros2_featureExtraction_10830_1699348198048.log
~/.ros/log/UnitreeSlam_3265_5800896.log
~/.ros/log/lio_sam_ros2_imuPreintegration_16728_1699348432612.log
~/.ros/log/lio_sam_ros2_imageProjection_4425_1699347679215.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_10824_1699348197886.log
~/.ros/log/UnitreeSlam_4107_1699347628315.log
~/.ros/log/lio_sam_ros2_IniPoseFromText_13325_1699348408393.log
~/.ros/log/lio_sam_ros2_mapOptmization_10410_1699347976023.log
~/.ros/log/lio_sam_ros2_lidar_checkout_4419_1699347679217.log
~/.ros/log/lio_sam_ros2_imuPreintegration_10151_1699347969957.log
~/.ros/log/lio_sam_ros2_imuPreintegration_10826_1699348197888.log
~/.ros/log/lio_sam_ros2_featureExtraction_13024_1699348294364.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_13018_1699348294200.log
~/.ros/log/UnitreeSlam_4693_19420771.log
~/.ros/log/lio_sam_ros2_mapOptmization_21865_1699348526089.log
~/.ros/log/lio_sam_ros2_mapOptmization_13026_1699348294515.log
~/.ros/log/lio_sam_ros2_lidar_checkout_10376_1699347975770.log
~/.ros/log/lio_sam_ros2_featureExtraction_10407_1699347975971.log
~/.ros/log/lio_sam_ros2_imageProjection_21829_1699348525845.log
~/.ros/log/UnitreeSlam_16617_1699348409849.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_16726_1699348432609.log
~/.ros/log/lio_sam_ros2_imageProjection_10828_1699348198018.log
~/.ros/log/lio_sam_ros2_featureExtraction_21838_1699348526090.log
~/.ros/log/lio_sam_ros2_imuPreintegration_21827_1699348525845.log
~/.ros/log/lio_sam_ros2_lidar_checkout_10822_1699348197910.log
~/.ros/log/lio_sam_ros2_lidar_checkout_10147_1699347969849.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_10149_1699347969848.log
~/.ros/log/lio_sam_ros2_imageProjection_16730_1699348432760.log
~/.ros/log/lio_sam_ros2_mapOptmization_4429_1699347679710.log
~/.ros/log/UnitreeSlam_4115_1699347700739.log
~/.ros/log/lio_sam_ros2_featureExtraction_16755_1699348432787.log
~/.ros/log/lio_sam_ros2_globalLocalize_13353_1699348410972.log
~/.ros/log/UnitreeSlam_9966_1699347922627.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_10378_1699347975765.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_4421_1699347679221.log
~/.ros/log/lio_sam_ros2_imuPreintegration_10380_1699347975768.log
~/.ros/log/lio_sam_ros2_lidar_checkout_16724_1699348432613.log
~/.ros/log/lio_sam_ros2_dogOdomForReloc_13345_1699348410426.log
~/.ros/log/lio_sam_ros2_imuPreintegration_13347_1699348410473.log
~/.ros/log/UnitreeSlam_10692_1699348162530.log
~/.ros/log/lio_sam_ros2_imageProjection_13022_1699348294226.log
~/.ros/log/lio_sam_ros2_mapOptmization_10160_1699347970245.log
~/.ros/log/UnitreeSlam_3329_5818904.log
~/.ros/log/UnitreeSlam_10291_1699347837657.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_21825_1699348525839.log
```

### 5.3 任务 3：`ReleaseMode()` 释放 Sport 模式后的 L1 雷达出流验证

现场确认 Go2 完全趴地静止后执行。以下为模式释放的原始返回值。

```text
Before: (0, {'form': '0', 'name': 'mcf'})
Release: (0, None)
After: (0, {'form': '0', 'name': ''})
```

释放后执行相同的 5 秒探针。以下为 `utlidar` 原始字段。

```json
{
  "duration_s": 5.0,
  "cloud_msgs": 0,
  "cloud_deskewed_msgs": 0,
  "imu_msgs": 0,
  "lowstate_msgs": 0,
  "last_cloud_points": 0,
  "cloud_frame_id": "",
  "cloud_point_step": 0,
  "cloud_fields": [],
  "imu_frame_id": "",
  "error": "unitree_sdk2py_import_failed: cannot import name 'Imu_' from 'unitree_sdk2py.idl.sensor_msgs.msg.dds_' (<WORKSPACE>/.venv/lib/python3.8/site-packages/unitree_sdk2py/idl/sensor_msgs/msg/dds_/__init__.py)"
}
```

同样在导入 `Imu_` 时退出，未生成 `cloud_hz`、`cloud_deskewed_hz`、`imu_hz` 和 `lowstate_hz`。无法判定释放原厂模式后 L1 是否持续出流。

探针退出后立即执行 `python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport`，随后调用 `CheckMode()` 核验。

```text
[MSC] Current mode: code=0, result={'form': '0', 'name': ''}
[MSC] SelectMode('normal') -> code=7002
[MSC] SelectMode('mcf') -> code=7002
CheckMode: (0, {'form': '0', 'name': ''})
```

原版恢复命令两次选择模式均返回 7002。经现场授权，再次查询确认模式仍为空后，用官方 SDK 单独调用一次 `SelectMode('mcf')`。随后两次查询均确认已恢复 `mcf`。任务 1–3 全程未发布 `rt/lowcmd`。

```text
CheckMode: (0, {'form': '0', 'name': ''})
SelectMode('mcf'): (0, None)
CheckMode: (0, {'form': '0', 'name': 'mcf'})
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

### 5.4 任务 4（可选）：Phase 0 `--nav_udp` 接管与看门狗实机结果

- 状态：`SKIPPED`

### 5.5 机载复测（`00c2dc3`）

**释放 `mcf` 后仍能收到 L1 原始点云。** 两次探针报告的原始点云频率均为 15.6 Hz。释放后的 5 秒采样窗口内未收到去畸变点云。雷达 IMU 频率未测得。新版 `--restore_sport` 一次恢复成功。

| 数据源 | 原厂 `mcf`（A） | 释放后（B） |
|---|---:|---:|
| SDK2 原始点云 | 15.6 Hz | 15.6 Hz |
| SDK2 去畸变点云 | 15.4 Hz | 0.0 Hz |
| SDK2 机身状态 | 499.6 Hz | 500.4 Hz |
| L1 IMU | 未测得 | 未测得 |

表中采用探针输出的 `*_hz` 字段。两次 JSON 中的部分消息累计数与频率乘以 5 秒的结果不一致，原始字段均保留。两次点云的每点长度均为 32 字节，字段为 `x`、`y`、`z`、`intensity`、`ring`、`time`。

两次 SDK2 探针均因缺少 `Imu_` 跳过了 `rt/utlidar/imu` 订阅，`imu_hz: 0.0` 不能用于判断有无出流。Foxy 探针两次都返回 `N/A (CalledProcessError)`，未给出 IMU 或点云频率。机身状态频率无法代替 L1 IMU 频率。

#### 任务 1 机载自检

在 WSL 拉取 `feat/parkour-nav` 后，以 SCP 将 `00c2dc3` 的 `deploy/` 复制到独立工作目录。21 个文件的 SHA-256 在机载测试前后均与 WSL 一致。两项测试使用机载 PROOF 虚拟环境，退出码均为 0。

`python3 deploy/go2_proof_deploy.py --self_test`

```text
GO2 PROOF DEPLOY SELF-TEST (15/15 SCENARIOS): PASS
```

`python3 deploy/nav/test_nav_offline.py`

```text
DEPLOY/NAV OFFLINE TESTS (5/5): PASS | map=13.36ms astar=8.78ms mppi=5.76ms | A* max|y|: VISION=0.05m (straight climb) vs BLIND=1.85m (safe detour)!
```

#### 任务 2 原厂模式采样（与补测 A 共用）

首次请求因电脑端 USB 网卡断开而中断，没有收到探针输出。恢复直连后重新核对文件和模式，再执行以下探测。采样前后 `CheckMode()` 结果一致。

```text
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

`python3 deploy/nav/probe_jetson_l1.py --iface eth10 --seconds 5`

```json
{
  "system": {
    "os_release": "PRETTY_NAME=\"Ubuntu 20.04.5 LTS\"",
    "l4t_jetpack": "# R35 (release), REVISION: 3.1, GCID: 32827747, BOARD: t186ref, EABI: aarch64, DATE: Sun Mar 19 15:19:21 UTC 2023",
    "arch": "aarch64",
    "python": "3.8.10",
    "cpu_count": 4,
    "disk_root": "/dev/nvme0n1p1  469G   26G  424G   6% /",
    "mem": "Mem:           15Gi       887Mi        13Gi        20Mi       639Mi        13Gi",
    "ros2_opt_distros": [
      "foxy",
      "noetic"
    ],
    "colcon": "yes",
    "docker": "Docker version 24.0.5, build 24.0.5-0ubuntu1~20.04.1",
    "nvidia_docker": "yes",
    "cmake": "cmake version 3.16.3",
    "gpp": "g++ (Ubuntu 9.4.0-1ubuntu1~20.04.2) 9.4.0",
    "py_numpy": "1.24.4",
    "py_onnxruntime": "1.18.1",
    "py_cv2": "4.10.0",
    "py_pyrealsense2": "installed",
    "py_unitree_sdk2py": "installed",
    "py_rclpy": "missing",
    "py_torch": "missing"
  },
  "utlidar_sdk2": {
    "duration_s": 5.0,
    "available_sensor_idls": [
      "PointCloud2_",
      "PointField_"
    ],
    "subscribed_topics": [
      "rt/utlidar/cloud",
      "rt/utlidar/cloud_deskewed",
      "rt/lowstate"
    ],
    "skipped_topics": {
      "rt/utlidar/imu": "Imu_ not in unitree_sdk2py.idl.sensor_msgs.msg.dds_ (use ROS2 Foxy probe)"
    },
    "cloud_msgs": 132,
    "cloud_deskewed_msgs": 131,
    "imu_msgs": 0,
    "lowstate_msgs": 4246,
    "last_cloud_points": 4138,
    "cloud_frame_id": "utlidar_lidar",
    "cloud_point_step": 32,
    "cloud_fields": [
      {
        "name": "x",
        "offset": 0,
        "datatype": 7
      },
      {
        "name": "y",
        "offset": 4,
        "datatype": 7
      },
      {
        "name": "z",
        "offset": 8,
        "datatype": 7
      },
      {
        "name": "intensity",
        "offset": 16,
        "datatype": 7
      },
      {
        "name": "ring",
        "offset": 20,
        "datatype": 4
      },
      {
        "name": "time",
        "offset": 24,
        "datatype": 7
      }
    ],
    "imu_frame_id": "",
    "error": null,
    "cloud_hz": 15.6,
    "cloud_deskewed_hz": 15.4,
    "imu_hz": 0.0,
    "lowstate_hz": 499.6
  },
  "utlidar_ros2_foxy": {
    "ros2_available": true,
    "utlidar_topics": [],
    "utlidar_imu_hz": "N/A",
    "utlidar_cloud_hz": "N/A",
    "ros2_hz_raw": "N/A (CalledProcessError)"
  }
}
```

重新执行 `/opt/ros` 列表及主目录搜索后，脱敏输出与第 5.2 节逐行一致，完整清单见该节。搜索命中了 49 个 `lio_sam_ros2` 和 14 个 `UnitreeSlam` 历史日志文件。

#### 任务 3 释放后采样（与补测 B 共用）

现场确认 Go2 完全趴地静止后，仅调用一次 `ReleaseMode()`。以下为释放前后的返回值和探针的两个雷达结果对象。

```text
Before: (0, {'form': '0', 'name': 'mcf'})
Release: (0, None)
After: (0, {'form': '0', 'name': ''})
```

```json
{
  "utlidar_sdk2": {
    "duration_s": 5.0,
    "available_sensor_idls": [
      "PointCloud2_",
      "PointField_"
    ],
    "subscribed_topics": [
      "rt/utlidar/cloud",
      "rt/utlidar/cloud_deskewed",
      "rt/lowstate"
    ],
    "skipped_topics": {
      "rt/utlidar/imu": "Imu_ not in unitree_sdk2py.idl.sensor_msgs.msg.dds_ (use ROS2 Foxy probe)"
    },
    "cloud_msgs": 124,
    "cloud_deskewed_msgs": 0,
    "imu_msgs": 0,
    "lowstate_msgs": 3986,
    "last_cloud_points": 3884,
    "cloud_frame_id": "utlidar_lidar",
    "cloud_point_step": 32,
    "cloud_fields": [
      {
        "name": "x",
        "offset": 0,
        "datatype": 7
      },
      {
        "name": "y",
        "offset": 4,
        "datatype": 7
      },
      {
        "name": "z",
        "offset": 8,
        "datatype": 7
      },
      {
        "name": "intensity",
        "offset": 16,
        "datatype": 7
      },
      {
        "name": "ring",
        "offset": 20,
        "datatype": 4
      },
      {
        "name": "time",
        "offset": 24,
        "datatype": 7
      }
    ],
    "imu_frame_id": "",
    "error": null,
    "cloud_hz": 15.6,
    "cloud_deskewed_hz": 0.0,
    "imu_hz": 0.0,
    "lowstate_hz": 500.4
  },
  "utlidar_ros2_foxy": {
    "ros2_available": true,
    "utlidar_topics": [],
    "utlidar_imu_hz": "N/A",
    "utlidar_cloud_hz": "N/A",
    "ros2_hz_raw": "N/A (CalledProcessError)"
  }
}
```

探针退出后立即执行 `python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport`。最后一行来自恢复命令结束后的独立 `CheckMode()` 查询。

```text
[MSC] Current mode: code=0, result={'form': '0', 'name': ''}
[MSC] SelectMode('mcf') -> code=0
[MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

#### 任务 4

`SKIPPED`。本轮未启动运动策略，未发布 `rt/lowcmd`。

### 5.6 机载复测（`4f07d92`）

**释放 `mcf` 前后，探针报告的 L1 原始点云频率均为 15.4 Hz。** 释放后的 5 秒窗口内没有收到去畸变点云。原厂模式已一次恢复，并通过独立查询核验。

| 话题 | 原厂 `mcf` | 释放后 |
|---|---:|---:|
| L1 原始点云 | 15.4 Hz | 15.4 Hz |
| L1 去畸变点云 | 15.2 Hz | 0.0 Hz |
| 机身状态 | 499.0 Hz | 500.2 Hz |
| L1 IMU | 未测得 | 未测得 |

表格使用 SDK2 探针的 `*_hz` 原值。部分消息累计数与频率乘以 5 秒的结果不一致，下方保留原始计数与频率。两次采样中，SDK2 都因缺少 `Imu_` 跳过了雷达 IMU 订阅，Foxy 测频子进程都返回 `N/A (CalledProcessError)`。据此无法判断雷达 IMU 是否持续出流。

#### 任务 1 机载自检

WSL 通过 SCP 将这一版本的 `deploy/` 同步到 Jetson 的独立工作目录。26 个文件在测试前后均通过 SHA-256 校验。两项自检在机载 PROOF 虚拟环境中执行，退出码均为 0。

`python3 deploy/go2_proof_deploy.py --self_test`

```text
GO2 PROOF DEPLOY SELF-TEST (15/15 SCENARIOS): PASS
```

`python3 deploy/nav/test_nav_offline.py`

```text
DEPLOY/NAV OFFLINE TESTS (5/5): PASS | map=13.41ms astar=8.68ms mppi=5.43ms | A* max|y|: VISION=0.05m (straight climb) vs BLIND=1.85m (safe detour)!
```

#### 任务 2 原厂模式采样

机载网卡为 `eth10`。采样前后模式查询结果一致。

```text
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

`python3 deploy/nav/probe_jetson_l1.py --iface eth10 --seconds 5`

<details>
<summary>原厂模式下的完整探针输出</summary>

```json
{
  "system": {
    "os_release": "PRETTY_NAME=\"Ubuntu 20.04.5 LTS\"",
    "l4t_jetpack": "# R35 (release), REVISION: 3.1, GCID: 32827747, BOARD: t186ref, EABI: aarch64, DATE: Sun Mar 19 15:19:21 UTC 2023",
    "arch": "aarch64",
    "python": "3.8.10",
    "cpu_count": 4,
    "disk_root": "/dev/nvme0n1p1  469G   26G  424G   6% /",
    "mem": "Mem:           15Gi       902Mi        13Gi        20Mi       819Mi        13Gi",
    "ros2_opt_distros": [
      "foxy",
      "noetic"
    ],
    "colcon": "yes",
    "docker": "Docker version 24.0.5, build 24.0.5-0ubuntu1~20.04.1",
    "nvidia_docker": "yes",
    "cmake": "cmake version 3.16.3",
    "gpp": "g++ (Ubuntu 9.4.0-1ubuntu1~20.04.2) 9.4.0",
    "py_numpy": "1.24.4",
    "py_onnxruntime": "1.18.1",
    "py_cv2": "4.10.0",
    "py_pyrealsense2": "installed",
    "py_unitree_sdk2py": "installed",
    "py_rclpy": "missing",
    "py_torch": "missing"
  },
  "utlidar_sdk2": {
    "duration_s": 5.0,
    "available_sensor_idls": [
      "PointCloud2_",
      "PointField_"
    ],
    "subscribed_topics": [
      "rt/utlidar/cloud",
      "rt/utlidar/cloud_deskewed",
      "rt/lowstate"
    ],
    "skipped_topics": {
      "rt/utlidar/imu": "Imu_ not in unitree_sdk2py.idl.sensor_msgs.msg.dds_ (use ROS2 Foxy probe)"
    },
    "cloud_msgs": 123,
    "cloud_deskewed_msgs": 123,
    "imu_msgs": 0,
    "lowstate_msgs": 4003,
    "last_cloud_points": 3636,
    "cloud_frame_id": "utlidar_lidar",
    "cloud_point_step": 32,
    "cloud_fields": [
      {
        "name": "x",
        "offset": 0,
        "datatype": 7
      },
      {
        "name": "y",
        "offset": 4,
        "datatype": 7
      },
      {
        "name": "z",
        "offset": 8,
        "datatype": 7
      },
      {
        "name": "intensity",
        "offset": 16,
        "datatype": 7
      },
      {
        "name": "ring",
        "offset": 20,
        "datatype": 4
      },
      {
        "name": "time",
        "offset": 24,
        "datatype": 7
      }
    ],
    "imu_frame_id": "",
    "error": null,
    "cloud_hz": 15.4,
    "cloud_deskewed_hz": 15.2,
    "imu_hz": 0.0,
    "lowstate_hz": 499.0
  },
  "utlidar_ros2_foxy": {
    "ros2_available": true,
    "utlidar_topics": [],
    "utlidar_imu_hz": "N/A",
    "utlidar_cloud_hz": "N/A",
    "ros2_hz_raw": "N/A (CalledProcessError)"
  }
}
```

</details>

主目录搜索比第 5.2 节多出 `<WORKSPACE>/deploy/slam`，该目录来自本次 SCP 同步。其余 68 行脱敏结果与第 5.2 节一致。本轮未安装或启动 Point-LIO。

<details>
<summary>ROS 目录与主目录搜索的完整输出</summary>

```text
total 16
drwxr-xr-x  4 <OWNER> <GROUP> 4096 Nov  6  2023 .
drwxr-xr-x  6 <OWNER> <GROUP> 4096 Feb 21  2024 ..
drwxr-xr-x 10 <OWNER> <GROUP> 4096 Aug 24 15:42 foxy
drwxr-xr-x  7 <OWNER> <GROUP> 4096 Sep  1  2023 noetic
<WORKSPACE>/deploy/slam
~/.ros/log/lio_sam_ros2_imageProjection_13349_1699348410466.log
~/.ros/log/lio_sam_ros2_lidar_checkout_21823_1699348525845.log
~/.ros/log/lio_sam_ros2_imuPreintegration_13020_1699348294232.log
~/.ros/log/lio_sam_ros2_imageProjection_10382_1699347975811.log
~/.ros/log/lio_sam_ros2_mapOptmization_10848_1699348198125.log
~/.ros/log/UnitreeSlam_21611_1699348476182.log
~/.ros/log/UnitreeSlam_4394_12782444.log
~/.ros/log/lio_sam_ros2_featureExtraction_4427_1699347679380.log
~/.ros/log/lio_sam_ros2_imageProjection_10153_1699347969849.log
~/.ros/log/lio_sam_ros2_lidar_checkout_13343_1699348410451.log
~/.ros/log/lio_sam_ros2_featureExtraction_13351_1699348410541.log
~/.ros/log/lio_sam_ros2_mapOptmization_16758_1699348433072.log
~/.ros/log/UnitreeSlam_10273_1699347960510.log
~/.ros/log/lio_sam_ros2_lidar_checkout_13016_1699348294213.log
~/.ros/log/UnitreeSlam_2801_20032515.log
~/.ros/log/UnitreeSlam_12662_1699348141407.log
~/.ros/log/lio_sam_ros2_featureExtraction_10155_1699347969986.log
~/.ros/log/lio_sam_ros2_imuPreintegration_4423_1699347679333.log
~/.ros/log/lio_sam_ros2_featureExtraction_10830_1699348198048.log
~/.ros/log/UnitreeSlam_3265_5800896.log
~/.ros/log/lio_sam_ros2_imuPreintegration_16728_1699348432612.log
~/.ros/log/lio_sam_ros2_imageProjection_4425_1699347679215.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_10824_1699348197886.log
~/.ros/log/UnitreeSlam_4107_1699347628315.log
~/.ros/log/lio_sam_ros2_IniPoseFromText_13325_1699348408393.log
~/.ros/log/lio_sam_ros2_mapOptmization_10410_1699347976023.log
~/.ros/log/lio_sam_ros2_lidar_checkout_4419_1699347679217.log
~/.ros/log/lio_sam_ros2_imuPreintegration_10151_1699347969957.log
~/.ros/log/lio_sam_ros2_imuPreintegration_10826_1699348197888.log
~/.ros/log/lio_sam_ros2_featureExtraction_13024_1699348294364.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_13018_1699348294200.log
~/.ros/log/UnitreeSlam_4693_19420771.log
~/.ros/log/lio_sam_ros2_mapOptmization_21865_1699348526089.log
~/.ros/log/lio_sam_ros2_mapOptmization_13026_1699348294515.log
~/.ros/log/lio_sam_ros2_lidar_checkout_10376_1699347975770.log
~/.ros/log/lio_sam_ros2_featureExtraction_10407_1699347975971.log
~/.ros/log/lio_sam_ros2_imageProjection_21829_1699348525845.log
~/.ros/log/UnitreeSlam_16617_1699348409849.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_16726_1699348432609.log
~/.ros/log/lio_sam_ros2_imageProjection_10828_1699348198018.log
~/.ros/log/lio_sam_ros2_featureExtraction_21838_1699348526090.log
~/.ros/log/lio_sam_ros2_imuPreintegration_21827_1699348525845.log
~/.ros/log/lio_sam_ros2_lidar_checkout_10822_1699348197910.log
~/.ros/log/lio_sam_ros2_lidar_checkout_10147_1699347969849.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_10149_1699347969848.log
~/.ros/log/lio_sam_ros2_imageProjection_16730_1699348432760.log
~/.ros/log/lio_sam_ros2_mapOptmization_4429_1699347679710.log
~/.ros/log/UnitreeSlam_4115_1699347700739.log
~/.ros/log/lio_sam_ros2_featureExtraction_16755_1699348432787.log
~/.ros/log/lio_sam_ros2_globalLocalize_13353_1699348410972.log
~/.ros/log/UnitreeSlam_9966_1699347922627.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_10378_1699347975765.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_4421_1699347679221.log
~/.ros/log/lio_sam_ros2_imuPreintegration_10380_1699347975768.log
~/.ros/log/lio_sam_ros2_lidar_checkout_16724_1699348432613.log
~/.ros/log/lio_sam_ros2_dogOdomForReloc_13345_1699348410426.log
~/.ros/log/lio_sam_ros2_imuPreintegration_13347_1699348410473.log
~/.ros/log/UnitreeSlam_10692_1699348162530.log
~/.ros/log/lio_sam_ros2_imageProjection_13022_1699348294226.log
~/.ros/log/lio_sam_ros2_mapOptmization_10160_1699347970245.log
~/.ros/log/UnitreeSlam_3329_5818904.log
~/.ros/log/UnitreeSlam_10291_1699347837657.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_21825_1699348525839.log
```

</details>

#### 任务 3 释放后采样与恢复

现场确认 Go2 完全趴地静止后，执行一次 `ReleaseMode()` 并运行同一探针。

```text
Before: (0, {'form': '0', 'name': 'mcf'})
Release: (0, None)
After: (0, {'form': '0', 'name': ''})
```

<details>
<summary>释放后的 SDK2 和 ROS 2 Foxy 输出</summary>

```json
{
  "utlidar_sdk2": {
    "duration_s": 5.0,
    "available_sensor_idls": [
      "PointCloud2_",
      "PointField_"
    ],
    "subscribed_topics": [
      "rt/utlidar/cloud",
      "rt/utlidar/cloud_deskewed",
      "rt/lowstate"
    ],
    "skipped_topics": {
      "rt/utlidar/imu": "Imu_ not in unitree_sdk2py.idl.sensor_msgs.msg.dds_ (use ROS2 Foxy probe)"
    },
    "cloud_msgs": 122,
    "cloud_deskewed_msgs": 0,
    "imu_msgs": 0,
    "lowstate_msgs": 3964,
    "last_cloud_points": 3873,
    "cloud_frame_id": "utlidar_lidar",
    "cloud_point_step": 32,
    "cloud_fields": [
      {
        "name": "x",
        "offset": 0,
        "datatype": 7
      },
      {
        "name": "y",
        "offset": 4,
        "datatype": 7
      },
      {
        "name": "z",
        "offset": 8,
        "datatype": 7
      },
      {
        "name": "intensity",
        "offset": 16,
        "datatype": 7
      },
      {
        "name": "ring",
        "offset": 20,
        "datatype": 4
      },
      {
        "name": "time",
        "offset": 24,
        "datatype": 7
      }
    ],
    "imu_frame_id": "",
    "error": null,
    "cloud_hz": 15.4,
    "cloud_deskewed_hz": 0.0,
    "imu_hz": 0.0,
    "lowstate_hz": 500.2
  },
  "utlidar_ros2_foxy": {
    "ros2_available": true,
    "utlidar_topics": [],
    "utlidar_imu_hz": "N/A",
    "utlidar_cloud_hz": "N/A",
    "ros2_hz_raw": "N/A (CalledProcessError)"
  }
}
```

</details>

探针退出后立即执行 `python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport`。最后一行是命令结束后的独立查询结果。

```text
[MSC] Current mode: code=0, result={'form': '0', 'name': ''}
[MSC] SelectMode('mcf') -> code=0
[MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

#### 任务 4

`SKIPPED`。任务 1–3 未发布 `rt/lowcmd`，未启动运动策略。

---

## 6. 补测任务（已修复 `Imu_` 导入隔离与 `--restore_sport` `mcf` 优先顺序，仅需 2 分钟）

> **修复说明**：
> 1. `deploy/nav/probe_jetson_l1.py` 已改为各话题独立导入（`unitree_sdk2py 1.0.1` 缺少 `Imu_` 不再阻塞 `PointCloud2_` / `LowState_`），并自动附加调用系统自带 `/opt/ros/foxy` + `/usr/bin/python3` 的只读探针同步采集 `/utlidar/imu` 频率与 ROS 2 话题列表。
> 2. `deploy/go2_proof_deploy.py --restore_sport` 已改为优先调用 `SelectMode('mcf')`（避免先调 `normal` 触发 `7002` 冷却）。

请把更新后的 `deploy/nav/probe_jetson_l1.py` 与 `deploy/go2_proof_deploy.py` 同步到机载 Jetson Orin NX，**全程严禁发任何电机指令**，依次跑完以下 2 步（网卡仍为 `eth10`）：

### 补测 A：原厂 `mcf` 模式下只读探测 L1 点云、点云字段布局与 IMU 频率
```bash
python3 deploy/nav/probe_jetson_l1.py --iface eth10 --seconds 5
```

### 补测 B：机器狗**完全趴地静止**状态下释放 `mcf`，只读验证 L1 原始点云与 IMU 是否持续出流，然后用修复后的 `--restore_sport` 一键恢复 `mcf`
```bash
# 1. 释放 mcf（确保狗完全趴地静止！）
python3 -c "
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, 'eth10')
msc = MotionSwitcherClient(); msc.SetTimeout(5.0); msc.Init()
print('Release:', msc.ReleaseMode()); time.sleep(0.5); print('After:', msc.CheckMode())
"

# 2. 只读探测 5 秒（核心确认释放后 cloud_hz 与 utlidar_imu_hz 是否仍正常出流！）
python3 deploy/nav/probe_jetson_l1.py --iface eth10 --seconds 5

# 3. 验证修复后的 --restore_sport 是否一次恢复 mcf
python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport
```

### 6.1 补测 A 回填（`mcf` 模式下 `utlidar_sdk2` + `utlidar_ros2_foxy`）
```json
{
  "utlidar_sdk2": {
    "duration_s": 5.0,
    "available_sensor_idls": [
      "PointCloud2_",
      "PointField_"
    ],
    "subscribed_topics": [
      "rt/utlidar/cloud",
      "rt/utlidar/cloud_deskewed",
      "rt/lowstate"
    ],
    "skipped_topics": {
      "rt/utlidar/imu": "Imu_ not in unitree_sdk2py.idl.sensor_msgs.msg.dds_ (use ROS2 Foxy probe)"
    },
    "cloud_msgs": 132,
    "cloud_deskewed_msgs": 131,
    "imu_msgs": 0,
    "lowstate_msgs": 4246,
    "last_cloud_points": 4138,
    "cloud_frame_id": "utlidar_lidar",
    "cloud_point_step": 32,
    "cloud_fields": [
      {
        "name": "x",
        "offset": 0,
        "datatype": 7
      },
      {
        "name": "y",
        "offset": 4,
        "datatype": 7
      },
      {
        "name": "z",
        "offset": 8,
        "datatype": 7
      },
      {
        "name": "intensity",
        "offset": 16,
        "datatype": 7
      },
      {
        "name": "ring",
        "offset": 20,
        "datatype": 4
      },
      {
        "name": "time",
        "offset": 24,
        "datatype": 7
      }
    ],
    "imu_frame_id": "",
    "error": null,
    "cloud_hz": 15.6,
    "cloud_deskewed_hz": 15.4,
    "imu_hz": 0.0,
    "lowstate_hz": 499.6
  },
  "utlidar_ros2_foxy": {
    "ros2_available": true,
    "utlidar_topics": [],
    "utlidar_imu_hz": "N/A",
    "utlidar_cloud_hz": "N/A",
    "ros2_hz_raw": "N/A (CalledProcessError)"
  }
}
```

### 6.2 补测 B 回填（释放 `mcf` 后的 L1 出流 + `--restore_sport` 恢复结果）
```json
{
  "utlidar_sdk2": {
    "duration_s": 5.0,
    "available_sensor_idls": [
      "PointCloud2_",
      "PointField_"
    ],
    "subscribed_topics": [
      "rt/utlidar/cloud",
      "rt/utlidar/cloud_deskewed",
      "rt/lowstate"
    ],
    "skipped_topics": {
      "rt/utlidar/imu": "Imu_ not in unitree_sdk2py.idl.sensor_msgs.msg.dds_ (use ROS2 Foxy probe)"
    },
    "cloud_msgs": 124,
    "cloud_deskewed_msgs": 0,
    "imu_msgs": 0,
    "lowstate_msgs": 3986,
    "last_cloud_points": 3884,
    "cloud_frame_id": "utlidar_lidar",
    "cloud_point_step": 32,
    "cloud_fields": [
      {
        "name": "x",
        "offset": 0,
        "datatype": 7
      },
      {
        "name": "y",
        "offset": 4,
        "datatype": 7
      },
      {
        "name": "z",
        "offset": 8,
        "datatype": 7
      },
      {
        "name": "intensity",
        "offset": 16,
        "datatype": 7
      },
      {
        "name": "ring",
        "offset": 20,
        "datatype": 4
      },
      {
        "name": "time",
        "offset": 24,
        "datatype": 7
      }
    ],
    "imu_frame_id": "",
    "error": null,
    "cloud_hz": 15.6,
    "cloud_deskewed_hz": 0.0,
    "imu_hz": 0.0,
    "lowstate_hz": 500.4
  },
  "utlidar_ros2_foxy": {
    "ros2_available": true,
    "utlidar_topics": [],
    "utlidar_imu_hz": "N/A",
    "utlidar_cloud_hz": "N/A",
    "ros2_hz_raw": "N/A (CalledProcessError)"
  }
}
```
```text
[MSC] Current mode: code=0, result={'form': '0', 'name': ''}
[MSC] SelectMode('mcf') -> code=0
[MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

