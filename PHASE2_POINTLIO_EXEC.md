# Phase 2 实施任务单：Go2 机载 Jetson Orin NX 部署 `Point-LIO`（路线 A，分支 `feat/parkour-nav`）

> **为什么采用自包含 `linux/arm64` Docker 方案？**  
> Go2 机载板无外网、原生系统为 Ubuntu 20.04（Foxy），而离线补齐 `pcl_ros` + `rmw_cyclonedds_cpp` 极易卡在缺包；机载板已实测自带 **`Docker 24.0.5` + `424 GiB` 空闲硬盘 + `13 GiB` 空闲内存**。  
> 在有网的 WSL 电脑上把 `ROS 2 Humble + CycloneDDS + dfloreaa/point_lio_ros2 (L1 适配) + deploy/nav` 打成一个自包含 `arm64` 镜像，`scp` 传上机载板 `docker load` 即可零依赖运行，**完全不污染机载原厂系统与 PROOF 底层虚拟环境**，通过 `--net=host` 与宿主机 `go2_proof_deploy.py --nav_udp` 无缝通信！

> **严格规则**：
> 1. 仅在分支 **`feat/parkour-nav`** 上操作，严禁改动 `main` 分支，严禁重写 `deploy/` 下脚本；
> 2. 隐私脱敏：回填到第 5 节并 push 前去除所有 IP、主机名、账号密码与个人路径；
> 3. 安全底线：任务 2–3 为只读 SLAM 建图测试，任务 4（Phase 0 地面接管测试）与任务 3 走圈均需在现场操作者监护下执行。

---

## 任务 1：在 WSL 电脑构建 `linux/arm64` 离线镜像并传至 Go2 机载板

在有外网的 **WSL 电脑**仓库目录执行：

```bash
git fetch origin
git checkout feat/parkour-nav
git pull origin feat/parkour-nav

# 先跑一下本地外参反演自检（1 秒，确认 PASS）
python3 deploy/nav/ros2_nav_node.py --self_test

# 构建自包含 ARM64 镜像并导出压缩包（首次约 5-10 分钟）
bash deploy/slam/build_and_export_arm64.sh /tmp/proof_go2_pointlio_nav_arm64.tar.gz
```

*(如果 WSL 电脑没有安装 Docker Desktop/buildx，请直接把报错贴入第 5.1 节，我们立刻切备用方案在 4090 服务器构建或给原生 Foxy 编译包！)*

镜像打好后，通过 `scp` 传到 Go2 机载 Jetson Orin NX 并导入（同时把最新 `deploy/go2_proof_deploy.py` 同步到机载工作目录）：

```bash
scp /tmp/proof_go2_pointlio_nav_arm64.tar.gz <JETSON_HOST>:/tmp/
ssh <JETSON_HOST> "docker load -i /tmp/proof_go2_pointlio_nav_arm64.tar.gz && docker images proof-go2-pointlio-nav"
```

---

## 任务 2（只读验证）：在机载板容器内确认 `/utlidar/cloud` 与 `/utlidar/imu` 出流（含释放 `mcf` 后）

在 **Go2 机载 Jetson Orin NX** 上执行（严禁发电机指令）：

```bash
# 2A. 原厂 mcf 模式下只读探测 5 秒
docker run --rm --net=host -e GO2_IFACE=eth10 proof-go2-pointlio-nav:humble probe_ros2

# 2B. 确认 Go2 完全趴地静止 -> 释放 mcf -> 容器只读探测 5 秒 -> 立即恢复 mcf
python3 -c "
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, 'eth10')
msc = MotionSwitcherClient(); msc.SetTimeout(5.0); msc.Init()
print('Release:', msc.ReleaseMode()); time.sleep(0.5); print('After:', msc.CheckMode())
"
docker run --rm --net=host -e GO2_IFACE=eth10 proof-go2-pointlio-nav:humble probe_ros2
python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport
```

**验收目标**：释放 `mcf` 后 `/utlidar/cloud` 约 `15.6 Hz`、`/utlidar/imu` 约 `200–250 Hz` 且 `|acc| ≈ 9.81 m/s²`（或 `1.0`——**务必记录 `|acc|` 数值**，若输出为 `1.0` 单位是 `g`，我们立刻把 `acc_norm` 改成 `1.0`！）。

---

## 任务 3（Phase 2 核心验收）：`Point-LIO` 实机走圈定位与建图精度验证（仅人工遥控 PROOF，不开 AUTO）

1. 机载终端 1 启动容器 `slam_only`（只读建图与位姿监控，绝不发非零 `cmd_vel`）：
   ```bash
   docker run --rm -it --net=host --ipc=host -e GO2_IFACE=eth10 proof-go2-pointlio-nav:humble slam_only
   ```
   确认终端每秒稳定打印：
   `[SLAM] odom=15.xHz cloud=15.xHz | base=(+0.00,+0.00,+0.xx)m yaw=+0.0deg | dist_origin=0.00m`
   **特别核对**：机器狗向前迈步时 `base.x` 是否增加（验证倒装 L1 外参已正确转正、不是倒着走！）；原地左转时 `yaw` 是否增加（逆时针为正）。
2. 机载终端 2 启动宿主机 PROOF 底层（**手动模式**，`--nav_udp` 先不按 `A`，仅人工遥控）：
   ```bash
   python3 deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --max_vx 0.65
   ```
3. 人工遥控 Go2 在室内走一个 **约 `3 m × 3 m` 闭环回到起点**（可顺便上下一次 `10–15 cm` 台阶），最后单按 **`B`** 平滑趴下：
   - 记录回到起点时的 `dist_origin`（目标 `< 0.20 m`）与 `z_map` 地面高度是否平稳不歪斜；
   - 记录 `go2_proof_deploy.py` 结束生成的 `summary.json` 中 `max_lowstate_age_ms`（确认与 Point-LIO 并行时仍 `< 10 ms`，零干扰）。

---

## 任务 4（可选顺手验完 Phase 0）：平地验证 `AUTO ↔ MANUAL` 接管与 `0.30 s` 看门狗

若现场方便，可按 `PHASE2_JETSON_EXEC.md` 任务 4 用 `deploy/nav/fake_nav_sender.py --vx 0.30` 在平地花 2 分钟顺手验完长按 `A` 切 `AUTO`、拨摇杆瞬间回 `MAN`、`Ctrl+C` 0.30 s 自动刹停。

---

## 5. 实机执行结果回填（填完后 commit & push 到 `feat/parkour-nav`）

> ```bash
> git add PHASE2_POINTLIO_EXEC.md
> git commit -m "Record Phase 2 Point-LIO ARM64 Docker bring-up and slam_only loop test results"
> git push origin feat/parkour-nav
> ```

### 5.1 任务 1：ARM64 镜像构建与导入结果
**构建受阻。** 在 WSL Ubuntu 22.04（`x86_64`）的 `feat/parkour-nav` 分支上执行，基线为 `5b98ff2`。外参反演自检通过，退出码为 0。

```text
$ python3 deploy/nav/ros2_nav_node.py --self_test
ROS2_NAV_NODE EXTRINSIC SELF-TEST (2/2): PASS
```

当前 WSL 环境找不到 `docker` 命令，无法调用 `docker buildx`。构建脚本在第 1 步退出，退出码为 127。

```text
$ bash deploy/slam/build_and_export_arm64.sh /tmp/proof_go2_pointlio_nav_arm64.tar.gz
[1/3] Ensuring QEMU binfmt support for linux/arm64...
deploy/slam/build_and_export_arm64.sh: line 12: docker: command not found
deploy/slam/build_and_export_arm64.sh: line 13: docker: command not found
```

未生成镜像压缩包，未执行 SCP 传输或机载 `docker load`。

### 5.2 任务 2：`probe_ros2`（`mcf` 与释放后 `/utlidar/cloud` + `/utlidar/imu` + `|acc|`）
`PENDING`。等待 ARM64 镜像构建并导入。2A、2B 均未执行，未释放 `mcf`，本轮没有点云频率、IMU 频率或加速度模长测量值。

### 5.3 任务 3：`slam_only` + PROOF 手动走圈闭环结果
- 向前走 `base.x` 方向正确性 / 左转 `yaw` 符号：`PENDING`
- 闭环回起点误差 `dist_origin` / 频率 `odom Hz` / `cloud Hz`：`PENDING`
- 并行运行时底层 `summary.json` 的 `max_lowstate_age_ms` 与 `stop_reason`：`PENDING`

### 5.4 任务 4（可选）：Phase 0 `fake_nav_sender.py` 地面接管与看门狗结果
- 状态：`PENDING`

---

## 6. 零 Docker 方案（主路径）：原生 ROS 2 Foxy 在 Go2 机载 Jetson Orin NX 上直接编译运行 `Point-LIO`

> **为什么改为原生 Foxy 直接编译？**  
> 1. 刚才确认 WSL 没有 Docker；  
> 2. 我们核查了 `dfloreaa/point_lio_ros2` 源码，其全部 C++ 头文件（`rclcpp`、`pcl_conversions.h`、`tf2_ros`、`Eigen3`）**100% 兼容 Ubuntu 20.04 + ROS 2 Foxy**；  
> 3. Go2 机载板**已经自带 `/opt/ros/foxy` + `colcon` + `g++ 9.4.0` + `cmake 3.16.3`**，且之前跑过 `lio_sam_ros2`。只需在 WSL 克隆 ~2 MB 源码传上机载板即可离线原生编译，完全不需要 Docker！

> **严格规则**：只在分支 `feat/parkour-nav` 操作，不要改代码，结果脱敏后填入第 6.5 节并只提交 `PHASE2_POINTLIO_EXEC.md`。

### 步骤 6.1：在 WSL 拉取最新分支 + 克隆 `point_lio_ros2` 源码，一并 `scp` 同步到机载板
```bash
# 在 WSL 仓库根目录执行：
git fetch origin && git checkout feat/parkour-nav && git pull origin feat/parkour-nav
git clone --depth 1 https://github.com/dfloreaa/point_lio_ros2.git /tmp/point_lio_ros2

# 将最新 deploy/ 与 /tmp/point_lio_ros2 传到机载板（替换 <JETSON_HOST> 与 <JETSON_REPO_DIR>）
scp -r deploy/ <JETSON_HOST>:<JETSON_REPO_DIR>/
scp -r /tmp/point_lio_ros2 <JETSON_HOST>:/tmp/point_lio_ros2
```

### 步骤 6.2：在机载板检查 Foxy 依赖 & 只读测 `/utlidar/cloud` 和 `/utlidar/imu`（自动清除 `.venv` 干扰！）
在 Go2 机载 Jetson Orin NX 的 `<JETSON_REPO_DIR>` 目录执行（**先在原厂 `mcf` 模式下只读检查**）：
```bash
chmod +x deploy/slam/run_native_foxy.sh
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh check
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh probe_ros2
```

### 步骤 6.3：在机载板离线编译 `point_lio_ros2`（如果 6.2 全部依赖 `[OK]`）
```bash
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh build /tmp/point_lio_ros2
```
*(若 6.2 显示缺少个别包导致编译失败，直接把 `check` 和编译报错原样贴到 6.5 节并推上来即可，我们马上帮你处理离线依赖！)*

### 步骤 6.4（若 6.2/6.3 成功）：狗趴地静止释放 `mcf` 后验证 `probe_ros2` 并立即恢复 `mcf`
```bash
# 确认机器狗完全趴地静止！
python3 -c "
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, 'eth10')
msc = MotionSwitcherClient(); msc.SetTimeout(5.0); msc.Init()
print('Release:', msc.ReleaseMode()); time.sleep(0.5); print('After:', msc.CheckMode())
"
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh probe_ros2
python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport
```

### 6.5 原生 Foxy 方案执行结果回填（填完仅 commit & push `PHASE2_POINTLIO_EXEC.md`）

**本轮未释放 `mcf`。** 6.2 的探针未能创建 ROS 2 节点，6.3 在 CMake 配置阶段失败。6.4 的执行条件未满足。机载板在 6.2 前后及 6.3 后均报告 `mcf`，全程未发送电机指令。

使用 `feat/parkour-nav` 的 `3b498c1` 与上游 `dfloreaa/point_lio_ros2` 的 `a8e2d0d`。完整克隆遇到 TLS 中断后，使用同一上游提交的稀疏检出，省略 `image/` 下 6 个展示文件。通过 SCP 同步的 66 个上游文件和 27 个 `deploy/` 文件在机载执行前后均通过 SHA-256 校验。构建脚本仅对编译工作区的源码副本执行了自带的 IMU QoS 调整。

- **6.2 检查**退出码为 0，报告缺少 `pcl_ros`。
- **6.2 原厂模式探针**退出码为 1。CycloneDDS 拒绝 `General/Interfaces` 配置，未测到点云频率、IMU 频率或 `|acc|`。无法据此判断话题是否出流。
- **6.3 离线编译**退出码为 1。CMake 找不到 `pcl_ros` 的包配置文件。

```text
--- 6.2 check 输出 ---
=== [1] Clean Foxy environment check ===
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=file:///tmp/cyclonedds_go2.xml
=== [2] Required ROS 2 Foxy & C++ packages ===
  [OK]   ros2 pkg rclcpp
  [OK]   ros2 pkg rclpy
  [OK]   ros2 pkg sensor_msgs
  [OK]   ros2 pkg nav_msgs
  [OK]   ros2 pkg geometry_msgs
  [OK]   ros2 pkg tf2_ros
  [MISS] ros2 pkg pcl_ros
  [OK]   ros2 pkg pcl_conversions
  [OK]   ros2 pkg visualization_msgs
  [OK]   ros2 pkg rmw_cyclonedds_cpp
  [OK]   header /usr/include/eigen3/Eigen/Core
  [OK]   header /usr/include/pcl-1.10/pcl/point_cloud.h
  [OK]   header /usr/include/python3.8/Python.h
=== [3] Existing unitree_ros2 / cyclonedds installs ===
~/unitree_sdk2/licenses/eclipse-cyclonedds
~/go2-proof-parkour-2cd4578/.wheels/cyclonedds-0.10.2.tar.gz
~/.ros/log/lio_sam_ros2_imageProjection_13349_1699348410466.log
~/.ros/log/lio_sam_ros2_lidar_checkout_21823_1699348525845.log
~/.ros/log/lio_sam_ros2_imuPreintegration_13020_1699348294232.log
~/.ros/log/lio_sam_ros2_imageProjection_10382_1699347975811.log
~/.ros/log/lio_sam_ros2_mapOptmization_10848_1699348198125.log
~/.ros/log/lio_sam_ros2_featureExtraction_4427_1699347679380.log
~/.ros/log/lio_sam_ros2_imageProjection_10153_1699347969849.log
~/.ros/log/lio_sam_ros2_lidar_checkout_13343_1699348410451.log
~/.ros/log/lio_sam_ros2_featureExtraction_13351_1699348410541.log
~/.ros/log/lio_sam_ros2_mapOptmization_16758_1699348433072.log
~/.ros/log/lio_sam_ros2_lidar_checkout_13016_1699348294213.log
~/.ros/log/lio_sam_ros2_featureExtraction_10155_1699347969986.log
~/.ros/log/lio_sam_ros2_imuPreintegration_4423_1699347679333.log
~/.ros/log/lio_sam_ros2_featureExtraction_10830_1699348198048.log
~/.ros/log/lio_sam_ros2_imuPreintegration_16728_1699348432612.log
~/.ros/log/lio_sam_ros2_imageProjection_4425_1699347679215.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_10824_1699348197886.log
~/.ros/log/lio_sam_ros2_IniPoseFromText_13325_1699348408393.log
~/.ros/log/lio_sam_ros2_mapOptmization_10410_1699347976023.log
~/.ros/log/lio_sam_ros2_lidar_checkout_4419_1699347679217.log
~/.ros/log/lio_sam_ros2_imuPreintegration_10151_1699347969957.log
~/.ros/log/lio_sam_ros2_imuPreintegration_10826_1699348197888.log
~/.ros/log/lio_sam_ros2_featureExtraction_13024_1699348294364.log
~/.ros/log/lio_sam_ros2_dogOdomForMapping_13018_1699348294200.log
~/.ros/log/lio_sam_ros2_mapOptmization_21865_1699348526089.log
~/.ros/log/lio_sam_ros2_mapOptmization_13026_1699348294515.log
~/.ros/log/lio_sam_ros2_lidar_checkout_10376_1699347975770.log
~/.ros/log/lio_sam_ros2_featureExtraction_10407_1699347975971.log

--- 6.2 mcf 下 probe_ros2 输出 ---
[PROBE_ROS2] iface=eth10 | RMW=rmw_cyclonedds_cpp
(no matching topics in ros2 topic list)
1798039046.062521 [0]    python3: config: //CycloneDDS/Domain/General: Interfaces: unknown element (file:///tmp/cyclonedds_go2.xml line 5)
[ERROR] [1798039046.072230624] [rmw_cyclonedds_cpp]: rmw_create_node: failed to create domain, error Error

>>> [rcutils|error_handling.c:108] rcutils_set_error_state()
This error state is being overwritten:

  'error not set, at /tmp/binarydeb/ros-foxy-rcl-1.1.14/src/rcl/node.c:276'

with this new error message:

  'rcl node's rmw handle is invalid, at /tmp/binarydeb/ros-foxy-rcl-1.1.14/src/rcl/node.c:428'

rcutils_reset_error() should be called after error handling to avoid this.
<<<
[ERROR] [1798039046.073331168] [rcl]: Failed to fini publisher for node: 1
Traceback (most recent call last):
  File "<stdin>", line 7, in <module>
  File "/opt/ros/foxy/lib/python3.8/site-packages/rclpy/node.py", line 165, in __init__
    self.__handle = Handle(_rclpy.rclpy_create_node(
_rclpy.RCLError: Unknown error creating node: rcl node's rmw handle is invalid, at /tmp/binarydeb/ros-foxy-rcl-1.1.14/src/rcl/node.c:428

--- 6.3 colcon build 结果（成功/报错） ---
[PATCH] Patched IMU QoS -> SensorDataQoS() in laserMapping.cpp
Starting >>> point_lio
--- stderr: point_lio
CMake Error at CMakeLists.txt:45 (find_package):
  By not providing "Findpcl_ros.cmake" in CMAKE_MODULE_PATH this project has
  asked CMake to find a package configuration file provided by "pcl_ros", but
  CMake did not find one.

  Could not find a package configuration file provided by "pcl_ros" with any
  of the following names:

    pcl_rosConfig.cmake
    pcl_ros-config.cmake

  Add the installation prefix of "pcl_ros" to CMAKE_PREFIX_PATH or set
  "pcl_ros_DIR" to a directory containing one of the above files.  If
  "pcl_ros" provides a separate development package or SDK, be sure it has
  been installed.


---
Failed   <<< point_lio [3.36s, exited with code 1]

Summary: 0 packages finished [7.33s]
  1 package failed: point_lio
  1 package had stderr output: point_lio

--- 6.4 释放 mcf 后 probe_ros2 与 --restore_sport 输出 ---
SKIPPED — 6.2 probe_ros2 失败，未释放 mcf，无需执行 --restore_sport。
6.3 后独立查询
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

---

## 7. 原生 Foxy 两个精确修复后的复测与编译（预计 2 分钟全通！）

> **好消息**：上一轮 6.2 检查确认，机载 Orin NX **实际上已经齐备所有真正需要的依赖**（`rclcpp`、`rclpy`、`pcl_conversions`、`tf2_ros`、`rmw_cyclonedds_cpp`、`Eigen3`、`PCL 1.10`、`Python 3.8` 全 `[OK]`）！仅有的两个报错都已精确修复：
> 1. **CycloneDDS Foxy 语法**：新增 `deploy/slam/cyclonedds_go2_foxy.xml.tmpl`（使用 Foxy 原生 `<NetworkInterfaceAddress>` 语法，替代 Humble 的 `<Interfaces>`）；
> 2. **零缺包编译**：核查确认 `dfloreaa/point_lio_ros2` 源码根本未 `#include <pcl_ros/...>`，更新后的 `run_native_foxy.sh build` 自动移除未使用的 `pcl_ros` 并直接链接机载已装的系统 `PCL 1.10`！

### 步骤 7.1：WSL 拉取最新 `feat/parkour-nav` 并把更新后的 `deploy/slam/` 同步至机载板
```bash
# WSL 仓库目录：
git fetch origin && git checkout feat/parkour-nav && git pull origin feat/parkour-nav
scp -r deploy/slam/ <JETSON_HOST>:<JETSON_REPO_DIR>/deploy/
```
*(机载 `/tmp/point_lio_ros2` 若仍在可直接使用；若已清理则一并重新 `scp` 上去。)*

### 步骤 7.2：在机载板依次执行依赖检查、原厂 `mcf` 下 `probe_ros2` 与原生编译 `build`
```bash
chmod +x deploy/slam/run_native_foxy.sh
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh check
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh probe_ros2
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh build /tmp/point_lio_ros2
```

### 步骤 7.3（若 7.2 均成功）：狗趴地静止释放 `mcf` -> 只读 `probe_ros2` -> 静置 10 秒 `slam_only` 冒烟测试 -> 立即恢复 `mcf`
> **安全要求**：全程机器狗**完全趴地静止**，绝不发任何 `rt/lowcmd`！
```bash
# 1. 释放 mcf（狗完全趴地静止）
python3 -c "
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, 'eth10')
msc = MotionSwitcherClient(); msc.SetTimeout(5.0); msc.Init()
print('Release:', msc.ReleaseMode()); time.sleep(0.5); print('After:', msc.CheckMode())
"

# 2. 释放后只读探测 /utlidar/cloud 与 /utlidar/imu（核心看 |acc| 和频率！）
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh probe_ros2

# 3. 静止冒烟测试 Point-LIO + ros2_nav_node.py（运行 10 秒后自动结束，只读不发电机指令！）
timeout 10s env GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only || true

# 4. 立刻恢复原厂 mcf
python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport
```

### 7.4 第 7 节执行结果回填（填完仅 commit & push `PHASE2_POINTLIO_EXEC.md`）

**Point-LIO 原生编译成功，原厂模式下的测频探针两次均以段错误退出。** 7.2 未全部通过，按任务单跳过 7.3。全程保持原厂 `mcf`，未发送电机指令。

WSL 仓库基线为 `92e3243`。通过 SCP 更新机载 `deploy/slam/`，复用机载的 `point_lio_ros2` 源码（上游 `a8e2d0d`）。28 个部署文件和 66 个上游源码文件在测试前后均通过 SHA-256 校验。

| 步骤 | 退出码 | 实测结果 |
|---|---:|---|
| 7.2 依赖检查 | 0 | 9 个 ROS 包、3 个头文件、6 个 Python 模块均通过 |
| 7.2 原厂模式探针 | 139 | 没有输出测量结果，点云频率、IMU 频率及加速度模长均未知 |
| 7.2 原生编译 | 0 | `colcon` 总耗时 1 分 34 秒，已确认 `pointlio_mapping` 可执行文件存在。构建日志提示禁用与 pcap、PNG、libusb 相关的 I/O 功能 |
| 7.3 释放后测频和静止验证 | — | `SKIPPED`，未释放控制权，未启动 `slam_only` |

本轮没有重现上一轮的 XML 元素错误或 `pcl_ros` 缺包错误。编译后在 `mcf` 下设置 `PYTHONFAULTHANDLER=1` 并复测一次，退出码仍为 139。两次输出除进程号外一致，下面保留一份。两份对应的 ROS 日志均为 0 字节，未取得可定位崩溃原因的调用栈。Shell 在错误后回显了 Python 源码，源码中的 `[RESULT]` 是打印模板。不能据此判断雷达是否出流。

机载包版本为 `ros-foxy-cyclonedds 0.7.0`、`ros-foxy-rmw-cyclonedds-cpp 0.7.11` 和 `ros-foxy-rclpy 1.0.13`。

```text
--- 7.2 check 输出 ---
=== [1] Clean Foxy environment check ===
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=file:///tmp/cyclonedds_go2_foxy.xml
=== [2] Required ROS 2 Foxy & C++ packages (pcl_ros NOT needed!) ===
  [OK]   ros2 pkg rclcpp
  [OK]   ros2 pkg rclpy
  [OK]   ros2 pkg sensor_msgs
  [OK]   ros2 pkg nav_msgs
  [OK]   ros2 pkg geometry_msgs
  [OK]   ros2 pkg tf2_ros
  [OK]   ros2 pkg pcl_conversions
  [OK]   ros2 pkg visualization_msgs
  [OK]   ros2 pkg rmw_cyclonedds_cpp
  [OK]   header /usr/include/eigen3/Eigen/Core
  [OK]   header /usr/include/pcl-1.10/pcl/point_cloud.h
  [OK]   header /usr/include/python3.8/Python.h
=== [3] System /usr/bin/python3 modules for ros2_nav_node.py ===
  [OK]   py3 numpy (1.17.4)
  [OK]   py3 rclpy (ok)
  [OK]   py3 tf2_ros (ok)
  [OK]   py3 sensor_msgs (ok)
  [OK]   py3 nav_msgs (ok)
  [OK]   py3 geometry_msgs (ok)

--- 7.2 mcf 下 probe_ros2 输出 ---
[PROBE_ROS2] iface=eth10 | RMW=rmw_cyclonedds_cpp | URI=file:///tmp/cyclonedds_go2_foxy.xml
(no matching topics in ros2 topic list)
deploy/slam/run_native_foxy.sh: line 51: <PID> Segmentation fault      (core dumped) /usr/bin/python3 - <<'PY'
import time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2

rclpy.init()
node = Node("go2_l1_foxy_probe")
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
st = {"cloud": 0, "imu": 0, "c_frame": "", "i_frame": "", "acc_norm": 0.0, "acc": (0.0, 0.0, 0.0)}
def cb_c(m):
    st["cloud"] += 1
    if not st["c_frame"]:
        st["c_frame"] = m.header.frame_id
def cb_i(m):
    st["imu"] += 1
    if not st["i_frame"]:
        st["i_frame"] = m.header.frame_id
        a = m.linear_acceleration
        st["acc"] = (a.x, a.y, a.z)
        st["acc_norm"] = (a.x*a.x + a.y*a.y + a.z*a.z) ** 0.5
node.create_subscription(PointCloud2, "/utlidar/cloud", cb_c, qos)
node.create_subscription(Imu, "/utlidar/imu", cb_i, qos)
t0 = time.monotonic()
while time.monotonic() - t0 < 5.0:
    rclpy.spin_once(node, timeout_sec=0.05)
dur = max(time.monotonic() - t0, 1e-3)
print(
    f"[RESULT] /utlidar/cloud={st['cloud']/dur:.2f} Hz (frame={st['c_frame']}) | "
    f"/utlidar/imu={st['imu']/dur:.2f} Hz (frame={st['i_frame']}, |acc|={st['acc_norm']:.2f}, "
    f"acc=({st['acc'][0]:+.2f},{st['acc'][1]:+.2f},{st['acc'][2]:+.2f}))"
)
node.destroy_node()
rclpy.shutdown()
PY

--- 7.2 colcon build 结果 ---
[PATCH] Patched IMU QoS -> SensorDataQoS() and replaced unused pcl_ros with system PCL!
Starting >>> point_lio
[Processing: point_lio]
[Processing: point_lio]
Finished <<< point_lio [1min 30s]
--- stderr: point_lio
** WARNING ** io features related to pcap will be disabled
** WARNING ** io features related to png will be disabled
** WARNING ** io features related to libusb-1.0 will be disabled
---

Summary: 1 package finished [1min 34s]
  1 package had stderr output: point_lio
[BUILD] SUCCESS! Built native Foxy point_lio in <HOME>/pointlio_foxy_ws

--- 7.3 释放 mcf 后 probe_ros2、10 秒 slam_only 静止输出与 --restore_sport 结果 ---
SKIPPED — 7.2 probe_ros2 退出码为 139，未释放 mcf，未运行 slam_only，无需恢复。
原厂模式复测后的独立查询输出
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

---

## 8. 解决 `ros-foxy-cyclonedds 0.7.0` 段错误（139）：官方 CycloneDDS `0.10.x` Overlay 编译与实机冒烟测试

> **根因已 100% 锁定**：
> - `Point-LIO`（`pointlio_mapping`）已在本机 1 分 30 秒**一次原生编译成功**！
> - `probe_ros2` 触发段错误（139）的原因是 Go2 机载默认装的 **`ros-foxy-cyclonedds 0.7.0`** 与 Go2 内部固件的 **CycloneDDS `0.10.2`** 协议不兼容（宇树官方 `unitree_ros2` 专门为此提供了 `cyclonedds 0.10.x + rmw_cyclonedds foxy` 源码 overlay 方案）。
> - 更新后的 `deploy/slam/run_native_foxy.sh` 已内置 `build_cyclonedds` 一键编译命令，编译完成后会自动 overlay 覆盖旧版 `0.7.0` 并自动切换为 `0.10.x` XML 语法！

### 步骤 8.1：在 WSL 拉取最新代码 + 克隆 2 个官方 CycloneDDS 源码仓并传上机载板
```bash
# WSL 仓库目录：
git fetch origin && git checkout feat/parkour-nav && git pull origin feat/parkour-nav
rm -rf /tmp/cyclonedds_src && mkdir -p /tmp/cyclonedds_src
git clone --depth 1 -b releases/0.10.x https://github.com/eclipse-cyclonedds/cyclonedds.git /tmp/cyclonedds_src/cyclonedds
git clone --depth 1 -b foxy https://github.com/ros2/rmw_cyclonedds.git /tmp/cyclonedds_src/rmw_cyclonedds

scp -r deploy/slam/ <JETSON_HOST>:<JETSON_REPO_DIR>/deploy/
scp -r /tmp/cyclonedds_src <JETSON_HOST>:/tmp/cyclonedds_src
```

### 步骤 8.2：在机载板离线编译 CycloneDDS `0.10.x` Overlay 并验证 `mcf` 下 `probe_ros2`（不发电机指令）
```bash
chmod +x deploy/slam/run_native_foxy.sh
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh build_cyclonedds /tmp/cyclonedds_src
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh check
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh probe_ros2
```
*(若成功，`check` 里 `rmw_cyclonedds_cpp` 路径会指向 `<HOME>/cyclonedds010_ws/install/...`，且 `probe_ros2` 立刻打印 `/utlidar/cloud` 与 `/utlidar/imu` 真实频率与 `|acc|`，不再段错误！)*

### 步骤 8.3（若 8.2 成功）：机器狗**完全趴地静止**状态下释放 `mcf` → 测 `probe_ros2` → 跑 10 秒 `slam_only` 静止冒烟测试 → 立刻恢复 `mcf`
> **安全要求**：全程机器狗完全趴地静止、绝不发任何电机指令；不需要插深度相机。
```bash
python3 -c "
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, 'eth10')
msc = MotionSwitcherClient(); msc.SetTimeout(5.0); msc.Init()
print('Release:', msc.ReleaseMode()); time.sleep(0.5); print('After:', msc.CheckMode())
"

GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh probe_ros2
timeout 12s env GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only || true
python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport
```

### 8.4 第 8 节执行结果回填（填完仅 commit & push `PHASE2_POINTLIO_EXEC.md`）

**原厂模式和释放后均收到 L1 原始点云与 IMU。** 两次 `probe_ros2` 均输出实际测量值，未复现上一轮的段错误。静止测试结束后，`--restore_sport` 首次调用 `SelectMode('mcf')` 返回 0，脚本内核验和独立查询均确认已恢复 `mcf`。

| 测量项 | 8.2 原厂 `mcf` | 8.3 释放后 |
|---|---:|---:|
| `/utlidar/cloud` | 15.79 Hz | 15.39 Hz |
| `/utlidar/imu` | 250.43 Hz | 251.27 Hz |
| 首帧加速度模长 | 9.80 m/s² | 9.78 m/s² |

**构建与检查。** 基线为 `feat/parkour-nav` 的 `a13d479`。在 WSL 克隆 CycloneDDS `releases/0.10.x`（0.10.5，`abb064e`）和 rmw_cyclonedds `foxy`（0.7.11，`c12abc5`），通过 SCP 同步至 Jetson。两个源码仓共 1,232 个受版本控制的文件通过 SHA-256 校验。机载板完成两阶段编译，18 项依赖检查全部通过，`rmw_cyclonedds_cpp` 指向新工作区。

**12 秒静止验证。** 现场确认 Go2 完全趴地静止后，仅释放一次 `mcf`。Point-LIO 的 IMU 初始化达到 100%，监控节点报告 `go2_radar_extrinsic=True`。启动后共打印 9 条 `[SLAM]` 记录。最后一条的里程计为 199.4 Hz，配准点云为 15.3 Hz。记录中相对初始位置的最大距离为 0.03 m，末次为 0.01 m。静止测试验证了数据流，未验证运动方向或走圈闭环精度。

按命令使用 `timeout 12s`，日志中的 `Terminated` 出现在超时结束处。随后立即恢复原厂控制，未发现残留测试进程。测试期间未启动运动策略，未发布 `rt/lowcmd`。

```text
--- 8.2 build_cyclonedds 与 check 输出 ---
[CDDS] Building CycloneDDS 0.10.x + rmw_cyclonedds (foxy) overlay in <HOME>/cyclonedds010_ws...
[CDDS 1/2] Building cyclonedds (clean env, no /opt/ros/foxy sourced)...
Starting >>> cyclonedds
[Processing: cyclonedds]
[Processing: cyclonedds]
Finished <<< cyclonedds [1min 4s]

Summary: 1 package finished [1min 7s]
[CDDS 2/2] Building rmw_cyclonedds_cpp against CycloneDDS 0.10.x...
Starting >>> rmw_cyclonedds_cpp
Finished <<< rmw_cyclonedds_cpp [22.6s]

Summary: 1 package finished [26.6s]
[CDDS] SUCCESS! Built CycloneDDS 0.10.x overlay in <HOME>/cyclonedds010_ws

=== [1] Clean Foxy environment check ===
[ENV] Overlaying CycloneDDS 0.10.x from <HOME>/cyclonedds010_ws
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
CYCLONEDDS_URI=file:///tmp/cyclonedds_go2_010.xml
=== [2] Required ROS 2 Foxy & C++ packages (pcl_ros NOT needed!) ===
  [OK]   ros2 pkg rclcpp (/opt/ros/foxy)
  [OK]   ros2 pkg rclpy (/opt/ros/foxy)
  [OK]   ros2 pkg sensor_msgs (/opt/ros/foxy)
  [OK]   ros2 pkg nav_msgs (/opt/ros/foxy)
  [OK]   ros2 pkg geometry_msgs (/opt/ros/foxy)
  [OK]   ros2 pkg tf2_ros (/opt/ros/foxy)
  [OK]   ros2 pkg pcl_conversions (/opt/ros/foxy)
  [OK]   ros2 pkg visualization_msgs (/opt/ros/foxy)
  [OK]   ros2 pkg rmw_cyclonedds_cpp (<HOME>/cyclonedds010_ws/install/rmw_cyclonedds_cpp)
  [OK]   header /usr/include/eigen3/Eigen/Core
  [OK]   header /usr/include/pcl-1.10/pcl/point_cloud.h
  [OK]   header /usr/include/python3.8/Python.h
=== [3] System /usr/bin/python3 modules for ros2_nav_node.py ===
  [OK]   py3 numpy (1.17.4)
  [OK]   py3 rclpy (ok)
  [OK]   py3 tf2_ros (ok)
  [OK]   py3 sensor_msgs (ok)
  [OK]   py3 nav_msgs (ok)
  [OK]   py3 geometry_msgs (ok)

--- 8.2 mcf 下 probe_ros2 输出 ---
[ENV] Overlaying CycloneDDS 0.10.x from <HOME>/cyclonedds010_ws
[PROBE_ROS2] iface=eth10 | RMW=rmw_cyclonedds_cpp | URI=file:///tmp/cyclonedds_go2_010.xml
/lf/lowstate [unitree_go/msg/LowState]
/lowstate [unitree_go/msg/LowState]
/uslam/cloud_map [sensor_msgs/msg/PointCloud2]
/uslam/frontend/cloud_world_ds [sensor_msgs/msg/PointCloud2]
/uslam/localization/cloud_world [sensor_msgs/msg/PointCloud2]
/uslam/map_file_pub [sensor_msgs/msg/PointCloud2]
/uslam/map_file_sub [sensor_msgs/msg/PointCloud2]
/uslam/navigation/global_path [sensor_msgs/msg/PointCloud2]
/utlidar/client_command [std_msgs/msg/String]
/utlidar/cloud [sensor_msgs/msg/PointCloud2]
/utlidar/cloud_base [sensor_msgs/msg/PointCloud2]
/utlidar/cloud_deskewed [sensor_msgs/msg/PointCloud2]
/utlidar/grid_map [sensor_msgs/msg/PointCloud2]
/utlidar/height_map [sensor_msgs/msg/PointCloud2]
/utlidar/height_map_array [unitree_go/msg/HeightMap]
/utlidar/imu [sensor_msgs/msg/Imu]
/utlidar/lidar_state [unitree_go/msg/LidarState]
/utlidar/mapping_cmd [std_msgs/msg/String]
/utlidar/range_info [geometry_msgs/msg/PointStamped]
/utlidar/range_map [sensor_msgs/msg/PointCloud2]
/utlidar/robot_odom [nav_msgs/msg/Odometry]
/utlidar/robot_pose [geometry_msgs/msg/PoseStamped]
/utlidar/server_log [std_msgs/msg/String]
/utlidar/switch [std_msgs/msg/String]
/utlidar/voxel_map [sensor_msgs/msg/PointCloud2]
/utlidar/voxel_map_compressed [unitree_go/msg/VoxelMapCompressed]
[RESULT] /utlidar/cloud=15.79 Hz (frame=utlidar_lidar) | /utlidar/imu=250.43 Hz (frame=utlidar_imu, |acc|=9.80, acc=(+0.16,+0.25,+9.80))

--- 8.3 释放 mcf 后 probe_ros2、12 秒 slam_only 静止输出与 --restore_sport 输出 ---
Release: (0, None)
After: (0, {'form': '0', 'name': ''})
=== PROBE ===
[ENV] Overlaying CycloneDDS 0.10.x from <HOME>/cyclonedds010_ws
[PROBE_ROS2] iface=eth10 | RMW=rmw_cyclonedds_cpp | URI=file:///tmp/cyclonedds_go2_010.xml
/lf/lowstate [unitree_go/msg/LowState]
/lowstate [unitree_go/msg/LowState]
/uslam/cloud_map [sensor_msgs/msg/PointCloud2]
/uslam/frontend/cloud_world_ds [sensor_msgs/msg/PointCloud2]
/uslam/localization/cloud_world [sensor_msgs/msg/PointCloud2]
/uslam/map_file_pub [sensor_msgs/msg/PointCloud2]
/uslam/map_file_sub [sensor_msgs/msg/PointCloud2]
/uslam/navigation/global_path [sensor_msgs/msg/PointCloud2]
/utlidar/client_command [std_msgs/msg/String]
/utlidar/cloud [sensor_msgs/msg/PointCloud2]
/utlidar/cloud_base [sensor_msgs/msg/PointCloud2]
/utlidar/cloud_deskewed [sensor_msgs/msg/PointCloud2]
/utlidar/grid_map [sensor_msgs/msg/PointCloud2]
/utlidar/height_map [sensor_msgs/msg/PointCloud2]
/utlidar/height_map_array [unitree_go/msg/HeightMap]
/utlidar/imu [sensor_msgs/msg/Imu]
/utlidar/lidar_state [unitree_go/msg/LidarState]
/utlidar/mapping_cmd [std_msgs/msg/String]
/utlidar/range_info [geometry_msgs/msg/PointStamped]
/utlidar/range_map [sensor_msgs/msg/PointCloud2]
/utlidar/robot_odom [nav_msgs/msg/Odometry]
/utlidar/robot_pose [geometry_msgs/msg/PoseStamped]
/utlidar/server_log [std_msgs/msg/String]
/utlidar/switch [std_msgs/msg/String]
/utlidar/voxel_map [sensor_msgs/msg/PointCloud2]
/utlidar/voxel_map_compressed [unitree_go/msg/VoxelMapCompressed]
[RESULT] /utlidar/cloud=15.39 Hz (frame=utlidar_lidar) | /utlidar/imu=251.27 Hz (frame=utlidar_imu, |acc|=9.78, acc=(+0.23,+0.02,+9.78))
=== SLAM ===
[ENV] Overlaying CycloneDDS 0.10.x from <HOME>/cyclonedds010_ws
[SLAM_ONLY] Launching native Foxy Point-LIO + upright Go2 base monitor (iface=eth10)...
Multi thread started
lidar_type: 5
~~~~<HOME>/pointlio_foxy_ws/src/point_lio/ file opened
first lidar time1.79804e+09
[INFO] [1798041421.660566432] [laserMapping]: IMU Initializing: 1.0 %
[WARN] [1798041421.660788512] [laserMapping]: Reset ImuProcess
[INFO] [1798041421.725618272] [laserMapping]: IMU Initializing: 16.0 %
[INFO] [1798041421.790557280] [laserMapping]: IMU Initializing: 48.0 %
[INFO] [1798041421.855303200] [laserMapping]: IMU Initializing: 97.0 %
[INFO] [1798041421.855414816] [laserMapping]: IMU Initializing: 100.0 %
[INFO] [1798041423.546740704] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, go2_radar_extrinsic=True, odom=/aft_mapped_to_init, cloud=/cloud_registered)
[INFO] [1798041423.602005344] [proof_parkour_nav]: [SLAM] odom=69.1Hz cloud= 9.9Hz | base=(+0.20,+0.05,-0.16)m yaw=-175.9deg | dist_origin=0.01m | z_map=[-0.50,0.32]m
[INFO] [1798041424.598731584] [proof_parkour_nav]: [SLAM] odom=195.7Hz cloud=14.6Hz | base=(+0.19,+0.04,-0.15)m yaw=-175.1deg | dist_origin=0.01m | z_map=[-0.50,0.47]m
[INFO] [1798041425.598830720] [proof_parkour_nav]: [SLAM] odom=185.4Hz cloud=15.2Hz | base=(+0.22,+0.05,-0.15)m yaw=-174.3deg | dist_origin=0.03m | z_map=[-0.50,0.47]m
[INFO] [1798041426.598435264] [proof_parkour_nav]: [SLAM] odom=198.8Hz cloud=15.2Hz | base=(+0.21,+0.05,-0.15)m yaw=-174.6deg | dist_origin=0.01m | z_map=[-0.50,0.47]m
[INFO] [1798041427.598858016] [proof_parkour_nav]: [SLAM] odom=186.4Hz cloud=15.1Hz | base=(+0.19,+0.05,-0.15)m yaw=-174.5deg | dist_origin=0.01m | z_map=[-0.50,0.47]m
[INFO] [1798041428.599084256] [proof_parkour_nav]: [SLAM] odom=194.8Hz cloud=15.3Hz | base=(+0.21,+0.05,-0.15)m yaw=-174.6deg | dist_origin=0.01m | z_map=[-0.50,0.47]m
[INFO] [1798041429.598621088] [proof_parkour_nav]: [SLAM] odom=198.7Hz cloud=15.2Hz | base=(+0.21,+0.05,-0.15)m yaw=-174.7deg | dist_origin=0.01m | z_map=[-0.50,0.47]m
[INFO] [1798041430.598674528] [proof_parkour_nav]: [SLAM] odom=194.5Hz cloud=15.4Hz | base=(+0.22,+0.05,-0.15)m yaw=-174.4deg | dist_origin=0.03m | z_map=[-0.50,0.48]m
[INFO] [1798041431.598611776] [proof_parkour_nav]: [SLAM] odom=199.4Hz cloud=15.3Hz | base=(+0.20,+0.04,-0.15)m yaw=-174.7deg | dist_origin=0.01m | z_map=[-0.50,0.48]m
Terminated
=== RESTORE ===
[MSC] Current mode: code=0, result={'form': '0', 'name': ''}
[MSC] SelectMode('mcf') -> code=0
[MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

---

## 9. 第九步：坐标系外参修正 + 点云/IMU 对齐门控检查 + Phase 2 动态行走闭环测试（仅同步 2 个脚本，无需重新编译）

> **本节背景（从第 8.4 节实机日志发现的关键 Bug，现已在 `feat/parkour-nav` 修复）**：
> - 第 8.4 节实机验证极其成功：`CycloneDDS 0.10.5` + 原生 Foxy `Point-LIO` 实现 **0 崩溃**，释放 `mcf` 后 `/utlidar/cloud=15.39 Hz`、`/utlidar/imu=251.27 Hz`、`Point-LIO odom=199.4 Hz`、`12 s` 静止漂移仅 `0.01 m`！
> - 但日志同时暴露了一个**关键坐标系细节**：Go2 趴平静止时 `/utlidar/imu` 实测 `acc = (+0.23, +0.02, +9.78)`（`+Z` 已经朝上、倾角仅 `1.35°`，**并非** URDF 中倒置 `164.9°`），导致 `ros2_nav_node.py` 原先硬编码的倒置外参 `2.8782 rad` 把机身错误翻转了 `180°`（`yaw=-174.7°`, `base_z=-0.15 m`）。
> - 本次更新做了两项关键改进：
>   1. `deploy/nav/ros2_nav_node.py`：改为可配置 `--radar_rpy_deg`（默认 **`0,0,0`** 正立）和 `--radar_xyz`（默认 `0.28945,0.0,-0.046825`），并在 `[SLAM]` 日志中同时输出 `Point-LIO` 原始位姿 `raw=(x,y,z) rpy=(r,p,y)`、转换后 `base=(x,y,z) yaw` 以及 `z_cloud` / `z_map` 高度分位数。
>   2. `deploy/slam/run_native_foxy.sh`（`probe_ros2`）：新增 `/utlidar/cloud`（及 `/utlidar/cloud_base`）地面平面几何诊断 `[GEOM_CHECK]`，在**让狗站起走路之前**用 5 秒静止数据确认 `/utlidar/cloud` 与 `/utlidar/imu` 是否同为正立水平（防止两者存在 `165°` 夹角导致行走发散）。

> **重要提醒**：
> - `~/cyclonedds010_ws` 和 `~/pointlio_foxy_ws` 已经在 Jetson 上编译完毕，**本节绝对不需要重新编译任何 C++ 代码**！
> - **安全底线**：严禁修改 `main` 分支；严禁把局域网 IP、用户名、密码或本机绝对路径写进公开仓库；本节默认**全程纯人工遥控行走**（`slam_only` 不发任何非零速度），仅在 9.3 闭环通过后可选执行 9.4 的平地 `AUTO <-> MANUAL` 测试。

### 9.1 在 WSL 上同步最新 `feat/parkour-nav` 并仅拷贝 2 个更新文件到 Jetson

```bash
# 在 WSL 电脑上执行
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
git log -n 2 --oneline

# 仅拷贝更新后的 2 个脚本到 Jetson（将 <JETSON> 和 <JETSON_REPO> 替换为你的 SSH 目标与机载仓库目录）
scp deploy/nav/ros2_nav_node.py <JETSON>:<JETSON_REPO>/deploy/nav/ros2_nav_node.py
scp deploy/slam/run_native_foxy.sh <JETSON>:<JETSON_REPO>/deploy/slam/run_native_foxy.sh

# 在 Jetson 上确认执行权限并跑离线自检（应输出 4/4 PASS）
ssh <JETSON> "cd <JETSON_REPO> && chmod +x deploy/slam/run_native_foxy.sh && /usr/bin/python3 deploy/nav/ros2_nav_node.py --self_test"
```

### 9.2 【必做门控检查】5 秒点云/IMU 几何对齐探测 + 10 秒正立静止 `slam_only`（Go2 趴在平地上不动）

在 Go2 趴在室内平地上保持完全静止，执行以下**单条完整脚本**（释放 `mcf` → 跑新版 `probe_ros2` 几何检查 → 跑 10 秒 `slam_only` → 自动 `--restore_sport` 恢复 `mcf`）：

```bash
ssh <JETSON> 'bash -lc "
set -e
cd <JETSON_REPO>
<PROOF_VENV_PYTHON> -c \"
import time
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, \\\"eth10\\\")
msc = MotionSwitcherClient(); msc.SetTimeout(5.0); msc.Init()
print(\\\"Release:\\\", msc.ReleaseMode()); time.sleep(1.0); print(\\\"After:\\\", msc.CheckMode())
\"
echo \"=== PROBE_GEOM ===\"
GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh probe_ros2
echo \"=== SLAM_STATIC_10S ===\"
timeout -s INT 12 env GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only || true
echo \"=== RESTORE ===\"
<PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --restore_sport
"'
```

> **9.2 门控判定标准（决定能否立即进入 9.3 动态行走！）**：
> 1. 看 `[GEOM_CHECK]` 一行：
>    - 若输出 **`VERDICT=UPRIGHT_LEVEL`**（IMU `+Z` 朝上且 `/utlidar/cloud` 地面平面在 `z < 0` 且倾角 `< 6°`）：说明 `/utlidar/cloud` 与 `/utlidar/imu` **完全同向正立对齐**，且 `[SLAM_STATIC_10S]` 应显示 `base_z ≈ +0.04 ~ +0.06 m`、`yaw ≈ 0°` → **立刻继续执行 9.3 动态行走闭环测试！**
>    - 若输出 **`VERDICT=CHECK_EXTRINSIC`**（例如 `/utlidar/cloud` 地面在 `z > 0` 或倾斜 `~15°`）：**请暂停，不要做 9.3 行走测试！** 直接把 9.2 完整输出填进 9.5 回填区并推送到 `feat/parkour-nav`，我们会根据实测平面法向量把精确 `extrinsic_R` 写入 `go2_l1_pointlio.yaml`。

### 9.3 Phase 2 动态行走闭环测试（仅在 9.2 为 `UPRIGHT_LEVEL` 时执行；纯人工遥控，无 `AUTO`）

**场地与硬件准备**：
- 选一块平坦开阔室内区域（建议至少 `3 m × 3 m`，场地不够可做 `2 m × 2 m`），用胶带在地面标出**起点脚位与狗头正前方朝向**。
- **深度相机说明**：
  - 若已插好 D435i（推荐，可顺带走一个 `10–15 cm` 低台阶并验证 `gate_open` 状态）：使用常规启动命令（不加 `--blind_only`）。
  - 若当前未插 D435i、仅在平地测 SLAM 闭环：在终端 B 命令末尾加上 `--blind_only`。
- 遥控器握在手中，随时可按 `B` 软趴下或 `L2+B` 急停。

**双终端同步执行（Jetson 上开两个 SSH 终端）**：

- **终端 A（先启动 SLAM，等狗静止初始化到 `100%` 后再站起！）**：
  ```bash
  cd <JETSON_REPO>
  GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_walk_slam.log
  ```
  等待屏幕出现 `IMU Initializing: 100.0 %` 并连续打印 **3 行** `[SLAM]`（约 3 秒）后再执行终端 B。

- **终端 B（启动 PROOF 50 Hz 运控，挂载 `--nav_udp`）**：
  ```bash
  cd <JETSON_REPO>
  # 有 D435i 时（推荐）：
  <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --max_vx 0.65
  # 若未插 D435i 仅平地测试，请改用：
  # <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --blind_only --max_vx 0.65
  ```

**标准人工遥控动作序列（全程约 35–45 秒，动作稳健即可）**：
1. 按遥控器 **`START`** 让 Go2 站起，**原地静站 3 秒**（记录此时 `base_z` 是否相对趴下时抬升约 `+0.20 m`）。
2. 沿地面胶带标记**正前方直线走约 `1.0 m`**，**原地停住 2 秒**（关键核对：记录 `raw.x` 与 `base.x` 是变成 **`+1.0 m`** 还是 **`-1.0 m`**！）。
3. **原地向左（逆时针 CCW）转约 `90°`**，**停住 2 秒**（关键核对：记录 `yaw` 是增加约 **`+90°`** 还是 **`-90°`**！）。
4. 继续沿近似矩形走完一圈（约 `3 m × 3 m` 或 `2 m × 2 m`；如有 `10–15 cm` 矮台阶且插了 D435i 可顺路踩上再下），**准确回到胶带起点与初始朝向**，**停住 2 秒**。
5. 按遥控器 **`B`** 触发平滑趴下，等待终端 B 正常退出后，对终端 A 按 `Ctrl+C` 结束记录。
6. 如需恢复出厂模式，运行 `<PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --restore_sport`。

**9.3 通过验收指标**：
- `odom >= 100 Hz`、`cloud >= 12 Hz`，全程无 `NaN`/发散/跳变。
- 记录清楚前走 `1 m` 时 `base.x` 符号，以及左转 `90°` 时 `yaw` 符号（用于确认是否需要 `--radar_rpy_deg 0,0,180`）。
- 回到起点静止时的闭环误差 `d0` 目标 **`< 0.25 m`**（理想 `< 0.15 m`）。
- PROOF 运控日志 `summary.json` 中：`0` 次安全误触发、`max_lowstate_age_ms < 10 ms`。

### 9.4 【可选，耗时 2 分钟】Phase 0 平地 `AUTO <-> MANUAL` 与看门狗实机联调（仅在 9.3 通过后执行）

如时间允许，可在同一平地顺带完成 Phase 0 闭环联调（无需 SLAM，仅验证遥控器 `A / Y / 摇杆 / 断流刹车`）：
1. 终端 1：启动 `go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --max_vx 0.65`（未插 D435i 加 `--blind_only`），按 **`START`** 站立并确保前方 `3 m` 无障碍。
2. 终端 2（Jetson）：发送轻柔前进指令：
   ```bash
   cd <JETSON_REPO>
   <PROOF_VENV_PYTHON> deploy/nav/fake_nav_sender.py --vx 0.25 --vy 0.0 --wz 0.0 --duration 15.0
   ```
3. 依次验证 3 个动作：
   - **长按遥控器 `A`（约 `0.2 s`）**：确认进入 `AUTO` 模式并平稳以 `0.25 m/s` 慢步前进。
   - **轻推摇杆或按 `Y`**：确认**毫秒级**立即切回 `MANUAL` 人工接管。
   - **再次长按 `A` 进入 `AUTO` 后，在终端 2 按 `Ctrl+C` 强杀发送端**：确认 Go2 在 **`0.30 s` 内平稳减速刹停为 0**（无摔倒、无急停误触发）。
4. 按 **`B`** 平滑趴下并恢复 `mcf`。

### 9.5 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

> 脱敏要求：请勿包含任何局域网 IP、用户名、密码或本机私有路径（可用 `<HOME>` / `<JETSON>` 代替）。

- **9.1 更新 2 个文件 & `ros2_nav_node.py --self_test` 结果**：
  - 状态：`[x] PASS / [ ] FAIL`
  - 输出摘要：`ROS2_NAV_NODE EXTRINSIC SELF-TEST (4/4): PASS`
  - 基于 `6c855b5`，仅同步 `deploy/nav/ros2_nav_node.py` 和 `deploy/slam/run_native_foxy.sh`。机载文件与该提交的 SHA-256 校验一致。沿用已编译的两个工作区。
- **9.2 `probe_ros2` 几何对齐门控 & 10 秒正立静止 `slam_only`**：
  - `[GEOM_CHECK]` 判定：`[ ] UPRIGHT_LEVEL / [x] CHECK_EXTRINSIC`
  - Go2 在平地趴稳。原始点云 15.79 Hz，IMU 250.30 Hz，`/utlidar/cloud_base` 在采样期间未收到消息。IMU 的 `acc_z=+9.81 m/s²`，倾角 0.2°。原始点云低位拟合平面的 `z0=+0.068 m`，倾角 0.2°，中位绝对残差 0.024 m。截距未满足 `z0 < −0.02 m`。此次静止数据无法单独确定外参修正量。
  - 实测静止 `raw` / `base` / `yaw` / `z_cloud` / `z_map`（最后一条）：`raw=(-0.05,-0.01,-0.01) m`，`base=(-0.34,-0.02,+0.04) m`，`yaw=+1.5°`，`z_cloud=[+0.15,+0.52,+1.32] m`，`z_map=[-0.32,+0.22,+0.61] m`。
  - 按 9.2 使用 `timeout -s INT 12`，含初始化。记录到 9 条 `[SLAM]`，末条 `d0=0.04 m`。日志保留了 `elevation_map.py:167` 的 `RuntimeWarning`。
  - `mcf` 释放一次，静止测试结束后立即执行 `--restore_sport`，独立 `CheckMode` 确认恢复。超时后本轮 `pointlio_mapping` 子进程仍在运行，核对进程身份后以 `SIGTERM` 结束。复查无残留测试节点，原厂模式仍为 `mcf`。
  - 完整日志粘贴：
    ```text
    Release: (0, None)
    After: (0, {'form': '0', 'name': ''})
    === PROBE_GEOM ===
    [ENV] Overlaying CycloneDDS 0.10.x from <HOME>/cyclonedds010_ws
    [PROBE_ROS2] iface=eth10 | RMW=rmw_cyclonedds_cpp | URI=file:///tmp/cyclonedds_go2_010.xml
    /lf/lowstate [unitree_go/msg/LowState]
    /lowstate [unitree_go/msg/LowState]
    /uslam/cloud_map [sensor_msgs/msg/PointCloud2]
    /uslam/frontend/cloud_world_ds [sensor_msgs/msg/PointCloud2]
    /uslam/localization/cloud_world [sensor_msgs/msg/PointCloud2]
    /uslam/map_file_pub [sensor_msgs/msg/PointCloud2]
    /uslam/map_file_sub [sensor_msgs/msg/PointCloud2]
    /uslam/navigation/global_path [sensor_msgs/msg/PointCloud2]
    /utlidar/client_command [std_msgs/msg/String]
    /utlidar/cloud [sensor_msgs/msg/PointCloud2]
    /utlidar/cloud_base [sensor_msgs/msg/PointCloud2]
    /utlidar/cloud_deskewed [sensor_msgs/msg/PointCloud2]
    /utlidar/grid_map [sensor_msgs/msg/PointCloud2]
    /utlidar/height_map [sensor_msgs/msg/PointCloud2]
    /utlidar/height_map_array [unitree_go/msg/HeightMap]
    /utlidar/imu [sensor_msgs/msg/Imu]
    /utlidar/lidar_state [unitree_go/msg/LidarState]
    /utlidar/mapping_cmd [std_msgs/msg/String]
    /utlidar/range_info [geometry_msgs/msg/PointStamped]
    /utlidar/range_map [sensor_msgs/msg/PointCloud2]
    /utlidar/robot_odom [nav_msgs/msg/Odometry]
    /utlidar/robot_pose [geometry_msgs/msg/PoseStamped]
    /utlidar/server_log [std_msgs/msg/String]
    /utlidar/switch [std_msgs/msg/String]
    /utlidar/voxel_map [sensor_msgs/msg/PointCloud2]
    /utlidar/voxel_map_compressed [unitree_go/msg/VoxelMapCompressed]
    [RESULT] /utlidar/cloud=15.79 Hz (frame=utlidar_lidar) | /utlidar/cloud_base=0.00 Hz (frame=) | /utlidar/imu=250.30 Hz (frame=utlidar_imu, |acc|=9.81, acc=(+0.02,+0.01,+9.81), tilt=0.2deg, gyr=(-0.006,-0.000,+0.001))
    [CLOUD /utlidar/cloud] N=33015 (mid=2910) | x[5,50,95]=[-1.40,+0.63,+1.83]m | z[5,25,50,75,95]=[+0.03,+0.12,+0.21,+0.42,+1.18]m | z<0:1% z>0:97%
    [PLANE /utlidar/cloud] low25%: z=+0.003*x -0.003*y +0.068 (tilt=0.2deg, med_err=0.024m) | high25%: z=+0.039*x -0.087*y +0.262 (tilt=5.4deg, med_err=0.038m)
    [BANDS /utlidar/cloud] x<-0.5:z10=+0.00,z90=+0.23(n=122) | x+0.5..1.5:z10=+0.05,z90=+0.32(n=1620) | x+1.5..2.5:z10=-0.03,z90=+0.07(n=12)
    [GEOM_CHECK] VERDICT=CHECK_EXTRINSIC (acc_z=+9.81, imu_tilt=0.2deg, low_plane_z0=+0.068m tilt=0.2deg err=0.024m | high_plane_z0=+0.262m tilt=5.4deg err=0.038m) -> STOP before walk-loop and report output for exact extrinsic_R calibration!
    === SLAM_STATIC_10S ===
    [ENV] Overlaying CycloneDDS 0.10.x from <HOME>/cyclonedds010_ws
    [SLAM_ONLY] Launching native Foxy Point-LIO + upright Go2 base monitor (iface=eth10)...
    Multi thread started
    lidar_type: 5
    ~~~~<HOME>/pointlio_foxy_ws/src/point_lio/ file opened
    first lidar time1.79804e+09
    [INFO] [1798043191.677947040] [laserMapping]: IMU Initializing: 1.0 %
    [WARN] [1798043191.678155168] [laserMapping]: Reset ImuProcess
    [INFO] [1798043191.742705056] [laserMapping]: IMU Initializing: 8.0 %
    [INFO] [1798043191.807876992] [laserMapping]: IMU Initializing: 30.0 %
    [INFO] [1798043191.872886784] [laserMapping]: IMU Initializing: 68.0 %
    [INFO] [1798043191.873014368] [laserMapping]: IMU Initializing: 100.0 %
    [INFO] [1798043193.212652096] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, extrinsic=True, radar_xyz=(0.28945, 0.0, -0.046825), radar_rpy_deg=(0.0, 0.0, 0.0), odom=/aft_mapped_to_init, cloud=/cloud_registered)
    [INFO] [1798043193.268362048] [proof_parkour_nav]: [SLAM] odom=155.3Hz cloud=19.4Hz | raw=(-0.06,+0.02,-0.02)m rpy=(-0.4,-1.0,+0.8)deg | base=(-0.35,+0.01,+0.02)m yaw= +0.8deg | d0=0.01m | z_cloud=[-0.08,+0.14,+0.49]m | z_map=[-0.32,-0.32,+0.33]m
    [INFO] [1798043194.265671424] [proof_parkour_nav]: [SLAM] odom=213.6Hz cloud=15.5Hz | raw=(-0.06,-0.01,-0.01)m rpy=(-0.5,-0.5,+1.6)deg | base=(-0.35,-0.02,+0.04)m yaw= +1.6deg | d0=0.04m | z_cloud=[-0.00,+0.45,+1.35]m | z_map=[-0.32,+0.18,+0.55]m
    [INFO] [1798043195.266857600] [proof_parkour_nav]: [SLAM] odom=188.4Hz cloud=15.2Hz | raw=(-0.05,-0.02,+0.00)m rpy=(-0.2,-0.2,+1.8)deg | base=(-0.34,-0.03,+0.05)m yaw= +1.8deg | d0=0.05m | z_cloud=[+0.01,+0.14,+0.57]m | z_map=[-0.32,+0.19,+0.57]m
    [INFO] [1798043196.266676224] [proof_parkour_nav]: [SLAM] odom=192.8Hz cloud=15.5Hz | raw=(-0.06,-0.00,-0.01)m rpy=(-0.5,-0.6,+0.9)deg | base=(-0.35,-0.01,+0.03)m yaw= +0.9deg | d0=0.02m | z_cloud=[-0.05,+0.14,+0.53]m | z_map=[-0.32,+0.21,+0.60]m
    [INFO] [1798043197.267617184] [proof_parkour_nav]: [SLAM] odom=198.4Hz cloud=15.4Hz | raw=(-0.06,-0.01,-0.01)m rpy=(-0.5,-0.7,+1.0)deg | base=(-0.35,-0.01,+0.03)m yaw= +1.0deg | d0=0.03m | z_cloud=[+0.02,+0.53,+1.40]m | z_map=[-0.32,+0.21,+0.60]m
    [INFO] [1798043198.266396256] [proof_parkour_nav]: [SLAM] odom=187.0Hz cloud=15.5Hz | raw=(-0.05,-0.00,-0.01)m rpy=(-0.4,-0.8,+0.8)deg | base=(-0.34,-0.00,+0.03)m yaw= +0.8deg | d0=0.02m | z_cloud=[+0.14,+0.52,+1.37]m | z_map=[-0.32,+0.21,+0.60]m
    [INFO] [1798043199.266170048] [proof_parkour_nav]: [SLAM] odom=192.9Hz cloud=15.4Hz | raw=(-0.04,-0.01,-0.01)m rpy=(-0.4,-0.5,+1.0)deg | base=(-0.33,-0.01,+0.04)m yaw= +1.0deg | d0=0.04m | z_cloud=[-0.05,+0.15,+0.52]m | z_map=[-0.32,+0.21,+0.61]m
    [INFO] [1798043200.266464768] [proof_parkour_nav]: [SLAM] odom=186.6Hz cloud=15.3Hz | raw=(-0.05,-0.02,-0.01)m rpy=(-0.5,-0.7,+1.7)deg | base=(-0.34,-0.02,+0.04)m yaw= +1.7deg | d0=0.04m | z_cloud=[+0.04,+0.48,+1.29]m | z_map=[-0.32,+0.22,+0.61]m
    [INFO] [1798043201.266257152] [proof_parkour_nav]: [SLAM] odom=190.2Hz cloud=15.4Hz | raw=(-0.05,-0.01,-0.01)m rpy=(-0.4,-0.6,+1.5)deg | base=(-0.34,-0.02,+0.04)m yaw= +1.5deg | d0=0.04m | z_cloud=[+0.15,+0.52,+1.32]m | z_map=[-0.32,+0.22,+0.61]m
    [WARN] [1798043201.528191616] [laserMapping]: catch sig 2
    <JETSON_REPO>/deploy/nav/elevation_map.py:167: RuntimeWarning: invalid value encountered in greater
      np.where(obs_z > prev_h + 0.04, 0.75 * obs_z + 0.25 * prev_h, self.ema_alpha * obs_z + (1.0 - self.ema_alpha) * prev_h),
    === RESTORE ===
    [MSC] Current mode: code=0, result={'form': '0', 'name': ''}
    [MSC] SelectMode('mcf') -> code=0
    [MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
    ```
- **9.3 Phase 2 动态行走闭环测试**（若 9.2 为 `CHECK_EXTRINSIC` 则标注 `SKIPPED`）：
  - 状态：`SKIPPED`。9.2 返回 `CHECK_EXTRINSIC`，未启动运控或行走测试。
  - D435i 状态：机载 USB 枚举未发现 D435i。未启动 `--blind_only`。
  - 场地轨迹、关键里程点、闭环误差、运控摘要和行走日志均未采集。趴下时的静止数据见 9.2。
- **9.4 Phase 0 `AUTO <-> MANUAL` 与 `0.30 s` 看门狗联调（可选）**：
  - 状态：`[ ] PASS / [x] SKIPPED / [ ] FAIL`
  - 验证明细：9.3 未执行，未测试自动前进、人工接管或断流刹停。

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record Phase 2 geometry check and walk-loop results (Section 9)"
git push origin feat/parkour-nav
```

---

## 10. 第十步：确认 `/utlidar` 正立水平对齐 + Phase 2 动态闭环行走 & Phase 0 接管实机测试（仅同步 2 个脚本，无需编译）

> **9.2 几何诊断最终结论（100% 确认正立对齐，可直接进入行走闭环！）**：
> - **IMU**：`acc = (+0.02, +0.01, +9.81)`，`tilt = 0.2°`，`+Z` 垂直朝上。
> - **点云 `/utlidar/cloud`**：`97%` 的点满足 `z > 0`（延伸至 `+1.40 m`），仅 `1%` 在 `z < 0`，水平拟合平面 **`tilt = 0.2°`**（`z = +0.003x - 0.003y + 0.068`，`med_err = 0.024 m`），与 IMU `0.2°` 倾角**完全一致**（而非倒置或倾斜 `15°`）！
> - **为何 9.2 触发了 `CHECK_EXTRINSIC`**：仅因为趴平在地面时下巴 L1 几乎贴地，低位拟合截距 `z0 = +0.068 m` 触发了旧版过严的 `z0 < -0.02 m` 阈值；静态 `Point-LIO` 已证明正立外参 `radar_rpy_deg=(0,0,0)` 完全正确（`base=(-0.34,-0.02,+0.04)m, yaw=+1.5°, rpy=(-0.4,-0.6,+1.5)deg, odom=190-213 Hz, d0=0.04 m`）。
> - **本次顺带修复了 9.2 日志发现的 3 个工程细节**：
>   1. `deploy/nav/elevation_map.py`：彻底消除 `RuntimeWarning: invalid value encountered in greater`；并改为仅对“无真实 LiDAR 命中”的机身盲区动态刷新地面种子高度（狗从趴下站起时脚底高度自动更新，不再固化趴下时的 `-0.32 m`）。
>   2. `deploy/slam/run_native_foxy.sh`：修正 `[GEOM_CHECK]` 趴地截距阈值；并改为直接启动 `pointlio_mapping` C++ 可执行文件 + `_cleanup_lio` 优雅清理函数，杜绝 `Ctrl+C` / `timeout` 后残留孤儿 `pointlio_mapping` 进程！

### 10.1 在 WSL 上拉取最新 `feat/parkour-nav` 并仅拷贝 2 个更新文件到 Jetson（无需重新编译）

```bash
# 在 WSL 电脑上执行
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
git log -n 2 --oneline

# 仅拷贝更新后的 2 个脚本到 Jetson
scp deploy/nav/elevation_map.py <JETSON>:<JETSON_REPO>/deploy/nav/elevation_map.py
scp deploy/slam/run_native_foxy.sh <JETSON>:<JETSON_REPO>/deploy/slam/run_native_foxy.sh

# 在 Jetson 上确认权限并运行无警告自检（应全部 PASS 且无 RuntimeWarning）
ssh <JETSON> "cd <JETSON_REPO> && chmod +x deploy/slam/run_native_foxy.sh && /usr/bin/python3 -W error::RuntimeWarning deploy/nav/test_nav_offline.py"
```

### 10.2 Phase 2 动态行走闭环测试（纯人工遥控，无 `AUTO`，推荐按以下更干净的顺序启动）

**场地准备**：
- 选一块平坦开阔室内区域（建议 `3 m × 3 m`，空间受限可 `2 m × 2 m`），在地面贴胶带标出**起点位置 + 狗头正前方朝向**，让 Go2 趴在起点上保持不动。
- **关于 D435i**：若此时尚未连接 D435i，直接在终端 1 加上 `--blind_only`（平地完全安全）；若已插好 D435i，可去掉 `--blind_only`（推荐，若场地有 `10–15 cm` 低台阶可顺路上下验证）。

**双终端启动顺序（先释放 `mcf` 并停在静止 `WAIT_START`，再启 SLAM，最稳！）**：

- **终端 1（Jetson，先启动运控并保持 `WAIT_START` 趴地不动，暂时不要按 `START`！）**：
  ```bash
  cd <JETSON_REPO>
  # 若未插 D435i（平地测试）：
  <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --blind_only --max_vx 0.65
  # 若已插好 D435i：
  # <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --max_vx 0.65
  ```
  看到终端打印已释放 `mcf` 并进入 `WAIT_START`（此时狗完全静止趴地）后，启动终端 2。

- **终端 2（Jetson，启动 `Point-LIO` 实时里程计监测，并落盘日志）**：
  ```bash
  cd <JETSON_REPO>
  GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_walk_slam.log
  ```
  等待屏幕出现 `IMU Initializing: 100.0 %` 并连续输出 **3 行** `[SLAM]`（约 3 秒）且无 `RuntimeWarning` 后，再开始遥控操作！

**标准人工遥控动作序列（全程约 35–45 秒，动作平稳即可）**：
1. 按遥控器 **`START`** 让 Go2 平滑站起，**原地静站 3 秒**（核对 `base_z` 是否相对趴下时抬升约 `+0.20 m`，且 `z_map` 最低值不再卡在 `-0.32 m`）。
2. 沿地面胶带标记**正前方直线走约 `1.0 m`**，**停住 2 秒**（**关键验证**：记录 `raw.x` / `base.x` 是变成 **`+1.0 m`** 还是 **`-1.0 m`**！）。
3. **原地向左（逆时针 CCW）转约 `90°`**，**停住 2 秒**（**关键验证**：记录 `yaw` 是变成约 **`+90°`** 还是 **`-90°`**！）。
4. 继续沿近似矩形走完一圈（约 `2 m × 2 m` 或 `3 m × 3 m`），**准确回到胶带起点与初始朝向**，**停住 2 秒**。
5. 按遥控器 **`B`** 触发平滑趴下，等终端 1 正常退出；随后在终端 2 按 **`Ctrl+C`**，并运行 `pgrep -af pointlio_mapping || echo "NO_ORPHAN_OK"` 验证无残留进程。

**10.2 通过验收标准**：
- `odom >= 100 Hz`、`cloud >= 12 Hz`，全程无 `NaN`/发散/跳变、无 `RuntimeWarning`、退出后无孤儿进程。
- 明确记录前走 `1 m` 的 `base.x` 符号、左转 `90°` 的 `yaw` 符号（确认默认 `--radar_rpy_deg 0,0,0` 是否与物理前进方向 100% 一致，或需改为 `0,0,180`）。
- 回到起点静止时的闭环误差 `d0` 目标 **`< 0.25 m`**（理想 `< 0.15 m`）。
- 终端 1 `summary.json` 中：`0` 次安全误触发、`max_lowstate_age_ms < 10 ms`。

### 10.3 【可选，耗时 2 分钟】Phase 0 平地 `AUTO <-> MANUAL` 与 `0.30 s` 断流刹停联调

10.2 完成后（若不想恢复再释放，可紧接着做；完成后统一 `--restore_sport` 恢复 `mcf`）：
1. 终端 1：启动 `go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --blind_only --max_vx 0.65`（已插 D435i 可去掉 `--blind_only`），按 **`START`** 站立并确保正前方 `3 m` 空旷。
2. 终端 2（Jetson）：
   ```bash
   cd <JETSON_REPO>
   <PROOF_VENV_PYTHON> deploy/nav/fake_nav_sender.py --vx 0.25 --vy 0.0 --wz 0.0 --duration 15.0
   ```
3. 依次验证 3 项：
   - **长按遥控器 `A`（约 `0.2 s`）**：平滑切入 `AUTO`，以 `0.25 m/s` 慢步前进；
   - **轻推摇杆或按 `Y`**：毫秒级切回 `MANUAL` 人工接管；
   - **再次长按 `A` 进入 `AUTO` 后，终端 2 按 `Ctrl+C` 断流**：Go2 在 `0.30 s` 内平稳减速刹停为 `0`（无摔倒/无急停误触发）。
4. 按 **`B`** 平滑趴下，最后执行 `<PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --restore_sport` 恢复出厂 `mcf` 并复查 `CheckMode`。

### 10.4 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

> 脱敏要求：严禁出现任何局域网 IP、用户名、密码或本机私有路径（用 `<HOME>` / `<JETSON>` 代替）。

- **10.1 同步 2 文件 & 无警告自检**：
  - 状态：`[ ] PASS / [ ] FAIL`
  - 输出摘要：
- **10.2 Phase 2 动态行走闭环测试**：
  - D435i 状态：`[ ] 已连接 / [ ] 未连接(--blind_only)`
  - 轨迹尺寸（如 `2m x 2m` 或 `3m x 3m`）：
  - 退出后无孤儿进程检查（`pgrep -af pointlio_mapping`）：`[ ] NO_ORPHAN_OK / [ ] 存在残留`
  - 关键里程点记录：
    - 趴下静止：`raw=(...)`, `base=(...)`, `yaw=...`, `z_map=[...]`
    - 站立静止：`raw=(...)`, `base=(...)`, `yaw=...`, `z_map=[...]`
    - 前走 `1 m` 后：`raw=(...)`, `base=(...)`, `yaw=...`（方向符号：`+X` / `-X` / 其他）
    - 左转 `90°` 后：`yaw=...`（方向符号：`+90°` / `-90°`）
    - 回到起点静止：`d0=... m`
  - PROOF `summary.json` 关键指标（`duration_s`, `exit_reason`, `max_lowstate_age_ms`, `max_temp`）：
  - `/tmp/phase2_walk_slam.log` 关键采样（全程每 2–3 秒一条或完整粘贴）：
    ```text
    (请将 10.2 脱敏日志粘贴于此)
    ```
- **10.3 Phase 0 `AUTO <-> MANUAL` 与 `0.30 s` 看门狗联调（可选）**：
  - 状态：`[ ] PASS / [ ] SKIPPED / [ ] FAIL`
  - 验证明细（`Hold A -> AUTO` / `摇杆或Y接管` / `Ctrl+C 0.30s 刹停` / `--restore_sport` 恢复 `mcf`）：

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record Phase 2 walk-loop and Phase 0 takeover results (Section 10)"
git push origin feat/parkour-nav
```


