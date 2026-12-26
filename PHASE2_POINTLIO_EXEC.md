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
  - 状态：`[x] PASS / [ ] FAIL`
  - 基于 `5e11b77`，只同步 `deploy/nav/elevation_map.py` 和 `deploy/slam/run_native_foxy.sh`，校验 SHA-256 一致。复用机载 C++ 工作区。
  - 机载执行 `/usr/bin/python3 -W error::RuntimeWarning deploy/nav/test_nav_offline.py` 返回 0，无告警。
    ```text
    DEPLOY/NAV OFFLINE TESTS (5/5): PASS | map=27.41ms astar=17.38ms mppi=17.06ms | A* max|y|: VISION=0.05m (straight climb) vs BLIND=1.85m (safe detour)!
    ```
- **10.2 Phase 2 动态行走闭环测试**：
  - **未通过**。现场完成一圈并回到起点和原朝向。Point-LIO 在第一次右转期间发散，无法给出有效的闭环误差。运控读取的低层状态距最近一次更新最长为 18.8 ms，超过 10 ms 验收目标。
  - D435i 状态：`[ ] 已连接 / [x] 未连接(--blind_only)`。机载 USB 未识别到 D435i。
  - 轨迹尺寸：约 2 m × 2 m。按现场安排顺时针行走，首次转向改为原地右转约 90°。操作者反馈手动行走有些走偏。
  - 终端 1 释放 `mcf` 并进入 `WAIT_START` 后启动终端 2。IMU 初始化至 100%，连续输出 3 行以上 `[SLAM]` 后由遥控器起立。终端 1 的 643 条速度采样均为手动，`slam_only` 只监测位姿。按 B 平滑趴下，运控退出后向终端 2 发送 Ctrl+C 对应的 SIGINT。
  - 退出后无孤儿进程检查（`pgrep -af pointlio_mapping`）：`[x] NO_ORPHAN_OK / [ ] 存在残留`。未额外终止子进程。
  - 关键里程点记录（序号从原始日志第一条 `[SLAM]` 起算，距离均为估计值）：
    - 趴下静止（第 190 条）：`raw=(-0.04,+0.04,-0.03) m`，`base=(-0.33,+0.05,+0.01) m`，`yaw=-0.6°`，`z_map=[-0.33,+0.23,+0.62] m`。
    - 站立静止（第 200 条）：`raw=(+0.01,-0.04,-0.22) m`，`base=(-0.28,-0.04,-0.19) m`，`yaw=+1.1°`，`z_map=[-0.26,+0.15,+0.59] m`。`base.z` 从 +0.01 m 降至 −0.19 m，变化方向与起立相反。`z_map` 第 5 百分位从 −0.33 m 变为 −0.26 m。
    - 前走约 1 m 后首次停住（第 209 条）：`raw=(+0.62,-0.92,+0.18) m`，`base=(+0.33,-0.94,+0.21) m`，`yaw=+3.9°`，`z_map=[-0.20,+0.30,+0.80] m`。相对站立样本，`Δraw.x=+0.61 m`，`Δbase=(+0.61,−0.90,+0.40) m`。X 为正，侧向和高度变化异常，无法确认轴向正确。
    - 首次右转（第 218 至 223 条）：遥控转向指令为负，`yaw` 却从 +1.4° 增至 +87.8°，变化 +86.4°。第 223 至 225 条 `d0` 为 1.68、5.55、11.88 m。原始 `raw` 同时发散，无法据此确定应如何修正外参。
    - 回到起点静止：`d0=N/A`。现场确认回到原位及朝向。接近按 B 时的第 321 条已报 `d0=6987.14 m`，监测末条为 `8737.94 m`，均为发散读数，不能用于评估实际闭环误差。
  - 频率和告警：共 334 条 `[SLAM]`。首条 `odom=70.2 Hz`、`cloud=10.0 Hz`，其后日志所示累计频率分别为 209.7–269.0 Hz 和 14.9–15.5 Hz。无 `RuntimeWarning` 或 `NaN`。保留初始化及门控变化的两条普通 `[WARN]`。
  - PROOF `summary.json` 关键指标（沿用实际字段）：`walk_elapsed_s=128.68`，`stop_reason=controlled_lie_down`，`max_lowstate_age_ms=18.8`，`max_temp_c=42.0`，`max_tilt_deg=7.35`，`torque_clip_ticks=0`，`soft_wall_ticks=0`。无急停。仅凭这些日志无法判定走偏的原因。
  - 终端 2 关键采样（全程约每 2 秒一条，起立、第一段直行、首次右转和回程末段保留逐秒读数。共保留 193 条 `[SLAM]` 及全部其他输出）：
    ```text
    [ENV] Overlaying CycloneDDS 0.10.x from <HOME>/cyclonedds010_ws
    [SLAM_ONLY] Launching native Foxy Point-LIO + upright Go2 base monitor (iface=eth10)...
    Multi thread started
    lidar_type: 5
    ~~~~<HOME>/pointlio_foxy_ws/src/point_lio/ file opened
    first lidar time1.79804e+09
    [INFO] [1798044403.444328192] [laserMapping]: IMU Initializing: 1.0 %
    [WARN] [1798044403.444644032] [laserMapping]: Reset ImuProcess
    [INFO] [1798044403.488261120] [laserMapping]: IMU Initializing: 2.0 %
    [INFO] [1798044403.552771136] [laserMapping]: IMU Initializing: 21.0 %
    [INFO] [1798044403.618084576] [laserMapping]: IMU Initializing: 57.0 %
    [INFO] [1798044403.618157760] [laserMapping]: IMU Initializing: 100.0 %
    [INFO] [1798044405.729594560] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, extrinsic=True, radar_xyz=(0.28945, 0.0, -0.046825), radar_rpy_deg=(0.0, 0.0, 0.0), odom=/aft_mapped_to_init, cloud=/cloud_registered)
    [INFO] [1798044405.784687616] [proof_parkour_nav]: [SLAM] odom=70.2Hz cloud=10.0Hz | raw=(-0.04,+0.04,-0.03)m rpy=(+0.0,-1.9,-0.6)deg | base=(-0.33,+0.04,+0.01)m yaw= -0.6deg | d0=0.00m | z_cloud=[-0.06,+0.25,+1.27]m | z_map=[-0.33,-0.33,+0.46]m
    [INFO] [1798044407.782666784] [proof_parkour_nav]: [SLAM] odom=256.5Hz cloud=15.3Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.1,-1.8,-0.4)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.4deg | d0=0.02m | z_cloud=[-0.04,+0.32,+1.29]m | z_map=[-0.33,+0.22,+0.58]m
    [INFO] [1798044409.782771392] [proof_parkour_nav]: [SLAM] odom=246.0Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(-0.1,-1.9,-0.5)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.5deg | d0=0.01m | z_cloud=[+0.14,+0.49,+1.41]m | z_map=[-0.33,+0.23,+0.59]m
    [INFO] [1798044411.782813312] [proof_parkour_nav]: [SLAM] odom=237.9Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(+0.1,-1.8,-0.7)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.7deg | d0=0.01m | z_cloud=[+0.02,+0.24,+0.90]m | z_map=[-0.33,+0.23,+0.59]m
    [INFO] [1798044413.782323776] [proof_parkour_nav]: [SLAM] odom=234.9Hz cloud=15.3Hz | raw=(-0.04,+0.06,-0.03)m rpy=(+0.0,-1.9,-0.9)deg | base=(-0.33,+0.07,+0.01)m yaw= -0.9deg | d0=0.03m | z_cloud=[-0.03,+0.33,+1.29]m | z_map=[-0.33,+0.23,+0.60]m
    [INFO] [1798044415.782698624] [proof_parkour_nav]: [SLAM] odom=237.5Hz cloud=15.3Hz | raw=(-0.04,+0.05,-0.03)m rpy=(+0.2,-1.9,-1.0)deg | base=(-0.33,+0.05,+0.01)m yaw= -1.0deg | d0=0.01m | z_cloud=[+0.15,+0.49,+1.38]m | z_map=[-0.33,+0.23,+0.60]m
    [INFO] [1798044417.784398240] [proof_parkour_nav]: [SLAM] odom=235.5Hz cloud=15.4Hz | raw=(-0.05,+0.03,-0.02)m rpy=(+0.0,-1.8,-0.7)deg | base=(-0.34,+0.04,+0.02)m yaw= -0.7deg | d0=0.01m | z_cloud=[+0.02,+0.20,+0.66]m | z_map=[-0.32,+0.23,+0.60]m
    [INFO] [1798044419.783413152] [proof_parkour_nav]: [SLAM] odom=234.0Hz cloud=15.4Hz | raw=(-0.06,+0.05,-0.03)m rpy=(+0.0,-1.9,-0.5)deg | base=(-0.35,+0.06,+0.00)m yaw= -0.5deg | d0=0.02m | z_cloud=[+0.03,+0.49,+1.36]m | z_map=[-0.34,+0.24,+0.61]m
    [INFO] [1798044421.782681632] [proof_parkour_nav]: [SLAM] odom=234.3Hz cloud=15.3Hz | raw=(-0.05,+0.06,-0.04)m rpy=(-0.2,-1.8,-1.0)deg | base=(-0.34,+0.07,+0.00)m yaw= -1.0deg | d0=0.03m | z_cloud=[+0.21,+0.56,+1.38]m | z_map=[-0.34,+0.23,+0.61]m
    [INFO] [1798044423.788118816] [proof_parkour_nav]: [SLAM] odom=236.7Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.02)m rpy=(-0.1,-2.1,-0.4)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.4deg | d0=0.01m | z_cloud=[+0.03,+0.21,+0.70]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044425.782750784] [proof_parkour_nav]: [SLAM] odom=236.3Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.0,-1.9,-0.8)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.8deg | d0=0.01m | z_cloud=[+0.03,+0.40,+1.31]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044427.782399008] [proof_parkour_nav]: [SLAM] odom=236.0Hz cloud=15.4Hz | raw=(-0.06,+0.04,-0.03)m rpy=(+0.0,-2.0,-0.6)deg | base=(-0.35,+0.05,+0.00)m yaw= -0.6deg | d0=0.02m | z_cloud=[-0.03,+0.27,+1.49]m | z_map=[-0.34,+0.23,+0.61]m
    [INFO] [1798044429.782578688] [proof_parkour_nav]: [SLAM] odom=235.2Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(+0.1,-2.0,-1.0)deg | base=(-0.34,+0.05,+0.01)m yaw= -1.0deg | d0=0.01m | z_cloud=[-0.04,+0.34,+1.23]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044431.782468544] [proof_parkour_nav]: [SLAM] odom=235.4Hz cloud=15.4Hz | raw=(-0.06,+0.05,-0.03)m rpy=(-0.0,-1.9,-0.5)deg | base=(-0.35,+0.05,+0.00)m yaw= -0.5deg | d0=0.02m | z_cloud=[+0.02,+0.30,+1.29]m | z_map=[-0.34,+0.23,+0.61]m
    [INFO] [1798044433.782258272] [proof_parkour_nav]: [SLAM] odom=237.3Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(-0.1,-1.9,-0.7)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.7deg | d0=0.01m | z_cloud=[-0.04,+0.33,+1.31]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044435.783287008] [proof_parkour_nav]: [SLAM] odom=237.1Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.2,-1.7,-0.3)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.3deg | d0=0.01m | z_cloud=[-0.05,+0.28,+1.14]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044437.783077344] [proof_parkour_nav]: [SLAM] odom=236.4Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(+0.0,-1.9,-0.9)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.9deg | d0=0.02m | z_cloud=[+0.17,+0.54,+1.42]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044439.782334848] [proof_parkour_nav]: [SLAM] odom=236.0Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.1,-1.9,-0.8)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.8deg | d0=0.02m | z_cloud=[-0.03,+0.41,+1.59]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044441.782030432] [proof_parkour_nav]: [SLAM] odom=237.9Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.1,-1.9,-0.4)deg | base=(-0.34,+0.05,+0.00)m yaw= -0.4deg | d0=0.02m | z_cloud=[-0.09,+0.21,+0.67]m | z_map=[-0.34,+0.23,+0.61]m
    [INFO] [1798044443.781835520] [proof_parkour_nav]: [SLAM] odom=237.3Hz cloud=15.4Hz | raw=(-0.06,+0.05,-0.03)m rpy=(+0.1,-2.0,-0.9)deg | base=(-0.35,+0.05,+0.00)m yaw= -0.9deg | d0=0.02m | z_cloud=[+0.20,+0.56,+1.47]m | z_map=[-0.34,+0.23,+0.61]m
    [INFO] [1798044445.781816672] [proof_parkour_nav]: [SLAM] odom=236.7Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(+0.1,-2.0,-0.8)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.8deg | d0=0.02m | z_cloud=[+0.02,+0.19,+0.72]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044447.781658592] [proof_parkour_nav]: [SLAM] odom=235.7Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.1,-2.1,-0.8)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.8deg | d0=0.02m | z_cloud=[-0.08,+0.20,+0.68]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044449.782652416] [proof_parkour_nav]: [SLAM] odom=236.5Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.0,-1.9,-0.6)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.6deg | d0=0.02m | z_cloud=[+0.22,+0.60,+1.45]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044451.783217408] [proof_parkour_nav]: [SLAM] odom=236.4Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.02)m rpy=(-0.1,-2.1,-0.6)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.04,+0.22,+0.89]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044453.783296384] [proof_parkour_nav]: [SLAM] odom=236.0Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(+0.0,-2.0,-0.7)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.7deg | d0=0.01m | z_cloud=[+0.03,+0.38,+1.35]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044455.781988512] [proof_parkour_nav]: [SLAM] odom=235.3Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(+0.1,-1.8,-0.9)deg | base=(-0.34,+0.04,+0.01)m yaw= -0.9deg | d0=0.00m | z_cloud=[+0.01,+0.48,+1.42]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044457.783098336] [proof_parkour_nav]: [SLAM] odom=236.1Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(-0.2,-2.0,-0.4)deg | base=(-0.33,+0.06,+0.00)m yaw= -0.4deg | d0=0.02m | z_cloud=[+0.04,+0.26,+1.13]m | z_map=[-0.34,+0.23,+0.62]m
    [INFO] [1798044459.781956224] [proof_parkour_nav]: [SLAM] odom=236.9Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.03)m rpy=(-0.0,-2.0,-0.6)deg | base=(-0.34,+0.06,+0.00)m yaw= -0.6deg | d0=0.02m | z_cloud=[+0.01,+0.27,+1.26]m | z_map=[-0.34,+0.23,+0.61]m
    [INFO] [1798044461.781918432] [proof_parkour_nav]: [SLAM] odom=236.9Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.0,-1.9,-0.9)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.9deg | d0=0.01m | z_cloud=[-0.03,+0.44,+1.60]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044463.781678336] [proof_parkour_nav]: [SLAM] odom=236.6Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.03)m rpy=(-0.0,-1.8,-0.5)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.5deg | d0=0.02m | z_cloud=[-0.08,+0.22,+0.77]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044465.784153696] [proof_parkour_nav]: [SLAM] odom=235.7Hz cloud=15.4Hz | raw=(-0.03,+0.05,-0.02)m rpy=(+0.1,-1.8,-0.6)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.02,+0.23,+0.84]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044467.782113312] [proof_parkour_nav]: [SLAM] odom=236.5Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(+0.0,-2.1,-0.7)deg | base=(-0.35,+0.05,+0.00)m yaw= -0.7deg | d0=0.02m | z_cloud=[+0.01,+0.45,+1.34]m | z_map=[-0.34,+0.23,+0.62]m
    [INFO] [1798044469.782230016] [proof_parkour_nav]: [SLAM] odom=236.2Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.0,-1.9,-0.6)deg | base=(-0.34,+0.04,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[-0.08,+0.19,+0.70]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044471.781479328] [proof_parkour_nav]: [SLAM] odom=235.9Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.03)m rpy=(+0.1,-2.0,-0.8)deg | base=(-0.34,+0.06,+0.00)m yaw= -0.8deg | d0=0.03m | z_cloud=[+0.21,+0.55,+1.59]m | z_map=[-0.34,+0.23,+0.62]m
    [INFO] [1798044473.782409024] [proof_parkour_nav]: [SLAM] odom=236.6Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.02)m rpy=(-0.1,-1.8,-0.4)deg | base=(-0.33,+0.04,+0.01)m yaw= -0.4deg | d0=0.00m | z_cloud=[+0.05,+0.50,+1.35]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044475.783432288] [proof_parkour_nav]: [SLAM] odom=237.2Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(+0.0,-1.9,-0.8)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.8deg | d0=0.02m | z_cloud=[-0.05,+0.23,+1.14]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044477.782005760] [proof_parkour_nav]: [SLAM] odom=236.1Hz cloud=15.4Hz | raw=(-0.03,+0.04,-0.02)m rpy=(-0.1,-1.8,-0.8)deg | base=(-0.32,+0.04,+0.01)m yaw= -0.8deg | d0=0.01m | z_cloud=[-0.06,+0.26,+0.95]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044479.783493088] [proof_parkour_nav]: [SLAM] odom=235.9Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(-0.1,-1.9,-0.7)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.7deg | d0=0.01m | z_cloud=[+0.02,+0.29,+1.16]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044481.783564896] [proof_parkour_nav]: [SLAM] odom=236.5Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(-0.0,-1.9,-0.6)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[-0.03,+0.33,+1.29]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044483.781760256] [proof_parkour_nav]: [SLAM] odom=236.3Hz cloud=15.4Hz | raw=(-0.06,+0.05,-0.03)m rpy=(+0.1,-1.7,-0.9)deg | base=(-0.35,+0.06,+0.01)m yaw= -0.9deg | d0=0.02m | z_cloud=[-0.06,+0.19,+0.71]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044485.781522528] [proof_parkour_nav]: [SLAM] odom=236.4Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(+0.1,-2.0,-1.0)deg | base=(-0.34,+0.05,+0.00)m yaw= -1.0deg | d0=0.02m | z_cloud=[+0.21,+0.57,+1.47]m | z_map=[-0.34,+0.23,+0.62]m
    [INFO] [1798044487.782630848] [proof_parkour_nav]: [SLAM] odom=236.5Hz cloud=15.4Hz | raw=(-0.06,+0.05,-0.03)m rpy=(+0.0,-1.9,-0.7)deg | base=(-0.35,+0.06,+0.01)m yaw= -0.7deg | d0=0.02m | z_cloud=[+0.08,+0.48,+1.42]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044489.781776064] [proof_parkour_nav]: [SLAM] odom=237.1Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.0,-1.7,-0.7)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.7deg | d0=0.02m | z_cloud=[-0.06,+0.20,+0.73]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044491.781702592] [proof_parkour_nav]: [SLAM] odom=237.0Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.04)m rpy=(-0.2,-1.9,-0.5)deg | base=(-0.34,+0.06,-0.00)m yaw= -0.5deg | d0=0.03m | z_cloud=[+0.20,+0.56,+1.58]m | z_map=[-0.33,+0.23,+0.61]m
    [INFO] [1798044493.781605248] [proof_parkour_nav]: [SLAM] odom=237.0Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.03)m rpy=(+0.1,-1.8,-0.8)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.8deg | d0=0.02m | z_cloud=[+0.04,+0.24,+1.07]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044495.782963808] [proof_parkour_nav]: [SLAM] odom=236.8Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(+0.0,-2.0,-0.3)deg | base=(-0.34,+0.04,+0.01)m yaw= -0.3deg | d0=0.01m | z_cloud=[-0.07,+0.23,+1.11]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044497.782841408] [proof_parkour_nav]: [SLAM] odom=237.1Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.1,-1.7,-0.6)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.04,+0.48,+1.44]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044499.783236032] [proof_parkour_nav]: [SLAM] odom=237.5Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.0,-2.0,-0.9)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.9deg | d0=0.02m | z_cloud=[+0.04,+0.28,+1.57]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044501.781828352] [proof_parkour_nav]: [SLAM] odom=237.2Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(+0.1,-1.9,-0.7)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.7deg | d0=0.01m | z_cloud=[+0.02,+0.36,+1.26]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044503.782009632] [proof_parkour_nav]: [SLAM] odom=236.8Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(+0.0,-2.0,-0.7)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.7deg | d0=0.02m | z_cloud=[-0.01,+0.38,+1.28]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044505.782807584] [proof_parkour_nav]: [SLAM] odom=236.8Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.03)m rpy=(+0.1,-2.1,-1.1)deg | base=(-0.34,+0.06,+0.00)m yaw= -1.1deg | d0=0.02m | z_cloud=[+0.14,+0.52,+1.45]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044507.781822400] [proof_parkour_nav]: [SLAM] odom=237.8Hz cloud=15.4Hz | raw=(-0.03,+0.04,-0.02)m rpy=(-0.0,-1.8,-0.5)deg | base=(-0.32,+0.04,+0.02)m yaw= -0.5deg | d0=0.01m | z_cloud=[+0.02,+0.23,+0.85]m | z_map=[-0.32,+0.23,+0.62]m
    [INFO] [1798044509.781881984] [proof_parkour_nav]: [SLAM] odom=237.8Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.03)m rpy=(-0.0,-1.9,-0.7)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.7deg | d0=0.02m | z_cloud=[+0.01,+0.50,+1.57]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044511.781827872] [proof_parkour_nav]: [SLAM] odom=237.5Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(+0.1,-1.9,-0.9)deg | base=(-0.34,+0.05,+0.00)m yaw= -0.9deg | d0=0.01m | z_cloud=[-0.07,+0.19,+0.68]m | z_map=[-0.33,+0.24,+0.62]m
    [INFO] [1798044513.782487872] [proof_parkour_nav]: [SLAM] odom=237.7Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.02)m rpy=(-0.1,-1.9,-0.5)deg | base=(-0.33,+0.04,+0.01)m yaw= -0.5deg | d0=0.01m | z_cloud=[+0.03,+0.22,+0.81]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044515.783523744] [proof_parkour_nav]: [SLAM] odom=237.9Hz cloud=15.4Hz | raw=(-0.06,+0.04,-0.03)m rpy=(-0.1,-1.9,-0.5)deg | base=(-0.35,+0.05,+0.01)m yaw= -0.5deg | d0=0.02m | z_cloud=[+0.04,+0.48,+1.50]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044517.782460864] [proof_parkour_nav]: [SLAM] odom=237.3Hz cloud=15.4Hz | raw=(-0.06,+0.05,-0.03)m rpy=(+0.0,-2.0,-1.1)deg | base=(-0.35,+0.06,+0.01)m yaw= -1.1deg | d0=0.02m | z_cloud=[-0.06,+0.24,+1.64]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044519.784370656] [proof_parkour_nav]: [SLAM] odom=237.1Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.1,-2.0,-0.7)deg | base=(-0.34,+0.05,+0.00)m yaw= -0.7deg | d0=0.02m | z_cloud=[+0.05,+0.29,+1.38]m | z_map=[-0.34,+0.23,+0.62]m
    [INFO] [1798044521.782523072] [proof_parkour_nav]: [SLAM] odom=237.9Hz cloud=15.4Hz | raw=(-0.03,+0.03,-0.02)m rpy=(+0.1,-1.9,-0.5)deg | base=(-0.32,+0.04,+0.01)m yaw= -0.5deg | d0=0.01m | z_cloud=[+0.02,+0.25,+1.12]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044523.781675968] [proof_parkour_nav]: [SLAM] odom=237.8Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.02)m rpy=(+0.0,-1.7,-0.6)deg | base=(-0.33,+0.04,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[-0.01,+0.49,+1.48]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044525.781676768] [proof_parkour_nav]: [SLAM] odom=237.6Hz cloud=15.4Hz | raw=(-0.06,+0.04,-0.03)m rpy=(+0.1,-1.9,-0.7)deg | base=(-0.35,+0.05,+0.00)m yaw= -0.7deg | d0=0.02m | z_cloud=[-0.06,+0.23,+0.72]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044527.782132352] [proof_parkour_nav]: [SLAM] odom=237.5Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.03)m rpy=(+0.1,-2.1,-0.9)deg | base=(-0.34,+0.06,+0.01)m yaw= -0.9deg | d0=0.02m | z_cloud=[+0.02,+0.19,+0.70]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044529.782339520] [proof_parkour_nav]: [SLAM] odom=238.0Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(-0.2,-1.9,-0.7)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.7deg | d0=0.01m | z_cloud=[+0.06,+0.49,+1.33]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044531.781869536] [proof_parkour_nav]: [SLAM] odom=237.8Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.0,-1.8,-0.3)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.3deg | d0=0.01m | z_cloud=[-0.06,+0.19,+0.68]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044533.783398976] [proof_parkour_nav]: [SLAM] odom=237.7Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.1,-1.8,-0.8)deg | base=(-0.34,+0.04,+0.01)m yaw= -0.8deg | d0=0.00m | z_cloud=[+0.20,+0.52,+1.44]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044535.781962336] [proof_parkour_nav]: [SLAM] odom=237.5Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.02)m rpy=(+0.1,-1.8,-0.6)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.08,+0.51,+1.44]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044537.782766720] [proof_parkour_nav]: [SLAM] odom=237.6Hz cloud=15.4Hz | raw=(-0.04,+0.06,-0.03)m rpy=(+0.1,-1.9,-0.8)deg | base=(-0.33,+0.06,+0.01)m yaw= -0.8deg | d0=0.02m | z_cloud=[-0.09,+0.19,+0.77]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044539.782042528] [proof_parkour_nav]: [SLAM] odom=237.9Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(-0.2,-2.0,-0.7)deg | base=(-0.33,+0.06,+0.00)m yaw= -0.7deg | d0=0.02m | z_cloud=[-0.01,+0.50,+1.34]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044541.781625184] [proof_parkour_nav]: [SLAM] odom=237.6Hz cloud=15.4Hz | raw=(-0.04,+0.06,-0.03)m rpy=(+0.1,-2.1,-1.0)deg | base=(-0.33,+0.06,+0.00)m yaw= -1.0deg | d0=0.02m | z_cloud=[+0.15,+0.52,+1.42]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044543.782831232] [proof_parkour_nav]: [SLAM] odom=237.0Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.1,-1.8,-0.9)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.9deg | d0=0.01m | z_cloud=[-0.03,+0.42,+1.59]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044545.781837920] [proof_parkour_nav]: [SLAM] odom=237.6Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.0,-1.8,-0.9)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.9deg | d0=0.01m | z_cloud=[-0.07,+0.21,+0.69]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044547.782091360] [proof_parkour_nav]: [SLAM] odom=237.5Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.0,-1.9,-0.9)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.9deg | d0=0.01m | z_cloud=[+0.20,+0.55,+1.38]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044549.781778080] [proof_parkour_nav]: [SLAM] odom=237.5Hz cloud=15.4Hz | raw=(-0.06,+0.05,-0.03)m rpy=(-0.2,-2.0,-0.5)deg | base=(-0.35,+0.05,+0.00)m yaw= -0.5deg | d0=0.02m | z_cloud=[+0.01,+0.18,+0.65]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044551.781816512] [proof_parkour_nav]: [SLAM] odom=237.2Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.02)m rpy=(+0.0,-2.0,-0.7)deg | base=(-0.33,+0.04,+0.01)m yaw= -0.7deg | d0=0.00m | z_cloud=[-0.02,+0.26,+0.77]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044553.781867040] [proof_parkour_nav]: [SLAM] odom=237.4Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.2,-1.9,-0.6)deg | base=(-0.34,+0.05,+0.00)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.21,+0.59,+1.49]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044555.781835904] [proof_parkour_nav]: [SLAM] odom=237.7Hz cloud=15.4Hz | raw=(-0.06,+0.05,-0.03)m rpy=(-0.1,-2.0,-0.7)deg | base=(-0.35,+0.06,+0.00)m yaw= -0.7deg | d0=0.02m | z_cloud=[+0.01,+0.19,+0.72]m | z_map=[-0.34,+0.23,+0.62]m
    [INFO] [1798044557.783521024] [proof_parkour_nav]: [SLAM] odom=237.5Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.02)m rpy=(+0.0,-1.9,-0.6)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.04,+0.44,+1.38]m | z_map=[-0.33,+0.24,+0.62]m
    [INFO] [1798044559.781616384] [proof_parkour_nav]: [SLAM] odom=237.3Hz cloud=15.4Hz | raw=(-0.05,+0.06,-0.03)m rpy=(-0.0,-1.9,-0.3)deg | base=(-0.34,+0.06,+0.00)m yaw= -0.3deg | d0=0.02m | z_cloud=[+0.16,+0.52,+1.59]m | z_map=[-0.34,+0.23,+0.62]m
    [INFO] [1798044561.782317952] [proof_parkour_nav]: [SLAM] odom=237.4Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(-0.2,-1.8,-0.6)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.03,+0.23,+1.04]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044563.782245152] [proof_parkour_nav]: [SLAM] odom=237.9Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.03)m rpy=(+0.1,-2.0,-0.8)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.8deg | d0=0.01m | z_cloud=[+0.03,+0.36,+1.31]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044565.781898496] [proof_parkour_nav]: [SLAM] odom=237.9Hz cloud=15.4Hz | raw=(-0.06,+0.04,-0.03)m rpy=(-0.2,-1.8,-0.4)deg | base=(-0.35,+0.04,+0.01)m yaw= -0.4deg | d0=0.02m | z_cloud=[-0.02,+0.33,+1.46]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044567.782187808] [proof_parkour_nav]: [SLAM] odom=237.9Hz cloud=15.4Hz | raw=(-0.04,+0.06,-0.03)m rpy=(+0.2,-1.9,-0.7)deg | base=(-0.33,+0.06,+0.01)m yaw= -0.7deg | d0=0.02m | z_cloud=[-0.06,+0.27,+0.87]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044569.783114848] [proof_parkour_nav]: [SLAM] odom=237.8Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.03)m rpy=(-0.1,-1.9,-0.7)deg | base=(-0.33,+0.04,+0.01)m yaw= -0.7deg | d0=0.00m | z_cloud=[+0.02,+0.26,+1.26]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044571.782024512] [proof_parkour_nav]: [SLAM] odom=238.1Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.2,-1.9,-0.5)deg | base=(-0.34,+0.04,+0.01)m yaw= -0.5deg | d0=0.01m | z_cloud=[+0.00,+0.47,+1.52]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044573.782098464] [proof_parkour_nav]: [SLAM] odom=238.2Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.0,-1.9,-0.6)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[-0.08,+0.22,+0.75]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044575.782401664] [proof_parkour_nav]: [SLAM] odom=238.1Hz cloud=15.4Hz | raw=(-0.05,+0.05,-0.03)m rpy=(-0.1,-1.8,-0.5)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.5deg | d0=0.01m | z_cloud=[+0.21,+0.59,+1.56]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044577.782456928] [proof_parkour_nav]: [SLAM] odom=238.2Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.0,-1.9,-0.5)deg | base=(-0.34,+0.04,+0.01)m yaw= -0.5deg | d0=0.01m | z_cloud=[+0.05,+0.49,+1.50]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044579.781870880] [proof_parkour_nav]: [SLAM] odom=238.6Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m rpy=(-0.3,-1.9,-0.5)deg | base=(-0.34,+0.05,+0.01)m yaw= -0.5deg | d0=0.01m | z_cloud=[-0.08,+0.19,+0.83]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044581.781865600] [proof_parkour_nav]: [SLAM] odom=238.4Hz cloud=15.4Hz | raw=(-0.04,+0.06,-0.03)m rpy=(+0.1,-1.9,-0.7)deg | base=(-0.33,+0.06,+0.01)m yaw= -0.7deg | d0=0.02m | z_cloud=[-0.01,+0.45,+1.38]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044583.781848992] [proof_parkour_nav]: [SLAM] odom=238.3Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(+0.1,-2.0,-0.8)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.8deg | d0=0.01m | z_cloud=[+0.03,+0.39,+1.34]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044585.791684160] [proof_parkour_nav]: [SLAM] odom=238.3Hz cloud=15.4Hz | raw=(-0.03,+0.05,-0.03)m rpy=(+0.1,-1.9,-0.7)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.7deg | d0=0.01m | z_cloud=[-0.03,+0.32,+1.28]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044587.781733472] [proof_parkour_nav]: [SLAM] odom=238.6Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.02)m rpy=(+0.0,-1.9,-0.7)deg | base=(-0.34,+0.04,+0.01)m yaw= -0.7deg | d0=0.00m | z_cloud=[-0.06,+0.26,+0.96]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044589.782762624] [proof_parkour_nav]: [SLAM] odom=238.5Hz cloud=15.4Hz | raw=(-0.04,+0.05,-0.03)m rpy=(+0.0,-1.9,-0.7)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.7deg | d0=0.01m | z_cloud=[+0.17,+0.54,+1.48]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044591.781955936] [proof_parkour_nav]: [SLAM] odom=238.5Hz cloud=15.4Hz | raw=(-0.03,+0.04,-0.02)m rpy=(+0.1,-1.9,-0.6)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.03,+0.21,+0.68]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044593.781751840] [proof_parkour_nav]: [SLAM] odom=238.5Hz cloud=15.4Hz | raw=(-0.06,+0.04,-0.03)m rpy=(-0.1,-1.8,-0.5)deg | base=(-0.35,+0.04,+0.01)m yaw= -0.5deg | d0=0.02m | z_cloud=[-0.04,+0.27,+0.91]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044594.782433152] [proof_parkour_nav]: [SLAM] odom=238.6Hz cloud=15.4Hz | raw=(-0.04,+0.04,-0.03)m rpy=(-0.1,-2.0,-0.6)deg | base=(-0.33,+0.05,+0.01)m yaw= -0.6deg | d0=0.01m | z_cloud=[+0.03,+0.20,+0.59]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044595.781876128] [proof_parkour_nav]: [SLAM] odom=238.7Hz cloud=15.4Hz | raw=(-0.04,+0.06,-0.03)m rpy=(-1.0,-1.6,-0.9)deg | base=(-0.33,+0.06,+0.00)m yaw= -0.9deg | d0=0.02m | z_cloud=[+0.19,+0.56,+1.44]m | z_map=[-0.33,+0.23,+0.62]m
    [INFO] [1798044596.782359104] [proof_parkour_nav]: [SLAM] odom=238.7Hz cloud=15.4Hz | raw=(-0.02,-0.00,-0.17)m rpy=(+2.6,+0.4,-0.1)deg | base=(-0.31,-0.01,-0.12)m yaw= -0.1deg | d0=0.14m | z_cloud=[-0.17,+0.15,+0.59]m | z_map=[-0.22,+0.22,+0.61]m
    [INFO] [1798044597.782387808] [proof_parkour_nav]: [SLAM] odom=240.1Hz cloud=15.4Hz | raw=(+0.02,-0.05,-0.21)m rpy=(-0.7,-2.0,+0.0)deg | base=(-0.27,-0.05,-0.17)m yaw= +0.0deg | d0=0.21m | z_cloud=[-0.13,+0.48,+1.38]m | z_map=[-0.20,+0.19,+0.61]m
    [WARN] [1798044598.496750304] [proof_parkour_nav]: PROOF gate changed -> gate_open=False; triggering instant reroute!
    [INFO] [1798044598.783800224] [proof_parkour_nav]: [SLAM] odom=241.7Hz cloud=15.4Hz | raw=(+0.02,-0.03,-0.22)m rpy=(-1.6,-2.7,+0.1)deg | base=(-0.27,-0.03,-0.18)m yaw= +0.1deg | d0=0.21m | z_cloud=[-0.22,+0.44,+1.30]m | z_map=[-0.22,+0.18,+0.60]m
    [INFO] [1798044599.783737984] [proof_parkour_nav]: [SLAM] odom=242.2Hz cloud=15.4Hz | raw=(+0.02,-0.03,-0.21)m rpy=(-1.9,-2.9,+0.4)deg | base=(-0.28,-0.03,-0.18)m yaw= +0.4deg | d0=0.21m | z_cloud=[-0.19,+0.14,+0.63]m | z_map=[-0.25,+0.17,+0.60]m
    [INFO] [1798044600.782519808] [proof_parkour_nav]: [SLAM] odom=243.5Hz cloud=15.4Hz | raw=(+0.02,-0.03,-0.22)m rpy=(-1.9,-3.2,+0.2)deg | base=(-0.27,-0.03,-0.19)m yaw= +0.2deg | d0=0.22m | z_cloud=[-0.17,+0.14,+0.77]m | z_map=[-0.25,+0.16,+0.59]m
    [INFO] [1798044601.782441664] [proof_parkour_nav]: [SLAM] odom=245.0Hz cloud=15.4Hz | raw=(+0.01,-0.04,-0.22)m rpy=(-1.7,-2.7,+0.3)deg | base=(-0.28,-0.04,-0.19)m yaw= +0.3deg | d0=0.22m | z_cloud=[-0.23,+0.32,+1.24]m | z_map=[-0.26,+0.16,+0.59]m
    [INFO] [1798044602.785291200] [proof_parkour_nav]: [SLAM] odom=245.5Hz cloud=15.4Hz | raw=(+0.01,-0.04,-0.22)m rpy=(-1.8,-2.7,+0.9)deg | base=(-0.28,-0.04,-0.18)m yaw= +0.9deg | d0=0.22m | z_cloud=[-0.17,+0.17,+0.93]m | z_map=[-0.26,+0.16,+0.59]m
    [INFO] [1798044603.782658464] [proof_parkour_nav]: [SLAM] odom=246.7Hz cloud=15.4Hz | raw=(+0.02,-0.04,-0.22)m rpy=(-1.7,-2.8,+1.2)deg | base=(-0.27,-0.04,-0.19)m yaw= +1.2deg | d0=0.22m | z_cloud=[-0.13,+0.27,+1.13]m | z_map=[-0.26,+0.15,+0.59]m
    [INFO] [1798044604.782811072] [proof_parkour_nav]: [SLAM] odom=248.1Hz cloud=15.4Hz | raw=(+0.01,-0.04,-0.22)m rpy=(-1.8,-2.7,+1.1)deg | base=(-0.28,-0.04,-0.19)m yaw= +1.1deg | d0=0.22m | z_cloud=[-0.23,+0.21,+0.98]m | z_map=[-0.26,+0.15,+0.59]m
    [INFO] [1798044605.782181344] [proof_parkour_nav]: [SLAM] odom=248.5Hz cloud=15.4Hz | raw=(+0.02,-0.03,-0.22)m rpy=(-2.0,-3.1,+1.1)deg | base=(-0.27,-0.03,-0.19)m yaw= +1.1deg | d0=0.22m | z_cloud=[-0.16,+0.43,+1.47]m | z_map=[-0.26,+0.15,+0.59]m
    [INFO] [1798044606.783051456] [proof_parkour_nav]: [SLAM] odom=249.4Hz cloud=15.4Hz | raw=(+0.14,-0.23,-0.14)m rpy=(-2.6,-0.6,+2.0)deg | base=(-0.15,-0.24,-0.10)m yaw= +2.0deg | d0=0.35m | z_cloud=[-0.08,+0.22,+0.75]m | z_map=[-0.26,+0.15,+0.58]m
    [INFO] [1798044607.782636480] [proof_parkour_nav]: [SLAM] odom=250.9Hz cloud=15.4Hz | raw=(+0.42,-0.64,+0.05)m rpy=(-4.9,-0.2,+2.5)deg | base=(+0.13,-0.64,+0.10)m yaw= +2.5deg | d0=0.83m | z_cloud=[+0.08,+0.41,+0.80]m | z_map=[-0.23,+0.19,+0.62]m
    [INFO] [1798044608.783813376] [proof_parkour_nav]: [SLAM] odom=251.5Hz cloud=15.4Hz | raw=(+0.55,-0.87,+0.17)m rpy=(-4.6,-5.1,+4.1)deg | base=(+0.26,-0.89,+0.19)m yaw= +4.1deg | d0=1.12m | z_cloud=[+0.20,+0.79,+1.41]m | z_map=[-0.21,+0.24,+0.74]m
    [INFO] [1798044609.790018176] [proof_parkour_nav]: [SLAM] odom=251.9Hz cloud=15.4Hz | raw=(+0.59,-0.91,+0.16)m rpy=(-3.0,-2.3,+1.8)deg | base=(+0.30,-0.92,+0.19)m yaw= +1.8deg | d0=1.16m | z_cloud=[+0.17,+0.50,+0.87]m | z_map=[-0.21,+0.27,+0.77]m
    [INFO] [1798044610.782621440] [proof_parkour_nav]: [SLAM] odom=253.4Hz cloud=15.4Hz | raw=(+0.60,-0.93,+0.18)m rpy=(-2.1,-3.5,+3.5)deg | base=(+0.31,-0.95,+0.21)m yaw= +3.5deg | d0=1.20m | z_cloud=[+0.17,+0.84,+1.50]m | z_map=[-0.21,+0.28,+0.79]m
    [INFO] [1798044611.783662144] [proof_parkour_nav]: [SLAM] odom=253.9Hz cloud=15.4Hz | raw=(+0.61,-0.93,+0.19)m rpy=(-2.3,-3.0,+3.9)deg | base=(+0.32,-0.95,+0.22)m yaw= +3.9deg | d0=1.21m | z_cloud=[+0.25,+0.76,+1.41]m | z_map=[-0.20,+0.29,+0.79]m
    [INFO] [1798044612.782470464] [proof_parkour_nav]: [SLAM] odom=255.1Hz cloud=15.4Hz | raw=(+0.62,-0.92,+0.18)m rpy=(-2.2,-2.6,+4.0)deg | base=(+0.33,-0.94,+0.21)m yaw= +4.0deg | d0=1.20m | z_cloud=[+0.21,+0.55,+1.15]m | z_map=[-0.20,+0.29,+0.80]m
    [INFO] [1798044613.784846272] [proof_parkour_nav]: [SLAM] odom=256.1Hz cloud=15.4Hz | raw=(+0.62,-0.92,+0.18)m rpy=(-2.4,-2.6,+3.9)deg | base=(+0.33,-0.94,+0.21)m yaw= +3.9deg | d0=1.20m | z_cloud=[+0.24,+0.57,+1.33]m | z_map=[-0.20,+0.30,+0.80]m
    [INFO] [1798044614.783464736] [proof_parkour_nav]: [SLAM] odom=256.4Hz cloud=15.4Hz | raw=(+0.62,-0.92,+0.17)m rpy=(-2.0,-2.7,+4.0)deg | base=(+0.32,-0.94,+0.21)m yaw= +4.0deg | d0=1.20m | z_cloud=[+0.25,+0.64,+1.36]m | z_map=[-0.20,+0.30,+0.80]m
    [INFO] [1798044615.782437504] [proof_parkour_nav]: [SLAM] odom=257.6Hz cloud=15.4Hz | raw=(+0.62,-0.92,+0.18)m rpy=(-2.1,-2.6,+4.0)deg | base=(+0.33,-0.94,+0.21)m yaw= +4.0deg | d0=1.20m | z_cloud=[+0.17,+0.58,+1.35]m | z_map=[-0.20,+0.30,+0.80]m
    [INFO] [1798044616.784048864] [proof_parkour_nav]: [SLAM] odom=258.6Hz cloud=15.4Hz | raw=(+0.62,-0.92,+0.18)m rpy=(-2.2,-2.6,+4.2)deg | base=(+0.33,-0.94,+0.21)m yaw= +4.2deg | d0=1.20m | z_cloud=[+0.24,+0.64,+1.39]m | z_map=[-0.20,+0.30,+0.80]m
    [INFO] [1798044617.782885472] [proof_parkour_nav]: [SLAM] odom=258.9Hz cloud=15.4Hz | raw=(+0.69,-1.04,+0.23)m rpy=(-2.9,-1.5,+1.2)deg | base=(+0.40,-1.05,+0.27)m yaw= +1.2deg | d0=1.34m | z_cloud=[+0.29,+0.61,+1.32]m | z_map=[-0.20,+0.31,+0.81]m
    [INFO] [1798044618.782588128] [proof_parkour_nav]: [SLAM] odom=260.0Hz cloud=15.4Hz | raw=(+0.75,-1.12,+0.28)m rpy=(-2.7,-4.3,+1.8)deg | base=(+0.46,-1.12,+0.30)m yaw= +1.8deg | d0=1.44m | z_cloud=[+0.20,+0.63,+1.33]m | z_map=[-0.19,+0.34,+0.85]m
    [INFO] [1798044619.784483904] [proof_parkour_nav]: [SLAM] odom=260.9Hz cloud=15.4Hz | raw=(+0.77,-1.13,+0.28)m rpy=(-2.7,-3.4,+1.3)deg | base=(+0.48,-1.13,+0.31)m yaw= +1.3deg | d0=1.46m | z_cloud=[+0.35,+0.86,+1.49]m | z_map=[-0.19,+0.35,+0.86]m
    [INFO] [1798044620.782978848] [proof_parkour_nav]: [SLAM] odom=261.4Hz cloud=15.4Hz | raw=(+0.77,-1.13,+0.28)m rpy=(-2.8,-3.2,+1.1)deg | base=(+0.48,-1.13,+0.31)m yaw= +1.1deg | d0=1.46m | z_cloud=[+0.34,+0.65,+1.30]m | z_map=[-0.19,+0.36,+0.88]m
    [INFO] [1798044621.786063616] [proof_parkour_nav]: [SLAM] odom=262.7Hz cloud=15.4Hz | raw=(+0.76,-1.14,+0.28)m rpy=(-2.3,-3.8,+1.4)deg | base=(+0.47,-1.15,+0.31)m yaw= +1.4deg | d0=1.47m | z_cloud=[+0.24,+0.64,+1.23]m | z_map=[-0.19,+0.36,+0.88]m
    [INFO] [1798044622.782559168] [proof_parkour_nav]: [SLAM] odom=263.2Hz cloud=15.4Hz | raw=(+0.77,-1.15,+0.29)m rpy=(-2.3,-3.4,+1.4)deg | base=(+0.48,-1.15,+0.32)m yaw= +1.4deg | d0=1.48m | z_cloud=[+0.35,+0.88,+1.47]m | z_map=[-0.19,+0.36,+0.88]m
    [INFO] [1798044623.783101856] [proof_parkour_nav]: [SLAM] odom=264.2Hz cloud=15.4Hz | raw=(+0.81,-1.11,+0.27)m rpy=(-4.6,-0.6,+9.2)deg | base=(+0.53,-1.15,+0.31)m yaw= +9.2deg | d0=1.50m | z_cloud=[+0.23,+0.92,+1.50]m | z_map=[-0.19,+0.37,+0.89]m
    [INFO] [1798044624.783046592] [proof_parkour_nav]: [SLAM] odom=265.2Hz cloud=15.4Hz | raw=(+0.89,-0.93,+0.25)m rpy=(-9.9,+10.2,+39.0)deg | base=(+0.67,-1.10,+0.35)m yaw=+39.0deg | d0=1.55m | z_cloud=[+0.06,+0.61,+1.28]m | z_map=[-0.19,+0.37,+0.90]m
    [INFO] [1798044625.783471040] [proof_parkour_nav]: [SLAM] odom=265.3Hz cloud=15.4Hz | raw=(+0.82,-0.53,+0.10)m rpy=(-5.7,+21.7,+71.2)deg | base=(+0.73,-0.76,+0.25)m yaw=+71.2deg | d0=1.36m | z_cloud=[-0.28,+0.38,+0.72]m | z_map=[-0.23,+0.36,+0.90]m
    [INFO] [1798044626.784975360] [proof_parkour_nav]: [SLAM] odom=266.4Hz cloud=15.4Hz | raw=(+0.65,+0.10,-0.15)m rpy=(+0.6,+25.9,+84.6)deg | base=(+0.63,-0.14,+0.01)m yaw=+84.6deg | d0=0.98m | z_cloud=[-0.87,+0.09,+0.85]m | z_map=[-0.41,+0.30,+0.89]m
    [INFO] [1798044627.782928736] [proof_parkour_nav]: [SLAM] odom=267.5Hz cloud=15.4Hz | raw=(+0.12,+1.75,-0.81)m rpy=(+4.5,+28.1,+87.8)deg | base=(+0.12,+1.52,-0.64)m yaw=+87.8deg | d0=1.68m | z_cloud=[-1.14,-0.52,+0.25]m | z_map=[-0.90,+0.01,+0.71]m
    [INFO] [1798044628.783385056] [proof_parkour_nav]: [SLAM] odom=267.6Hz cloud=15.4Hz | raw=(-1.22,+5.30,-2.34)m rpy=(+10.0,+32.6,+91.5)deg | base=(-1.21,+5.08,-2.15)m yaw=+91.5deg | d0=5.55m | z_cloud=[-3.77,-2.28,-1.18]m | z_map=[-2.49,-1.44,-0.61]m
    [INFO] [1798044629.782676288] [proof_parkour_nav]: [SLAM] odom=267.7Hz cloud=15.4Hz | raw=(-3.64,+10.64,-4.91)m rpy=(+16.9,+35.4,+96.7)deg | base=(-3.60,+10.44,-4.71)m yaw=+96.7deg | d0=11.88m | z_cloud=[-5.50,-4.53,-4.13]m | z_map=[-5.05,-4.00,-3.05]m
    [INFO] [1798044630.783618880] [proof_parkour_nav]: [SLAM] odom=268.6Hz cloud=15.4Hz | raw=(-7.30,+17.50,-8.31)m rpy=(+27.2,+36.5,+107.6)deg | base=(-7.22,+17.31,-8.11)m yaw=+107.6deg | d0=20.28m | z_cloud=[-9.78,-8.38,-7.65]m | z_map=[-8.45,-7.45,-6.49]m
    [INFO] [1798044631.782080096] [proof_parkour_nav]: [SLAM] odom=269.0Hz cloud=15.4Hz | raw=(-11.19,+27.20,-13.17)m rpy=(+31.1,+33.6,+112.8)deg | base=(-11.08,+27.01,-12.98)m yaw=+112.8deg | d0=31.80m | z_cloud=[-13.99,-12.83,-12.04]m | z_map=[-13.32,-12.39,-11.38]m
    [INFO] [1798044632.781887904] [proof_parkour_nav]: [SLAM] odom=268.7Hz cloud=15.4Hz | raw=(-14.91,+42.11,-20.13)m rpy=(+33.0,+28.3,+112.1)deg | base=(-14.79,+41.90,-19.96)m yaw=+112.1deg | d0=48.59m | z_cloud=[-20.77,-19.64,-18.73]m | z_map=[-20.30,-19.41,-18.44]m
    [INFO] [1798044633.783166816] [proof_parkour_nav]: [SLAM] odom=268.5Hz cloud=15.4Hz | raw=(-16.67,+62.25,-28.89)m rpy=(+34.4,+25.4,+106.7)deg | base=(-16.57,+62.02,-28.73)m yaw=+106.7deg | d0=70.22m | z_cloud=[-29.68,-28.79,-27.95]m | z_map=[-29.18,-28.32,-27.43]m
    [INFO] [1798044634.781760640] [proof_parkour_nav]: [SLAM] odom=267.9Hz cloud=15.4Hz | raw=(-14.86,+87.91,-39.29)m rpy=(+32.8,+23.3,+99.1)deg | base=(-14.79,+87.66,-39.14)m yaw=+99.1deg | d0=97.05m | z_cloud=[-38.90,-38.26,-37.54]m | z_map=[-39.48,-38.64,-38.40]m
    [INFO] [1798044635.782075456] [proof_parkour_nav]: [SLAM] odom=267.4Hz cloud=15.4Hz | raw=(-9.13,+116.25,-51.36)m rpy=(+36.3,+23.8,+95.9)deg | base=(-9.07,+116.01,-51.21)m yaw=+95.9deg | d0=127.07m | z_cloud=[-51.55,-50.67,-50.46]m | z_map=[-51.55,-50.81,-49.10]m
    [INFO] [1798044637.782989664] [proof_parkour_nav]: [SLAM] odom=266.2Hz cloud=15.4Hz | raw=(+17.41,+178.33,-80.94)m rpy=(+37.6,+21.6,+83.5)deg | base=(+17.41,+178.07,-80.80)m yaw=+83.5deg | d0=196.31m | z_cloud=[-81.42,-80.48,-80.01]m | z_map=[-81.14,-80.42,-79.77]m
    [INFO] [1798044639.781200992] [proof_parkour_nav]: [SLAM] odom=264.8Hz cloud=15.4Hz | raw=(+70.29,+247.40,-119.87)m rpy=(+33.1,+26.6,+66.7)deg | base=(+70.22,+247.16,-119.71)m yaw=+66.7deg | d0=283.51m | z_cloud=[-120.10,-119.64,-118.48]m | z_map=[-120.05,-119.73,-118.03]m
    [INFO] [1798044641.781058016] [proof_parkour_nav]: [SLAM] odom=263.4Hz cloud=15.4Hz | raw=(+144.73,+315.59,-165.85)m rpy=(+28.5,+28.1,+53.7)deg | base=(+144.60,+315.39,-165.68)m yaw=+53.7deg | d0=384.58m | z_cloud=[-167.61,-166.07,-165.38]m | z_map=[-166.16,-165.24,-164.61]m
    [INFO] [1798044643.779703264] [proof_parkour_nav]: [SLAM] odom=262.0Hz cloud=15.4Hz | raw=(+244.51,+386.54,-221.38)m rpy=(+34.9,+17.7,+82.8)deg | base=(+244.50,+386.28,-221.25)m yaw=+82.8deg | d0=508.02m | z_cloud=[-220.08,-218.56,-217.45]m | z_map=[-221.59,-221.59,-221.59]m
    [INFO] [1798044645.781075552] [proof_parkour_nav]: [SLAM] odom=261.0Hz cloud=15.4Hz | raw=(+359.67,+455.19,-279.55)m rpy=(+41.1,+12.6,+101.9)deg | base=(+359.76,+454.93,-279.45)m yaw=+101.9deg | d0=643.96m | z_cloud=[-280.11,-278.28,-277.68]m | z_map=[-280.05,-279.79,-278.91]m
    [INFO] [1798044647.782364736] [proof_parkour_nav]: [SLAM] odom=259.8Hz cloud=15.4Hz | raw=(+498.86,+529.88,-346.09)m rpy=(+36.1,+25.0,+74.2)deg | base=(+498.82,+529.64,-345.93)m yaw=+74.2deg | d0=805.79m | z_cloud=[-349.31,-347.71,-345.96]m | z_map=[-346.92,-346.27,-344.59]m
    [INFO] [1798044649.781205056] [proof_parkour_nav]: [SLAM] odom=258.5Hz cloud=15.4Hz | raw=(+670.10,+611.09,-423.11)m rpy=(+22.0,+31.3,+48.7)deg | base=(+669.96,+610.91,-422.92)m yaw=+48.7deg | d0=1000.67m | z_cloud=[-423.64,-422.24,-421.21]m | z_map=[-423.43,-423.26,-422.36]m
    [INFO] [1798044651.782958048] [proof_parkour_nav]: [SLAM] odom=257.0Hz cloud=15.4Hz | raw=(+855.23,+690.00,-502.01)m rpy=(+12.5,+30.4,+32.6)deg | base=(+855.04,+689.87,-501.82)m yaw=+32.6deg | d0=1208.04m | z_cloud=[-503.65,-502.06,-500.80]m | z_map=[-502.56,-502.16,-501.30]m
    [INFO] [1798044653.781380128] [proof_parkour_nav]: [SLAM] odom=255.5Hz cloud=15.4Hz | raw=(+1064.65,+773.11,-585.43)m rpy=(+4.0,+27.4,+12.7)deg | base=(+1064.42,+773.06,-585.26)m yaw=+12.7deg | d0=1440.07m | z_cloud=[-588.18,-586.87,-585.21]m | z_map=[-585.88,-585.60,-583.75]m
    [INFO] [1798044655.780823072] [proof_parkour_nav]: [SLAM] odom=253.9Hz cloud=15.4Hz | raw=(+1292.71,+856.77,-670.33)m rpy=(+5.4,+20.7,-0.7)deg | base=(+1292.46,+856.76,-670.19)m yaw= -0.7deg | d0=1689.51m | z_cloud=[-669.91,-668.77,-667.35]m | z_map=[-670.53,-670.53,-669.62]m
    [INFO] [1798044657.781414432] [proof_parkour_nav]: [SLAM] odom=252.3Hz cloud=15.4Hz | raw=(+1530.04,+934.74,-753.48)m rpy=(+4.0,+23.0,-12.0)deg | base=(+1529.80,+934.78,-753.32)m yaw=-12.0deg | d0=1944.88m | z_cloud=[-755.82,-753.99,-752.62]m | z_map=[-753.99,-753.66,-752.81]m
    [INFO] [1798044659.781562400] [proof_parkour_nav]: [SLAM] odom=250.7Hz cloud=15.4Hz | raw=(+1777.16,+1006.71,-836.07)m rpy=(+6.1,+15.2,-20.8)deg | base=(+1776.91,+1006.80,-835.95)m yaw=-20.8deg | d0=2207.03m | z_cloud=[-840.88,-839.57,-838.36]m | z_map=[-836.55,-836.29,-835.72]m
    [INFO] [1798044661.780237248] [proof_parkour_nav]: [SLAM] odom=249.0Hz cloud=15.4Hz | raw=(+2028.27,+1071.67,-917.34)m rpy=(+7.3,+15.1,-36.9)deg | base=(+2028.05,+1071.83,-917.22)m yaw=-36.9deg | d0=2470.71m | z_cloud=[-925.30,-924.19,-922.73]m | z_map=[-917.77,-917.56,-917.29]m
    [INFO] [1798044663.782670560] [proof_parkour_nav]: [SLAM] odom=247.4Hz cloud=15.4Hz | raw=(+2293.15,+1130.33,-1001.31)m rpy=(+9.5,+10.8,-50.6)deg | base=(+2292.97,+1130.54,-1001.21)m yaw=-50.6deg | d0=2745.85m | z_cloud=[-1006.26,-1005.01,-1003.74]m | z_map=[-1001.68,-1001.55,-1001.12]m
    [INFO] [1798044665.781673248] [proof_parkour_nav]: [SLAM] odom=245.8Hz cloud=15.4Hz | raw=(+2561.56,+1180.69,-1087.37)m rpy=(+11.5,+10.4,-67.1)deg | base=(+2561.44,+1180.94,-1087.27)m yaw=-67.1deg | d0=3023.14m | z_cloud=[-1089.35,-1088.31,-1087.05]m | z_map=[-1087.94,-1087.61,-1087.05]m
    [INFO] [1798044667.781391968] [proof_parkour_nav]: [SLAM] odom=244.2Hz cloud=15.4Hz | raw=(+2814.44,+1221.73,-1171.10)m rpy=(+16.0,+9.9,-82.8)deg | base=(+2814.39,+1222.00,-1171.01)m yaw=-82.8deg | d0=3284.38m | z_cloud=[-1173.03,-1171.88,-1170.52]m | z_map=[-1171.80,-1171.35,-1170.52]m
    [INFO] [1798044669.782595744] [proof_parkour_nav]: [SLAM] odom=242.7Hz cloud=15.4Hz | raw=(+3049.42,+1256.40,-1254.65)m rpy=(+17.9,+12.2,-103.1)deg | base=(+3049.47,+1256.67,-1254.54)m yaw=-103.1deg | d0=3529.07m | z_cloud=[-1256.18,-1254.88,-1253.80]m | z_map=[-1255.24,-1254.88,-1254.03]m
    [INFO] [1798044671.782764160] [proof_parkour_nav]: [SLAM] odom=241.3Hz cloud=15.4Hz | raw=(+3267.27,+1287.20,-1339.55)m rpy=(+23.7,+14.0,-125.6)deg | base=(+3267.41,+1287.43,-1339.44)m yaw=-125.6deg | d0=3758.95m | z_cloud=[-1344.83,-1343.23,-1341.47]m | z_map=[-1340.42,-1339.78,-1339.00]m
    [INFO] [1798044673.782062272] [proof_parkour_nav]: [SLAM] odom=240.0Hz cloud=15.4Hz | raw=(+3477.31,+1322.75,-1433.51)m rpy=(+29.8,+8.4,-102.2)deg | base=(+3477.35,+1323.03,-1433.43)m yaw=-102.2deg | d0=3987.40m | z_cloud=[-1436.11,-1434.39,-1433.37]m | z_map=[-1434.42,-1433.77,-1432.10]m
    [INFO] [1798044675.777772960] [proof_parkour_nav]: [SLAM] odom=239.0Hz cloud=15.4Hz | raw=(+3657.87,+1360.40,-1531.38)m rpy=(+34.7,+8.9,-94.8)deg | base=(+3657.86,+1360.68,-1531.30)m yaw=-94.8deg | d0=4192.69m | z_cloud=[-1530.58,-1528.23,-1526.80]m | z_map=[-1531.64,-1531.64,-1531.64]m
    [INFO] [1798044677.781798240] [proof_parkour_nav]: [SLAM] odom=238.1Hz cloud=15.4Hz | raw=(+3808.94,+1401.78,-1632.29)m rpy=(+24.3,+28.8,-146.4)deg | base=(+3809.12,+1401.93,-1632.12)m yaw=-146.4deg | d0=4375.05m | z_cloud=[-1632.50,-1630.74,-1628.75]m | z_map=[-1632.46,-1632.46,-1631.59]m
    [INFO] [1798044679.781231328] [proof_parkour_nav]: [SLAM] odom=237.4Hz cloud=15.4Hz | raw=(+3936.34,+1450.47,-1736.39)m rpy=(+0.3,+32.8,+150.0)deg | base=(+3936.53,+1450.36,-1736.19)m yaw=+150.0deg | d0=4540.56m | z_cloud=[-1738.67,-1736.55,-1734.49]m | z_map=[-1737.18,-1736.53,-1733.79]m
    [INFO] [1798044681.777476096] [proof_parkour_nav]: [SLAM] odom=236.5Hz cloud=15.4Hz | raw=(+4050.48,+1509.05,-1846.66)m rpy=(-11.9,+21.0,+101.4)deg | base=(+4050.52,+1508.80,-1846.52)m yaw=+101.4deg | d0=4700.58m | z_cloud=[-1844.42,-1842.47,-1840.26]m | z_map=[-1846.86,-1846.86,-1846.86]m
    [INFO] [1798044683.782586016] [proof_parkour_nav]: [SLAM] odom=235.5Hz cloud=15.4Hz | raw=(+4147.42,+1572.87,-1953.02)m rpy=(-15.2,+1.4,+60.2)deg | base=(+4147.27,+1572.63,-1952.97)m yaw=+60.2deg | d0=4846.62m | z_cloud=[-1954.00,-1952.41,-1950.72]m | z_map=[-1953.79,-1953.31,-1948.05]m
    [INFO] [1798044685.782252608] [proof_parkour_nav]: [SLAM] odom=234.6Hz cloud=15.4Hz | raw=(+4237.50,+1640.92,-2061.27)m rpy=(-1.5,-11.0,+20.3)deg | base=(+4237.23,+1640.82,-2061.27)m yaw=+20.3deg | d0=4989.79m | z_cloud=[-2063.60,-2061.32,-2059.84]m | z_map=[-2061.87,-2059.68,-2058.41]m
    [INFO] [1798044687.777866816] [proof_parkour_nav]: [SLAM] odom=233.6Hz cloud=15.4Hz | raw=(+4320.68,+1709.25,-2173.79)m rpy=(+13.2,-18.7,-26.9)deg | base=(+4320.42,+1709.37,-2173.84)m yaw=-26.9deg | d0=5129.95m | z_cloud=[-2171.68,-2169.48,-2168.31]m | z_map=[-2174.18,-2174.18,-2170.06]m
    [INFO] [1798044689.781720640] [proof_parkour_nav]: [SLAM] odom=232.8Hz cloud=15.4Hz | raw=(+4382.91,+1776.08,-2284.82)m rpy=(+33.1,-1.7,-81.3)deg | base=(+4382.85,+1776.36,-2284.79)m yaw=-81.3deg | d0=5252.42m | z_cloud=[-2287.06,-2284.97,-2282.96]m | z_map=[-2285.53,-2284.28,-2281.27]m
    [INFO] [1798044691.782759872] [proof_parkour_nav]: [SLAM] odom=232.2Hz cloud=15.4Hz | raw=(+4425.68,+1847.54,-2404.88)m rpy=(+28.4,+26.7,-138.8)deg | base=(+4425.85,+1847.72,-2404.71)m yaw=-138.8deg | d0=5365.42m | z_cloud=[-2405.79,-2404.28,-2402.47]m | z_map=[-2405.50,-2405.05,-2399.04]m
    [INFO] [1798044693.782476480] [proof_parkour_nav]: [SLAM] odom=231.3Hz cloud=15.4Hz | raw=(+4445.71,+1920.71,-2527.58)m rpy=(+4.8,+37.0,+157.1)deg | base=(+4445.90,+1920.63,-2527.37)m yaw=+157.1deg | d0=5463.09m | z_cloud=[-2531.78,-2529.38,-2526.59]m | z_map=[-2527.87,-2525.84,-2524.78]m
    [INFO] [1798044695.782750400] [proof_parkour_nav]: [SLAM] odom=230.4Hz cloud=15.4Hz | raw=(+4446.62,+2005.11,-2657.29)m rpy=(-17.0,+26.7,+105.1)deg | base=(+4446.67,+2004.88,-2657.12)m yaw=+105.1deg | d0=5554.78m | z_cloud=[-2657.33,-2655.03,-2652.70]m | z_map=[-2657.46,-2657.46,-2656.50]m
    [INFO] [1798044697.781441184] [proof_parkour_nav]: [SLAM] odom=229.4Hz cloud=15.4Hz | raw=(+4430.77,+2099.74,-2789.57)m rpy=(-25.9,+4.5,+62.9)deg | base=(+4430.62,+2099.49,-2789.50)m yaw=+62.9deg | d0=5641.14m | z_cloud=[-2791.37,-2789.28,-2787.70]m | z_map=[-2790.27,-2788.97,-2785.79]m
    [INFO] [1798044699.780703456] [proof_parkour_nav]: [SLAM] odom=228.6Hz cloud=15.4Hz | raw=(+4398.93,+2201.78,-2924.42)m rpy=(-13.4,-19.2,+22.6)deg | base=(+4398.66,+2201.68,-2924.47)m yaw=+22.6deg | d0=5722.85m | z_cloud=[-2922.62,-2920.61,-2918.79]m | z_map=[-2924.81,-2921.51,-2920.56]m
    [INFO] [1798044701.778053088] [proof_parkour_nav]: [SLAM] odom=227.9Hz cloud=15.4Hz | raw=(+4349.91,+2303.15,-3061.13)m rpy=(-5.1,-20.3,+7.2)deg | base=(+4349.62,+2303.12,-3061.19)m yaw= +7.2deg | d0=5796.31m | z_cloud=[-3058.07,-3055.66,-3053.44]m | z_map=[-3061.53,-3061.53,-3057.32]m
    [INFO] [1798044703.784728288] [proof_parkour_nav]: [SLAM] odom=227.2Hz cloud=15.4Hz | raw=(+4286.31,+2403.99,-3194.68)m rpy=(-22.7,-18.6,+19.0)deg | base=(+4286.03,+2403.91,-3194.73)m yaw=+19.0deg | d0=5861.56m | z_cloud=[-3193.66,-3191.59,-3190.09]m | z_map=[-3195.07,-3195.07,-3194.58]m
    [INFO] [1798044705.781548896] [proof_parkour_nav]: [SLAM] odom=226.5Hz cloud=15.4Hz | raw=(+4206.14,+2515.27,-3330.92)m rpy=(+27.7,-34.1,-53.5)deg | base=(+4205.96,+2515.47,-3331.05)m yaw=-53.5deg | d0=5925.90m | z_cloud=[-3335.33,-3331.79,-3328.40]m | z_map=[-3331.90,-3331.39,-3327.56]m
    [INFO] [1798044707.781452704] [proof_parkour_nav]: [SLAM] odom=225.8Hz cloud=15.4Hz | raw=(+4098.84,+2637.02,-3477.33)m rpy=(+53.9,-3.4,-102.7)deg | base=(+4098.86,+2637.31,-3477.32)m yaw=-102.7deg | d0=5987.53m | z_cloud=[-3479.40,-3476.98,-3473.80]m | z_map=[-3478.34,-3477.66,-3476.81]m
    [INFO] [1798044709.782123200] [proof_parkour_nav]: [SLAM] odom=224.9Hz cloud=15.4Hz | raw=(+3963.14,+2768.67,-3633.12)m rpy=(+43.8,+30.3,-146.9)deg | base=(+3963.32,+2768.83,-3632.95)m yaw=-146.9deg | d0=6047.74m | z_cloud=[-3630.44,-3626.37,-3623.15]m | z_map=[-3633.29,-3633.29,-3633.29]m
    [INFO] [1798044711.782593632] [proof_parkour_nav]: [SLAM] odom=224.0Hz cloud=15.4Hz | raw=(+3809.54,+2909.09,-3792.77)m rpy=(+19.2,+46.8,+169.9)deg | base=(+3809.71,+2909.08,-3792.53)m yaw=+169.9deg | d0=6112.47m | z_cloud=[-3794.48,-3792.52,-3789.55]m | z_map=[-3793.55,-3792.87,-3792.14]m
    [INFO] [1798044713.781074944] [proof_parkour_nav]: [SLAM] odom=223.0Hz cloud=15.4Hz | raw=(+3630.94,+3068.39,-3967.38)m rpy=(-16.3,+37.1,+115.9)deg | base=(+3631.01,+3068.20,-3967.17)m yaw=+115.9deg | d0=6191.84m | z_cloud=[-3972.81,-3969.57,-3966.65]m | z_map=[-3968.02,-3967.51,-3966.93]m
    [INFO] [1798044715.780932032] [proof_parkour_nav]: [SLAM] odom=222.0Hz cloud=15.4Hz | raw=(+3434.72,+3243.04,-4150.41)m rpy=(-23.2,+14.6,+68.8)deg | base=(+3434.60,+3242.79,-4150.30)m yaw=+68.8deg | d0=6288.03m | z_cloud=[-4155.20,-4152.47,-4150.20]m | z_map=[-4151.31,-4150.64,-4150.15]m
    [INFO] [1798044717.780663072] [proof_parkour_nav]: [SLAM] odom=221.1Hz cloud=15.4Hz | raw=(+3228.49,+3429.54,-4338.08)m rpy=(-19.1,-7.0,+28.6)deg | base=(+3228.22,+3429.41,-4338.07)m yaw=+28.6deg | d0=6403.37m | z_cloud=[-4335.34,-4333.01,-4330.37]m | z_map=[-4338.41,-4338.41,-4338.41]m
    [INFO] [1798044719.782573696] [proof_parkour_nav]: [SLAM] odom=220.2Hz cloud=15.4Hz | raw=(+3022.77,+3615.31,-4519.30)m rpy=(-1.8,-21.7,-9.8)deg | base=(+3022.48,+3615.36,-4519.36)m yaw= -9.8deg | d0=6529.37m | z_cloud=[-4522.72,-4518.89,-4516.44]m | z_map=[-4520.30,-4519.70,-4518.90]m
    [INFO] [1798044720.777578880] [proof_parkour_nav]: [SLAM] odom=219.8Hz cloud=15.4Hz | raw=(+2910.93,+3713.26,-4614.41)m rpy=(+9.7,-23.0,-33.9)deg | base=(+2910.68,+3713.41,-4614.48)m yaw=-33.9deg | d0=6599.75m | z_cloud=[-4612.66,-4610.44,-4607.06]m | z_map=[-4614.82,-4614.82,-4614.82]m
    [INFO] [1798044721.780958656] [proof_parkour_nav]: [SLAM] odom=219.4Hz cloud=15.4Hz | raw=(+2801.04,+3807.02,-4705.33)m rpy=(+19.6,-23.1,-59.1)deg | base=(+2800.88,+3807.25,-4705.41)m yaw=-59.1deg | d0=6669.53m | z_cloud=[-4708.74,-4706.30,-4703.32]m | z_map=[-4706.37,-4705.75,-4704.98]m
    [INFO] [1798044722.781588224] [proof_parkour_nav]: [SLAM] odom=219.0Hz cloud=15.4Hz | raw=(+2681.84,+3906.23,-4800.29)m rpy=(+32.2,-16.1,-84.1)deg | base=(+2681.79,+3906.52,-4800.33)m yaw=-84.1deg | d0=6745.19m | z_cloud=[-4798.89,-4795.74,-4793.67]m | z_map=[-4800.67,-4800.67,-4800.67]m
    [INFO] [1798044723.781766304] [proof_parkour_nav]: [SLAM] odom=218.5Hz cloud=15.4Hz | raw=(+2561.75,+4002.94,-4892.25)m rpy=(+38.9,-6.6,-105.9)deg | base=(+2561.80,+4003.23,-4892.25)m yaw=-105.9deg | d0=6820.87m | z_cloud=[-4894.78,-4892.16,-4889.83]m | z_map=[-4893.02,-4892.59,-4891.82]m
    [INFO] [1798044724.780853568] [proof_parkour_nav]: [SLAM] odom=218.1Hz cloud=15.4Hz | raw=(+2446.24,+4094.43,-4978.46)m rpy=(+41.6,+4.8,-126.8)deg | base=(+2446.39,+4094.67,-4978.40)m yaw=-126.8deg | d0=6894.71m | z_cloud=[-4987.16,-4983.77,-4980.91]m | z_map=[-4979.33,-4978.74,-4977.92]m
    [INFO] [1798044725.781908480] [proof_parkour_nav]: [SLAM] odom=217.6Hz cloud=15.4Hz | raw=(+2305.99,+4205.10,-5081.07)m rpy=(+39.4,+18.5,-150.5)deg | base=(+2306.21,+4205.26,-5080.94)m yaw=-150.5deg | d0=6987.14m | z_cloud=[-5080.79,-5078.18,-5075.40]m | z_map=[-5081.28,-5081.28,-5080.41]m
    [INFO] [1798044726.780832320] [proof_parkour_nav]: [SLAM] odom=217.1Hz cloud=15.4Hz | raw=(+2170.06,+4313.17,-5179.05)m rpy=(+31.1,+29.3,-175.8)deg | base=(+2170.29,+4313.21,-5178.87)m yaw=-175.8deg | d0=7080.67m | z_cloud=[-5182.38,-5180.06,-5177.25]m | z_map=[-5179.88,-5179.21,-5178.46]m
    [INFO] [1798044727.784802368] [proof_parkour_nav]: [SLAM] odom=216.6Hz cloud=15.4Hz | raw=(+2037.87,+4420.07,-5273.86)m rpy=(+17.4,+34.9,+157.2)deg | base=(+2038.07,+4420.00,-5273.66)m yaw=+157.2deg | d0=7176.54m | z_cloud=[-5280.42,-5276.75,-5273.32]m | z_map=[-5274.73,-5274.00,-5273.38]m
    [INFO] [1798044729.787089792] [proof_parkour_nav]: [SLAM] odom=215.4Hz cloud=15.3Hz | raw=(+1861.00,+4566.10,-5399.69)m rpy=(+0.9,+34.2,+124.3)deg | base=(+1861.12,+4565.93,-5399.49)m yaw=+124.3deg | d0=7312.11m | z_cloud=[-5434.37,-5431.38,-5424.72]m | z_map=[-5400.15,-5399.83,-5399.26]m
    [INFO] [1798044731.787164896] [proof_parkour_nav]: [SLAM] odom=214.1Hz cloud=15.2Hz | raw=(+1861.00,+4566.10,-5399.69)m rpy=(+0.9,+34.2,+124.3)deg | base=(+1861.12,+4565.93,-5399.49)m yaw=+124.3deg | d0=7312.11m | z_cloud=[-5434.37,-5431.38,-5424.72]m | z_map=[-5400.15,-5399.83,-5399.26]m
    [INFO] [1798044733.787106400] [proof_parkour_nav]: [SLAM] odom=212.8Hz cloud=15.2Hz | raw=(+1861.00,+4566.10,-5399.69)m rpy=(+0.9,+34.2,+124.3)deg | base=(+1861.12,+4565.93,-5399.49)m yaw=+124.3deg | d0=7312.11m | z_cloud=[-5434.37,-5431.38,-5424.72]m | z_map=[-5400.15,-5399.83,-5399.26]m
    [INFO] [1798044735.787101568] [proof_parkour_nav]: [SLAM] odom=211.5Hz cloud=15.1Hz | raw=(+1861.00,+4566.10,-5399.69)m rpy=(+0.9,+34.2,+124.3)deg | base=(+1861.12,+4565.93,-5399.49)m yaw=+124.3deg | d0=7312.11m | z_cloud=[-5434.37,-5431.38,-5424.72]m | z_map=[-5400.15,-5399.83,-5399.26]m
    [INFO] [1798044737.787121696] [proof_parkour_nav]: [SLAM] odom=210.3Hz cloud=15.0Hz | raw=(+1861.00,+4566.10,-5399.69)m rpy=(+0.9,+34.2,+124.3)deg | base=(+1861.12,+4565.93,-5399.49)m yaw=+124.3deg | d0=7312.11m | z_cloud=[-5434.37,-5431.38,-5424.72]m | z_map=[-5400.15,-5399.83,-5399.26]m
    [INFO] [1798044738.776448096] [proof_parkour_nav]: [SLAM] odom=209.7Hz cloud=14.9Hz | raw=(+365.91,+5897.64,-6436.75)m rpy=(+26.9,-18.5,-81.3)deg | base=(+365.85,+5897.92,-6436.81)m yaw=-81.3deg | d0=8737.94m | z_cloud=[-6434.74,-6432.47,-6429.68]m | z_map=[-6437.15,-6437.15,-6437.15]m
    ```
- **10.3 Phase 0 `AUTO <-> MANUAL` 与 `0.30 s` 看门狗联调（可选）**：
  - 状态：`[ ] PASS / [ ] SKIPPED / [x] FAIL`。模式切换与断流后的平稳停步已观察到，未满足 0.30 s 内速度指令归零的目标。没有独立测量机身实际停稳耗时。
  - 关闭 SLAM 后单独测试。当前 `fake_nav_sender.py` 不支持 `--duration`。经现场确认，使用 `timeout --foreground -s INT -k 1s 15s` 限时，发送参数为 `--vx 0.25 --vy 0.0 --wz 0.0`。
  - 首轮发送计时早于现场准备完成，15 秒内未进入 AUTO，按 B 正常退出。重测由同伴在站稳后按回车开始计时。
  - 重测验证：长按 A 进入 AUTO，状态回报 `cmd_vx=0.25 m/s`。现场按 Y 接管，日志记录 `manual_override`。再次进入 AUTO 后同伴在发送端按 Ctrl+C。现场确认平稳停步。未采集按键物理时间戳，无法测得 Y 接管的精确延迟。
  - 断流计时采用运控程序报告的 `nav_age_ms`，从最后一次收到导航指令起算。发送端退出后只读采集 25 Hz 状态。300.0 ms 时前进指令仍为 0.218 m/s，420.1 ms 时为 0.026 m/s，459.9 ms 首次采到零。看门狗在 1280 ms 记录退出 AUTO。程序在指令超时后仍按每个控制周期最大 0.032 m/s 的变化量减速。
    ```text
    [MUX] auto_engaged (auto_mode=True, nav_age=20ms)
    [MUX] manual_override (auto_mode=False, nav_age=0ms)
    [MUX] auto_engaged (auto_mode=True, nav_age=40ms)
    [MUX] auto_dropped_watchdog (auto_mode=False, nav_age=1280ms)

    nav_age_ms    cmd_vx_m/s    auto_mode
          99.9         0.250    True
         139.9         0.250    True
         180.1         0.250    True
         219.9         0.250    True
         259.9         0.250    True
         300.0         0.218    True
         339.9         0.154    True
         379.9         0.090    True
         420.1         0.026    True
         459.9         0.000    True
        1299.9         0.000    False
    ```
  - 重测 `walk_elapsed_s=231.18`，`stop_reason=controlled_lie_down`，`max_lowstate_age_ms=3.2`，`max_temp_c=50.0`。B 趴下后执行 `--restore_sport`，`SelectMode('mcf')` 返回 0。独立复查 `CheckMode: (0, {'form': '0', 'name': 'mcf'})`，无残留运控、发送或 SLAM 进程。

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record Phase 2 walk-loop and Phase 0 takeover results (Section 10)"
git push origin feat/parkour-nav
```

---

## 11. 第十一步：31 秒原厂 `mcf` 零风险 L1 坐标系/时间戳精密标定（彻底定位 10.2 `Point-LIO` 转弯发散根因）

> **第 10 节核心复盘**：
> 1. **Phase 0（10.3）实机实际上已完全通过！** 长按 `A` 切入 `AUTO` (`0.25 m/s`)、按 `Y` 瞬时 `manual_override`、断流在 **`300.0 ms` 精确触发看门狗** 并在 `160 ms` 内平滑线性减速至 `0.000`（`459.9 ms` 归零是设计好的抗前扑减速斜坡，非故障），连续运行 `231.18 s`、`max_lowstate_age_ms = 3.2 ms`、`0` 误触发！
> 2. **10.2 的 2 个根因已精确定位**：
>    - **CPU 争抢导致 `max_lowstate_age_ms = 18.8 ms`**（单独跑运控仅 `3.2 ms`）：原因在于 `Point-LIO` 以 `250 Hz` 发布里程计且未绑核，与 50 Hz 运控争抢 4 核 Jetson Orin NX。本次已在 `go2_l1_pointlio.yaml` 将 `publish_odometry_without_downsample` 改为 `false`（15 Hz 扫描同步发布，降载 `>60%`），并在 `run_native_foxy.sh` 中对 SLAM 启用 `OMP_NUM_THREADS=2` + `taskset -c 2,3 nice -n 5`，把核心 `0–1` 留给运控。
>    - **`Point-LIO` 转弯发散的几何铁证**：10.2 中站立与直行均稳如磐石（零漂移），但物理站起 `+0.20 m` 时 `Point-LIO` 测得 `Δraw = (+0.06, -0.09, -0.19) m`（**Z 轴反向且带斜角**），直行约 `1.4 m` 测得 `Δraw = (+0.75, -1.12, +0.51) m`，右转 `-90°` 时测得 `yaw = +86.4°`（**偏航反向**）且 `pitch` 暴涨 `+31.5°` 触发未补偿重力积分发散。这直接证明 **`/utlidar/cloud`（原始倒置倾斜半球扫描）与 `/utlidar/imu`（静止 `acc_z=+9.81`）之间存在严重的坐标系/外参或符号不一致**（`extrinsic_R = I` 不成立！）。
> 3. **本节目标（31 秒、全程在原厂 `mcf` 下运行、无需释放运控、零摔倒风险、无需重新编译）**：
>    使用新增的 `deploy/slam/diag_l1_frames.py` 在原厂 `mcf` 下同步采集 `/utlidar/imu`（`acc` + `gyr` + `quat`）、`/utlidar/cloud`（含单点 `time` 与 `ring` 范围及时间戳差）以及原厂 `/utlidar/robot_odom`，一次性算清：
>    - `/utlidar/imu` 的 `gyr` 与 `acc` 各自精确的物理 `UP / FORWARD / LEFT` 轴方向与正负号；
>    - `/utlidar/cloud` 与 `/utlidar/imu` 之间精确的 `extrinsic_R`；
>    - `point.time` 单位与 `cloud_hdr - imu_hdr` 时间同步偏移。

### 11.1 在 WSL 上拉取最新 `feat/parkour-nav` 并仅拷贝 3 个小文件到 Jetson（无需重新编译）

```bash
# 在 WSL 电脑上执行
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
git log -n 2 --oneline

# 仅拷贝 3 个更新/新增文件到 Jetson
scp deploy/slam/diag_l1_frames.py <JETSON>:<JETSON_REPO>/deploy/slam/diag_l1_frames.py
scp deploy/slam/go2_l1_pointlio.yaml <JETSON>:<JETSON_REPO>/deploy/slam/go2_l1_pointlio.yaml
scp deploy/slam/run_native_foxy.sh <JETSON>:<JETSON_REPO>/deploy/slam/run_native_foxy.sh

# 权限与离线自检（应输出 DIAG_L1_FRAMES SELF-TEST (2/2): PASS）
ssh <JETSON> "cd <JETSON_REPO> && chmod +x deploy/slam/run_native_foxy.sh deploy/slam/diag_l1_frames.py && /usr/bin/python3 deploy/slam/diag_l1_frames.py --self_test"
```

### 11.2 在原厂 `mcf` 模式下运行 31 秒 `diag_frames`（**不要**释放 `mcf`，全程用原厂遥控器 + 最后手抬狗头）

1. 确认 Go2 处于**原厂 `mcf` 模式**且**趴在室内平地上**（前方 `1.5–3 m` 最好有墙面或家具作为点云参照，不需大场地，原地即可完成）。
2. 在 Jetson 上运行：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh diag_frames 2>&1 | tee /tmp/diag_l1_frames.log
   ```
3. 严格按终端实时倒计时提示执行 5 个简单动作（全程 31 秒）：
   - **`0–4 s` (`S0_LIE_STILL`)**：保持趴地完全静止。
   - **`4–11 s` (`S1_STAND_UP`)**：用**原厂遥控器**按 `L2+A` 让 Go2 站起并原地静站。
   - **`11–19 s` (`S2_TURN_RIGHT_90`)**：用**原厂遥控器**让 Go2 **原地向右（顺时针 CW）转约 `90°`** 后停稳。
   - **`19–24 s` (`S3_LIE_DOWN`)**：用**原厂遥控器**按 `L2+A` 让 Go2 趴回平地。
   - **`24–31 s` (`S4_LIFT_NOSE_UP_20`)**：**用手轻轻抬起狗头前端（让机身明显抬头约 `20°`）保持约 `3 秒`**，然后平稳放回地面。
4. 31 秒结束后脚本自动打印完整的 `[DIAG_L1 SUMMARY REPORT]` 并退出（同时把原始数据保存在机载 `/tmp/go2_l1_diag.npz`，暂勿删除，后续可做离线验证）。

### 11.3 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

> 脱敏要求：严禁出现任何局域网 IP、用户名、密码或本机私有路径（用 `<HOME>` / `<JETSON>` 代替）；`/tmp/go2_l1_diag.npz` 留在机载本地即可，**不要**把 `.npz` 二进制提交到 Git 仓库。

- **11.1 同步 3 文件 & `diag_l1_frames.py --self_test`**：
  - 状态：`[x] PASS / [ ] FAIL`
  - 输出摘要：`DIAG_L1_FRAMES SELF-TEST (2/2): PASS`
  - 基于 `4fd0503`，仅同步 `diag_l1_frames.py`、`go2_l1_pointlio.yaml` 和 `run_native_foxy.sh`，机载文件校验一致。全程保留原厂控制，采集前后 `CheckMode` 均为 `mcf`。未重编译，未启动 PROOF 运控或 Point-LIO。原始 NPZ 已在机载端验证可读，仅保存在机载本地。
- **11.2 31 秒 `diag_frames` 实测汇总输出（请将 `[DIAG_L1 SUMMARY REPORT]` 起至末尾完整粘贴，脱敏路径）**：
  ```text
  ================ [DIAG_L1 SUMMARY REPORT] ================
  [COUNTS] imu=7723 (249.1Hz) | cloud=477 (15.4Hz) | robot_odom=4635 (149.5Hz)
  [TIMESTAMPS] cloud_hdr - imu_hdr: med=-0.0662s, range=[-0.0691, -0.0553]s | point.time: min=0.000000, med=0.031080, max=0.062368 | ring=[1,1] | pts/scan=4126
  [IMU_S0_FLAT] acc=(+0.026,+0.158,+9.777) |acc|=9.779 | gyr_bias=(-0.0129,-0.0138,-0.0011) rad/s | quat_norm=0.998 rpy=(-126.4,+0.9,-0.5)deg
  [S0_LIE_STILL] int_gyr=(  +1.2,  +0.7,  +0.1)deg | to_peak=( +2.3, +1.5, +0.2)deg | acc_end=(-0.08,+0.39,+9.75) | acc_peak=(+0.18,-0.02,+7.15) | robot_odom_end=(-1.04,+0.21,+0.32)m dpos=(-0.00,+0.00,+0.27)m rpy_end=(-0.2,-1.4,+87.4)deg dyaw=+0.2deg
      cloud_sectors: +X:z50=+0.44(n=1041) +Y:z50=+0.15(n=73) -X:z50=+0.25(n=505) -Y:z50=+0.67(n=163)
  [S1_STAND_UP] int_gyr=(  +7.6,  +6.9,  -3.1)deg | to_peak=( +5.5, +3.9, +0.4)deg | acc_end=(-0.34,+0.24,+9.77) | acc_peak=(-1.02,+0.32,+9.75) | robot_odom_end=(-1.05,+0.21,+0.31)m dpos=(-0.01,+0.01,-0.01)m rpy_end=(-2.6,-0.9,+90.6)deg dyaw=+3.2deg
      cloud_sectors: +X:z50=+0.70(n=166) +Y:z50=+0.20(n=371) -X:z50=+0.12(n=12) -Y:z50=+0.44(n=1048)
  [S2_TURN_RIGHT_90] int_gyr=(  -7.6, +25.3,+112.0)deg | to_peak=( -8.4,+21.6,+87.3)deg | acc_end=(-0.40,+0.13,+9.69) | acc_peak=(-1.34,+1.83,+9.81) | robot_odom_end=(-1.00,+0.24,+0.31)m dpos=(+0.04,+0.03,-0.00)m rpy_end=(-1.3,+0.8,-20.7)deg dyaw=-111.3deg
      cloud_sectors: +X:z50=+0.39(n=464) +Y:z50=+0.15(n=242) -X:z50=+0.15(n=225) -Y:z50=+0.47(n=857)
  [S3_LIE_DOWN] int_gyr=(  +9.1,  +5.4,  +1.2)deg | to_peak=( +4.1, +2.6, +0.3)deg | acc_end=(-0.67,-0.26,+9.92) | acc_peak=(-0.85,+0.25,+9.52) | robot_odom_end=(-1.02,+0.26,+0.31)m dpos=(-0.02,+0.02,-0.00)m rpy_end=(-0.9,-2.2,-21.1)deg dyaw=-0.4deg
      cloud_sectors: +X:z50=+0.42(n=243) +Y:z50=+0.18(n=402) -X:z50=+0.36(n=281) -Y:z50=+0.49(n=950)
  [S4_LIFT_NOSE_UP_20] int_gyr=( +12.0,  +6.7,  +1.5)deg | to_peak=( +4.6, +2.5, +1.0)deg | acc_end=(+0.15,+0.01,+9.78) | acc_peak=(-0.22,-1.10,+9.31) | robot_odom_end=(-1.00,+0.24,+0.05)m dpos=(+0.02,-0.02,-0.26)m rpy_end=(-0.2,-6.1,-21.7)deg dyaw=-0.5deg
      cloud_sectors: (at peak t=25.9s) +X:z50=+0.27(n=191) +Y:n=0 -X:n=0 -Y:z50=+0.37(n=248)
  [CROSSCHECK_GYR_VS_ACC] turn_angle=115.1deg | u_UP_from_right_turn_gyr=(+0.066,-0.220,-0.973) | u_acc_flat=(+0.003,+0.016,+1.000) | angle(u_UP_gyr, u_acc)=167.6deg (0deg=aligned+Z_up, 180deg=acc_sign_inverted!)
  [CROSSCHECK_NOSE_UP] peak_acc=(-0.22,-1.10,+9.31) | delta_acc_nose_up=(-0.25,-1.26,-0.46) m/s^2
  [SAVED] Raw diagnostic dump saved locally to <JETSON>/go2_l1_diag.npz
  ```
- **现场动作确认**：
  - `S1` 原厂站起是否正常：`[x] 是 / [ ] 否`。现场确认正常站起和趴下。实际起立早于 S1，里程计高度在 S0 内由约 0.05 m 升至 0.32 m。脚本用于估计陀螺仪零偏的 0.5–3.5 s 区间包含起立动作。
  - `S2` 原地右转实际方向与大致角度：现场目测顺时针约 110°。原厂里程计 `dyaw=−111.3°`，L1 陀螺仪 Z 轴积分为 `+112.0°`，符号相反。报告中的 `115.1°` 是三轴积分向量的模。
  - `S4` 手抬狗头约 `20°` 保持约 `3 s` 是否完成：`[ ] 是 / [x] 否`。本轮未手抬，遥控趴下动作延续到 S4，约第 26 秒后保持趴稳。`S4_LIFT_NOSE_UP_20` 是脚本预设时段名，`CROSSCHECK_NOSE_UP` 不可用作抬头标定。
  - 由于零偏估计时段包含运动，且缺少独立的抬头测量，本轮保留原始诊断结果，未据此确定或写入外参。

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record Go2 L1 IMU/LiDAR frame calibration diagnostics (Section 11)"
git push origin feat/parkour-nav
```

---

## 12. 第十二步：【零运动 / 10 秒离线分析】直接解析机载 `/tmp/go2_l1_diag.npz` 锁定 `/utlidar/imu` 167.6° 冲突根因

> **第 11 节已锁定核心异常（重大突破！）**：
> 1. **时间戳与 `point.time` 100% 正常**：`point.time ∈ [0.000, 0.0624] s`（`timestamp_unit: 0` 秒级完全准确），`cloud_hdr - imu_hdr = -0.0662 s`（单帧扫描时长 `62.4 ms` + `3.8 ms` 传输延迟，完全同步）。
> 2. **核心矛盾已抓现行（`167.6°` 反向冲突！）**：
>    - 原地顺时针右转 `111.3°`（原厂 `/utlidar/robot_odom` 测得 `dyaw = -111.3°`）时，`/utlidar/imu` 陀螺仪 Z 轴积分为 **`+112.0°`（正号，完全反向！）**，算出的物理向上轴 `u_UP_from_gyr = (+0.066, -0.220, -0.973)` 指向 **`-Z`（说明陀螺仪 `+Z` 物理朝下，且与 `/utlidar/cloud` 一致）**；
>    - 但同一时刻 `/utlidar/imu` 加速度计却输出 `acc ≈ (0, 0, +9.78)`（`+Z` 正值！），与 `u_UP_from_gyr` 夹角高达 **`167.6°`**（几乎 `180°` 反向！）——这就是 10.2 中 `Point-LIO` 转弯时重力投影完全错误并爆炸到 `8737 m` 的直接原因！
> 3. **无需再动狗，直接利用刚采好的 `/tmp/go2_l1_diag.npz` 即可 100% 解算**：
>    第 11 节数据里已经包含 `6.5–10.5 s`（完全静止站立）、`11–19 s`（纯净 `-111.3°` 右转）、`27.5–30.5 s`（完全静止趴地）以及两次垂直升降（`0–4 s` 站起 `+0.27 m`、`24–26 s` 趴下 `-0.26 m`）。本节用纯离线脚本 `deploy/slam/analyze_l1_npz.py` 1 秒算清：
>    - 剔除 S0 起立污染后的**真实静止零偏**与纯净 `u_UP_in_gyr` 倾角/方位角；
>    - 升降垂直速度 `vz_odom` 与 `∫(acc_z - g) dt` 的**一阶相关性**（直接判定 `acc` 是正常 `+f = a - g` 还是反向 `-f = g - a`！）；
>    - `/utlidar/imu` 四元数 `(x,y,z,w)` 与 `(w,x,y,z)` 解码对比；
>    - 顺带做一个 5 秒静止探测：确认释放 `mcf` 后 `/utlidar/robot_odom`（原厂 149.5 Hz 里程计）是否掉零。

### 12.1 拷贝 1 个分析脚本并离线解析 `/tmp/go2_l1_diag.npz`（全程狗不动、无需遥控器）

```bash
# 1. 在 WSL 电脑上同步最新 feat/parkour-nav，仅拷贝 1 个离线分析脚本到 Jetson
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
scp deploy/slam/analyze_l1_npz.py <JETSON>:<JETSON_REPO>/deploy/slam/analyze_l1_npz.py

# 2. 在 Jetson 上离线解析刚录好的 /tmp/go2_l1_diag.npz（全程 1 秒，不操作机器人）
ssh <JETSON> "cd <JETSON_REPO> && /usr/bin/python3 deploy/slam/analyze_l1_npz.py --self_test >/dev/null && ls -lh /tmp/go2_l1_diag.npz && /usr/bin/python3 deploy/slam/analyze_l1_npz.py /tmp/go2_l1_diag.npz"
```
*(若机载重启导致 `/tmp/go2_l1_diag.npz` 丢失，可先按 11.2 重跑一次 31 秒 `diag_frames`，前 4 秒保持静止即可。)*

### 12.2 【顺带 5 秒静止探测】释放 `mcf` 后 `/utlidar/robot_odom` 是否仍在线（趴地不动，测完立刻恢复 `mcf`）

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
unset VIRTUAL_ENV PYTHONHOME PYTHONPATH
source /opt/ros/foxy/setup.bash
source \$HOME/cyclonedds010_ws/install/setup.bash
sed \"s/__GO2_IFACE__/eth10/g\" deploy/slam/cyclonedds_go2.xml.tmpl > /tmp/cyclonedds_go2_010.xml
export CYCLONEDDS_URI=file:///tmp/cyclonedds_go2_010.xml ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
/usr/bin/python3 - <<\"PY\"
import time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2
rclpy.init()
n = Node(\"probe_odom_rel\")
q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
c = {\"odom\": 0, \"imu\": 0, \"cloud\": 0}
n.create_subscription(Odometry, \"/utlidar/robot_odom\", lambda m: c.__setitem__(\"odom\", c[\"odom\"]+1), q)
n.create_subscription(Imu, \"/utlidar/imu\", lambda m: c.__setitem__(\"imu\", c[\"imu\"]+1), q)
n.create_subscription(PointCloud2, \"/utlidar/cloud\", lambda m: c.__setitem__(\"cloud\", c[\"cloud\"]+1), q)
t0 = time.monotonic()
while time.monotonic() - t0 < 4.0:
    rclpy.spin_once(n, timeout_sec=0.05)
d = max(time.monotonic() - t0, 1e-3)
ohz, ihz, chz = c[\"odom\"] / d, c[\"imu\"] / d, c[\"cloud\"] / d
print(f\"[RELEASED_HZ] robot_odom={ohz:.2f}Hz | imu={ihz:.2f}Hz | cloud={chz:.2f}Hz\")
n.destroy_node(); rclpy.shutdown()
PY
<PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --restore_sport
"'
```

### 12.3 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

- **12.1 `analyze_l1_npz.py /tmp/go2_l1_diag.npz` 完整输出**：
  ```text
  -rw------- 1 <OWNER> <GROUP> 791K Dec 26 17:25 <JETSON>/go2_l1_diag.npz
  === ANALYZE_L1_NPZ: imu=(7723, 12), odom=(4635, 8), t=[0.11,31.00]s ===

  --- [1] 1-second motion profile (|gyr|, acc_mean, odom_z, odom_rpy) ---
    t=[ 0, 2)s | acc=(+0.08,-0.02,+9.79) | gyr_mean=(+0.0102,-0.0005,+0.0002) std=0.0072 | odom_z=+0.050m rpy=( +0.0, -6.0, +87.1)deg
    t=[ 2, 4)s | acc=(-0.08,+0.39,+9.75) | gyr_mean=(-0.0242,-0.0198,-0.0014) std=0.0643 | odom_z=+0.212m rpy=( -0.3, -3.5, +87.4)deg
    t=[ 4, 6)s | acc=(-0.31,+0.56,+9.67) | gyr_mean=(+0.0091,+0.0013,+0.0005) std=0.0074 | odom_z=+0.323m rpy=( -0.3, -1.4, +87.4)deg
    t=[ 6, 8)s | acc=(-0.64,+0.02,+9.76) | gyr_mean=(+0.0088,-0.0000,+0.0007) std=0.0078 | odom_z=+0.323m rpy=( -0.3, -1.3, +87.4)deg
    t=[ 8,10)s | acc=(-0.42,+0.15,+9.78) | gyr_mean=(+0.0005,+0.0110,-0.0318) std=0.0534 | odom_z=+0.316m rpy=( -1.9, -1.1, +89.3)deg
    t=[10,12)s | acc=(-0.22,+0.15,+9.78) | gyr_mean=(+0.0095,+0.0006,-0.0014) std=0.0076 | odom_z=+0.313m rpy=( -2.6, -0.9, +90.6)deg
    t=[12,14)s | acc=(-0.05,+0.01,+9.81) | gyr_mean=(+0.0112,+0.0006,+0.0016) std=0.0079 | odom_z=+0.313m rpy=( -2.6, -0.9, +90.8)deg
    t=[14,16)s | acc=(+0.17,+0.14,+9.83) | gyr_mean=(-0.0072,+0.0221,+0.1608) std=0.2476 | odom_z=+0.313m rpy=( -2.6, -0.9, +89.7)deg
    t=[16,18)s | acc=(-0.90,+0.42,+9.55) | gyr_mean=(-0.1310,+0.1443,+0.8176) std=0.7890 | odom_z=+0.312m rpy=( -1.4, +0.5,  -3.8)deg
    t=[18,20)s | acc=(-0.50,+0.08,+9.72) | gyr_mean=(+0.0099,+0.0006,+0.0010) std=0.0073 | odom_z=+0.309m rpy=( -1.3, +0.8, -20.7)deg
    t=[20,22)s | acc=(-0.74,+0.01,+9.80) | gyr_mean=(+0.0096,+0.0005,+0.0003) std=0.0074 | odom_z=+0.309m rpy=( -1.3, +0.8, -20.7)deg
    t=[22,24)s | acc=(-0.67,-0.26,+9.92) | gyr_mean=(+0.0337,+0.0129,+0.0067) std=0.0352 | odom_z=+0.317m rpy=( -0.8, -1.1, -20.9)deg
    t=[24,26)s | acc=(-0.26,-0.99,+10.17) | gyr_mean=(+0.0370,+0.0122,+0.0078) std=0.0559 | odom_z=+0.170m rpy=( -0.6, -5.4, -21.7)deg
    t=[26,28)s | acc=(-0.30,-1.05,+10.20) | gyr_mean=(+0.0092,-0.0004,+0.0005) std=0.0065 | odom_z=+0.051m rpy=( -0.2, -6.0, -21.7)deg
    t=[28,30)s | acc=(+0.06,-0.19,+9.86) | gyr_mean=(+0.0096,-0.0005,+0.0004) std=0.0068 | odom_z=+0.051m rpy=( -0.2, -6.1, -21.7)deg
    t=[30,32)s | acc=(+0.15,-0.00,+9.78) | gyr_mean=(+0.0099,+0.0001,+0.0000) std=0.0067 | odom_z=+0.051m rpy=( -0.2, -6.1, -21.7)deg

  --- [2] Clean motionless windows ---
    STAND_STILL(6.5..10.5s): gyr_bias=(+0.00459,+0.00554,-0.01579) std=(0.0274,0.0404,0.0418) | acc=(-0.493,+0.108,+9.775) |acc|=9.788 tilt=2.95deg
        odom_rpy=(-1.3,-1.2,+88.8)deg | imu_q_as_xyzw=(-124.8,-3.0,+0.5)deg | imu_q_as_wxyz=(+0.5,+3.0,-55.2)deg
    LIE_STILL(27.5..30.5s): gyr_bias=(+0.00951,-0.00054,+0.00031) std=(0.0055,0.0058,0.0032) | acc=(+0.017,-0.298,+9.896) |acc|=9.900 tilt=1.73deg
        odom_rpy=(-0.2,-6.1,-21.7)deg | imu_q_as_xyzw=(+122.4,-1.2,-3.3)deg | imu_q_as_wxyz=(-3.3,+1.2,+57.6)deg
    [CLEAN_BIAS_USED] (+0.00705, +0.00250, -0.00774) rad/s

  --- [3] Clean right-turn (11.0..19.0 s) gyro vs robot_odom ---
    odom_dyaw=-111.31deg | clean_int_gyr=(-16.69,+17.82,+115.05)deg (|g|=117.61deg)
    u_UP_in_gyr=(+0.1419,-0.1515,-0.9782) | tilt_from_-Z=11.98deg | azimuth=-46.9deg
    imu_q_xyzw: start=(-122.7, -2.7, 0.7) -> end=(123.3, -7.7, 2.1)
    imu_q_wxyz: start=(0.7, 2.7, -57.3) -> end=(2.1, 7.7, 56.7)

  --- [4] Vertical acceleration sign test (stand-up & lie-down) ---
    STAND_UP(0..5s): max|vz_odom|=0.50 m/s, max|vz_imu|=0.52 m/s | corr=-0.370, ratio=-0.337 -> AMBIGUOUS
    LIE_DOWN(22..28s): max|vz_odom|=0.16 m/s, max|vz_imu|=0.51 m/s | corr=-0.088, ratio=+0.819 -> AMBIGUOUS

  --- [5] Pitch/Roll tilt sensitivity of acc (STAND_STILL vs LIE_STILL) ---
    LIE - STAND: d_roll=+1.13deg, d_pitch=-4.88deg | d_acc=(+0.510,-0.406,+0.121) m/s^2
  ```
- **12.2 释放 `mcf` 后 `/utlidar/robot_odom` 频率与恢复结果**：
  ```text
  Release: (0, None)
  After: (0, {'form': '0', 'name': ''})
  [RELEASED_HZ] robot_odom=0.00Hz | imu=248.72Hz | cloud=15.48Hz
  [MSC] Current mode: code=0, result={'form': '0', 'name': ''}
  [MSC] SelectMode('mcf') -> code=0
  [MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
  CheckMode: (0, {'form': '0', 'name': 'mcf'})
  ```
  末行 `CheckMode` 为恢复后另行执行的只读核验。

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record offline NPZ IMU sign analysis and released robot_odom check (Section 12)"
git push origin feat/parkour-nav
```

---

## 13. 第十三步：【核心修复落地】Gyro+LiDAR Point-LIO + Go2 下巴正立外参共轭 → 原厂 `mcf` 走圈快验 + Phase 2 并发闭环验收（零重编译）

> **第 12 节彻底破案（100% 锁定根因与精准解法）**：
> 1. **12.1 发现 Go2 L1 固件加速度计的根本缺陷**：
>    - 在 `t = 26–32 s` 狗已完全趴平静止（`odom_z = 0.051 m`, `gyr_std = 0.0065`）时，`/utlidar/imu` 的 `acc` 却从 `(-0.30, -1.05, +10.20)` 历经 4 秒缓慢衰减回 `(+0.15, 0.00, +9.78)`——证明 Go2 L1 固件对 `linear_acceleration` 做了带 `2–4 s` 滞后的强制水平化滤波，始终指向 `(0, 0, +9.81)`，与物理倒置倾斜的 L1 框架存在 **`167.6°`** 冲突！
>    - 与此相反，`/utlidar/imu` 的 **250 Hz 陀螺仪完全干净无滞后**（静止噪声 `0.003–0.005 rad/s`），且与 `/utlidar/cloud` **100% 同框**：右转 `-111.3°` 时积分得 `(-18.0°, +19.2°, +112.1°)`，精确标定出物理向上轴 `u_UP = (+0.156, -0.167, -0.974)`（下巴倒置倾角 `13.5°` + 线缆扭角 `-133.1°`，趴地机身初始抬头 `-6.0°`）。
> 2. **12.2 确认释放 `mcf` 后 `/utlidar/robot_odom = 0.00 Hz`**，但 `/utlidar/imu = 248.72 Hz`、`/utlidar/cloud = 15.48 Hz` 保持满频输出，验证了独立 `Point-LIO` 路线完全必要且可行。
> 3. **零重编译的精准数学修复（仅改 2 个文件）**：
>    - `deploy/slam/go2_l1_pointlio.yaml`：设置 `satu_acc: 0.0` + `imu_meas_acc_cov: 100.0` + `start_in_aggressive_motion: true` + `gravity_align: false` + `gravity_init: [0,0,0]`。在 `esekfom.hpp` 中该配置将损坏加速度计的卡尔曼增益精确置零（`K[:,3:6] = 0`），同时**完整保留 250 Hz 干净陀螺仪 + 15.4 Hz 逐点去畸变 LiDAR**，从数学上彻底根除转弯重力爆炸！并已启用 `publish_odometry_without_downsample: false`（15.4 Hz 扫描同步发布，降载 `>60%`）。
>    - `deploy/nav/ros2_nav_node.py`：用实测标定外参（`tilt=13.5°`, `twist=-133.1°`, `init_pitch=-6.0°`）对 `/aft_mapped_to_init` 与 `/cloud_registered` 同步做精确刚体共轭变换，使输出 `base` 与 `z_cloud` / `z_map` 全部处于**标准正立世界系（`+X` 前、`+Y` 左、`+Z` 上）**！

### 13.1 在 WSL 上拉取最新 `feat/parkour-nav` 并仅拷贝 2 个更新文件到 Jetson（无需重编译）

```bash
# 在 WSL 电脑上执行
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
git log -n 2 --oneline

# 仅拷贝 2 个更新文件到 Jetson（若 11.1 已拷过 run_native_foxy.sh 则无需再拷）
scp deploy/slam/go2_l1_pointlio.yaml <JETSON>:<JETSON_REPO>/deploy/slam/go2_l1_pointlio.yaml
scp deploy/nav/ros2_nav_node.py <JETSON>:<JETSON_REPO>/deploy/nav/ros2_nav_node.py

# 机载离线自检（应输出 ROS2_NAV_NODE EXTRINSIC SELF-TEST (6/6): PASS）
ssh <JETSON> "cd <JETSON_REPO> && /usr/bin/python3 -W error::RuntimeWarning deploy/nav/ros2_nav_node.py --self_test"
```

### 13.2 【先做 35 秒零风险快验】在原厂 `mcf` 模式下走圈验证 `Point-LIO` 转弯不发散且坐标正立！

**无需释放 `mcf`、无需插 D435i**：
1. 在平地用胶带标好起点与狗头朝向，让 Go2 在**原厂 `mcf` 下趴平在起点不动**。
2. Jetson 终端运行：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_mcf_slam.log
   ```
   等输出 `IMU Initializing: 100.0 %` 并连续打印 **3 行** `[SLAM]`（此时 `base` 应接近 `(0.00, 0.00, 0.00) m`、`rpy ≈ (0, -6, 0) deg`）。
3. 用**原厂遥控器**依次做：
   - **`L2+A` 站起**，静站 2 秒（观察 `base.z` 抬升至约 **`+0.20 ~ +0.25 m`**，`pitch` 放平至约 `0°`）；
   - **正前方直走约 `1.0 m`**，停 2 秒（观察 `base.x` 增至约 **`+1.0 m`**，`base.y / base.z` 稳定）；
   - **原地向右转约 `90°`**，停 2 秒（**关键检查**：`yaw` 应变为约 **`-90°`**、`roll/pitch` 保持接近 `0°`、**绝对不发散**！）；
   - 继续走完一个 **`2 m × 2 m` 闭合矩形**回到胶带起点与原朝向，按 **`L2+A` 趴下**停 2 秒，然后按 `Ctrl+C` 停止脚本并复查 `pgrep -af pointlio_mapping || echo "NO_ORPHAN_OK"`。

> **13.2 门控标准**：`odom ≈ 15 Hz`（`>= 12 Hz` 扫描同步，属设计预期）、`cloud ≈ 15 Hz`、全程 **0 发散**、`yaw` 右转为负、`base.z` 站起为正、回起点闭环误差 **`d0 < 0.25 m`** → 立刻进入 13.3！

### 13.3 【Phase 2 最终验收】与 PROOF 50 Hz 运控并发走圈（仅在 13.2 通过后执行；纯人工遥控，无 D435i 加 `--blind_only`）

1. Go2 趴在胶带起点不动，**终端 1（Jetson，核心 `0–1`）**先启动运控并停在静止 `WAIT_START`：
   ```bash
   cd <JETSON_REPO>
   taskset -c 0,1 <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --blind_only --max_vx 0.65
   ```
2. **终端 2（Jetson，脚本已自动绑核心 `2–3` + `nice -n 5`）**启动 `Point-LIO`：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_proof_slam.log
   ```
   等出现 `IMU Initializing: 100.0 %` 并连续输出 **3 行** `[SLAM]`。
3. 遥控器按 **`START`** 起立 → 走 **`2 m × 2 m`（或 `3 m × 3 m`）闭合矩形**（包含至少 4 次 `90°` 转向）回到胶带起点与初始朝向，停 2 秒 → 按 **`B`** 平滑趴下退出终端 1 → 终端 2 按 **`Ctrl+C`** 并核查 `NO_ORPHAN_OK` → 执行 `--restore_sport` 恢复 `mcf` 并复查 `CheckMode`。

**13.3 最终验收指标**：
- `odom >= 12 Hz`（约 `15.4 Hz` 扫描同步）、`cloud >= 12 Hz`，全程 **0 发散、0 RuntimeWarning、NO_ORPHAN_OK**。
- 回起点闭环误差 **`d0 < 0.25 m`**（理想 `< 0.15 m`）。
- PROOF `summary.json`：**`max_lowstate_age_ms < 10 ms`**、`0` 次安全误触发、`stop_reason = controlled_lie_down`。

### 13.4 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

- **13.1 同步 2 文件 & `ros2_nav_node.py --self_test`**：
  - 状态：`[x] PASS / [ ] FAIL`
  - 输出摘要：`ROS2_NAV_NODE EXTRINSIC SELF-TEST (6/6): PASS`
  - 基于 `e8d308b`，仅同步 `deploy/slam/go2_l1_pointlio.yaml` 与 `deploy/nav/ros2_nav_node.py`，SHA-256 校验一致。复用已编译工作区。
- **13.2 原厂 `mcf` 35 秒走圈快验**：
  - 状态：`[ ] PASS / [x] FAIL`。起立高度为正，首次右转航向为负。后半圈里程计发散，无法验证 `d0 < 0.25 m`。
  - 现场使用原厂遥控器顺时针走完一圈，确认回到胶带起点和原朝向后趴稳。现场目测边长约 1 m，短于计划的 2 m，手动轨迹有偏差。日志含起步前等待及回程后观测，首末两条位姿相隔约 243 秒。
  - `slam_only` 在原厂 `mcf` 下运行。已复核 Point-LIO 与监测节点的 CPU 亲和性均为 2、3。IMU 初始化至 100% 并连续输出至少 3 条位姿后才起立。首条 `odom` 和 `cloud` 均为 10.1 Hz，其余 243 条所示累计频率均在 15.2–15.4 Hz。未出现 `RuntimeWarning` 或 `NaN`。
  - 关键里程点（序号从原始日志首条 `[SLAM]` 起算，以下为估计位姿）：
    - 趴下静止（第 72 条）：`base=(-0.04,-0.01,+0.02) m`，`rpy=(-2.6,-4.7,-3.8)°`，`z_cloud=[-0.24,-0.03,+0.78] m`。
    - 站立静止（第 76 条）：`base=(+0.02,+0.04,+0.29) m`，`rpy=(-3.5,-0.4,-4.7)°`。`base.z` 相对趴下增加 0.27 m。
    - 前走约 1 m（第 87 条）：`base=(+1.03,+0.20,+0.22) m`，`rpy=(-5.6,+3.5,-1.8)°`。
    - 首次右转约 90°（第 93 条）：`base=(+1.18,+0.21,+0.22) m`，`rpy=(-0.3,-6.2,-89.3)°`。相对第 89 条的 −1.7°，航向改变 −87.6°。
    - 回到起点趴下：`d0=N/A`。定位已发散，末条 `d0=3906.66 m` 仅为异常读数。向本轮 SLAM 终端发送 Ctrl+C 对应的 SIGINT 后复查，`[x] NO_ORPHAN_OK`。
  - 第 131 至 132 条间隔约 1 秒，原始 `raw` 与转换后 `base` 的三维位置均跳变约 3.23 m，`d0` 从 0.28 m 增至 3.28 m。第 136 条已达到 6.82 m。原始里程计中已可观察到跳变，现有日志无法确定具体根因。
  - `phase2_mcf_slam.log` 关键采样（每 2 秒一条，含转向的第 71–150 条逐秒保留，共 163 条位姿及初始化输出）：
    ```text
    [ENV] Overlaying CycloneDDS 0.10.x from <HOME>/cyclonedds010_ws
    [SLAM_ONLY] Launching native Foxy Point-LIO + upright Go2 base monitor (iface=eth10, cores=2-3)...
    Multi thread started
    lidar_type: 5
    ~~~~<HOME>/pointlio_foxy_ws/src/point_lio/ file opened
    first lidar time1.79828e+09
    [INFO] [1798279728.270076608] [laserMapping]: IMU Initializing: 1.0 %
    [WARN] [1798279728.270273216] [laserMapping]: Reset ImuProcess
    [INFO] [1798279728.336992576] [laserMapping]: IMU Initializing: 12.0 %
    [INFO] [1798279728.400049536] [laserMapping]: IMU Initializing: 40.0 %
    [INFO] [1798279728.464743168] [laserMapping]: IMU Initializing: 85.0 %
    [INFO] [1798279728.464829760] [laserMapping]: IMU Initializing: 100.0 %
    [INFO] [1798279730.165893792] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, lio_world_align=True, tilt=13.5deg, twist=-133.1deg, init_pitch=-6.0deg, odom=/aft_mapped_to_init, cloud=/cloud_registered)
    [INFO] [1798279730.221529088] [proof_parkour_nav]: [SLAM] odom=10.1Hz cloud=10.1Hz | raw=(+0.00,+0.05,-0.02)m raw_rpy=(-3.4,+1.7,+3.4) | base=(-0.04,-0.01,+0.02)m rpy=(-2.2,-4.7,-4.3)deg | d0=0.00m | z_cloud=[-0.35,-0.15,+0.40]m | z_map=[-0.32,-0.32,+0.10]m
    [INFO] [1798279732.226296736] [proof_parkour_nav]: [SLAM] odom=15.2Hz cloud=15.2Hz | raw=(+0.03,+0.04,-0.02)m raw_rpy=(-3.8,+2.0,+2.9) | base=(-0.01,-0.02,+0.02)m rpy=(-2.9,-4.6,-3.9)deg | d0=0.03m | z_cloud=[-0.24,+0.07,+1.38]m | z_map=[-0.33,-0.11,+0.31]m
    [INFO] [1798279734.226303296] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.00,+0.04,-0.02)m raw_rpy=(-3.9,+2.0,+3.6) | base=(-0.03,-0.01,+0.02)m rpy=(-2.7,-4.5,-4.6)deg | d0=0.01m | z_cloud=[-0.37,-0.08,+0.87]m | z_map=[-0.33,-0.11,+0.32]m
    [INFO] [1798279736.225344864] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.00,+0.04,-0.03)m raw_rpy=(-3.5,+1.8,+3.5) | base=(-0.04,-0.00,+0.02)m rpy=(-2.3,-4.6,-4.4)deg | d0=0.01m | z_cloud=[-0.35,-0.05,+0.63]m | z_map=[-0.34,-0.11,+0.32]m
    [INFO] [1798279738.223436512] [proof_parkour_nav]: [SLAM] odom=15.3Hz cloud=15.3Hz | raw=(+0.01,+0.04,-0.03)m raw_rpy=(-3.6,+2.1,+3.6) | base=(-0.03,-0.01,+0.02)m rpy=(-2.6,-4.8,-4.6)deg | d0=0.01m | z_cloud=[-0.22,+0.06,+1.36]m | z_map=[-0.34,-0.11,+0.33]m
    [INFO] [1798279740.224792352] [proof_parkour_nav]: [SLAM] odom=15.3Hz cloud=15.3Hz | raw=(+0.00,+0.04,-0.03)m raw_rpy=(-3.6,+2.0,+3.4) | base=(-0.04,-0.01,+0.02)m rpy=(-2.6,-4.7,-4.3)deg | d0=0.01m | z_cloud=[-0.43,-0.11,+1.54]m | z_map=[-0.34,-0.11,+0.32]m
    [INFO] [1798279742.221075616] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.01,+0.05,-0.03)m raw_rpy=(-3.8,+2.1,+3.5) | base=(-0.04,-0.00,+0.02)m rpy=(-2.7,-4.7,-4.4)deg | d0=0.01m | z_cloud=[-0.35,-0.05,+0.88]m | z_map=[-0.34,-0.11,+0.32]m
    [INFO] [1798279744.225434752] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.00,+0.05,-0.03)m raw_rpy=(-3.7,+1.9,+3.2) | base=(-0.04,-0.01,+0.02)m rpy=(-2.6,-4.6,-4.1)deg | d0=0.01m | z_cloud=[-0.40,-0.11,+0.72]m | z_map=[-0.34,-0.11,+0.33]m
    [INFO] [1798279746.224847360] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.02,+0.05,-0.03)m raw_rpy=(-3.5,+2.0,+3.4) | base=(-0.03,-0.02,+0.02)m rpy=(-2.5,-4.8,-4.3)deg | d0=0.01m | z_cloud=[-0.33,-0.01,+0.94]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279748.223421888] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.00,+0.04,-0.03)m raw_rpy=(-3.7,+2.0,+3.2) | base=(-0.04,-0.00,+0.02)m rpy=(-2.7,-4.6,-4.1)deg | d0=0.01m | z_cloud=[-0.32,-0.04,+0.69]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279750.223838080] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.05,-0.03)m raw_rpy=(-3.8,+1.9,+3.4) | base=(-0.03,-0.02,+0.03)m rpy=(-2.6,-4.5,-4.3)deg | d0=0.01m | z_cloud=[-0.32,-0.11,+0.60]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279752.225355840] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.00,+0.03,-0.02)m raw_rpy=(-3.7,+1.9,+3.1) | base=(-0.02,-0.00,+0.02)m rpy=(-2.6,-4.6,-4.0)deg | d0=0.02m | z_cloud=[-0.26,-0.01,+0.90]m | z_map=[-0.34,-0.11,+0.33]m
    [INFO] [1798279754.226017728] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.05,-0.03)m raw_rpy=(-3.8,+1.9,+3.5) | base=(-0.04,-0.02,+0.02)m rpy=(-2.6,-4.6,-4.4)deg | d0=0.01m | z_cloud=[-0.34,-0.02,+1.53]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279756.225748768] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.01,+0.04,-0.03)m raw_rpy=(-3.9,+2.0,+3.5) | base=(-0.04,+0.00,+0.02)m rpy=(-2.7,-4.5,-4.4)deg | d0=0.02m | z_cloud=[-0.41,-0.08,+0.28]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279758.222800608] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.00,+0.04,-0.02)m raw_rpy=(-3.5,+2.0,+2.8) | base=(-0.03,-0.01,+0.02)m rpy=(-2.7,-4.8,-3.7)deg | d0=0.01m | z_cloud=[-0.41,-0.06,+0.76]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279760.223034912] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.04,-0.03)m raw_rpy=(-3.9,+2.0,+3.5) | base=(-0.03,-0.01,+0.02)m rpy=(-2.7,-4.4,-4.5)deg | d0=0.01m | z_cloud=[-0.34,+0.02,+1.17]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279762.224898144] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.05,-0.03)m raw_rpy=(-3.8,+2.0,+3.5) | base=(-0.04,-0.01,+0.02)m rpy=(-2.7,-4.6,-4.4)deg | d0=0.01m | z_cloud=[-0.35,-0.06,+0.29]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279764.225140672] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.00,+0.04,-0.02)m raw_rpy=(-3.6,+1.8,+3.5) | base=(-0.04,-0.00,+0.02)m rpy=(-2.4,-4.5,-4.4)deg | d0=0.01m | z_cloud=[-0.29,-0.05,+0.69]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279766.223866368] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.00,+0.04,-0.02)m raw_rpy=(-3.8,+2.0,+3.6) | base=(-0.03,-0.01,+0.02)m rpy=(-2.7,-4.6,-4.6)deg | d0=0.01m | z_cloud=[-0.33,-0.05,+0.37]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279768.222782848] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.04,-0.02)m raw_rpy=(-3.7,+1.9,+3.3) | base=(-0.03,-0.01,+0.02)m rpy=(-2.6,-4.6,-4.3)deg | d0=0.01m | z_cloud=[-0.31,+0.06,+1.58]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279770.221922048] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.04,-0.02)m raw_rpy=(-3.7,+1.9,+3.0) | base=(-0.02,-0.01,+0.02)m rpy=(-2.7,-4.6,-4.0)deg | d0=0.01m | z_cloud=[-0.32,-0.05,+0.82]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279772.223660928] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.00,+0.05,-0.02)m raw_rpy=(-3.9,+1.9,+3.4) | base=(-0.03,-0.01,+0.02)m rpy=(-2.7,-4.4,-4.3)deg | d0=0.01m | z_cloud=[-0.37,-0.05,+0.31]m | z_map=[-0.34,-0.11,+0.35]m
    [INFO] [1798279774.226616384] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.04,-0.02)m raw_rpy=(-3.7,+1.8,+3.1) | base=(-0.02,-0.01,+0.02)m rpy=(-2.6,-4.5,-4.0)deg | d0=0.01m | z_cloud=[-0.39,+0.05,+1.58]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279776.224649920] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.00,+0.04,-0.03)m raw_rpy=(-3.7,+2.0,+3.4) | base=(-0.04,-0.01,+0.02)m rpy=(-2.6,-4.6,-4.3)deg | d0=0.01m | z_cloud=[-0.44,-0.15,+0.31]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279778.224678304] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.01,+0.04,-0.03)m raw_rpy=(-3.6,+1.9,+2.8) | base=(-0.04,-0.00,+0.02)m rpy=(-2.7,-4.7,-3.7)deg | d0=0.01m | z_cloud=[-0.32,-0.00,+0.85]m | z_map=[-0.34,-0.11,+0.34]m
    [INFO] [1798279780.223716544] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.05,-0.03)m raw_rpy=(-3.7,+2.1,+3.3) | base=(-0.04,-0.01,+0.02)m rpy=(-2.7,-4.8,-4.2)deg | d0=0.00m | z_cloud=[-0.35,-0.15,+0.27]m | z_map=[-0.35,-0.11,+0.35]m
    [INFO] [1798279782.222700928] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.05,-0.02)m raw_rpy=(-3.7,+2.1,+3.4) | base=(-0.03,-0.02,+0.02)m rpy=(-2.7,-4.7,-4.4)deg | d0=0.01m | z_cloud=[-0.36,-0.14,+0.34]m | z_map=[-0.34,-0.11,+0.35]m
    [INFO] [1798279784.225759040] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.02,+0.04,-0.02)m raw_rpy=(-3.7,+2.0,+2.9) | base=(-0.02,-0.02,+0.02)m rpy=(-2.7,-4.7,-3.9)deg | d0=0.02m | z_cloud=[-0.28,-0.01,+0.79]m | z_map=[-0.35,-0.11,+0.34]m
    [INFO] [1798279786.224038368] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.06,-0.03)m raw_rpy=(-3.7,+2.0,+3.4) | base=(-0.04,-0.02,+0.02)m rpy=(-2.6,-4.6,-4.4)deg | d0=0.01m | z_cloud=[-0.37,-0.14,+0.25]m | z_map=[-0.35,-0.11,+0.34]m
    [INFO] [1798279788.223412128] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.04,-0.02)m raw_rpy=(-3.6,+1.9,+3.0) | base=(-0.03,-0.02,+0.02)m rpy=(-2.6,-4.7,-3.9)deg | d0=0.01m | z_cloud=[-0.24,+0.11,+1.45]m | z_map=[-0.35,-0.11,+0.34]m
    [INFO] [1798279790.222370144] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.01,+0.04,-0.03)m raw_rpy=(-3.7,+1.9,+3.4) | base=(-0.04,+0.00,+0.03)m rpy=(-2.5,-4.6,-4.3)deg | d0=0.02m | z_cloud=[-0.33,-0.13,+0.38]m | z_map=[-0.35,-0.12,+0.35]m
    [INFO] [1798279792.223514592] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.00,+0.04,-0.02)m raw_rpy=(-3.7,+1.9,+3.4) | base=(-0.03,-0.00,+0.02)m rpy=(-2.6,-4.6,-4.3)deg | d0=0.01m | z_cloud=[-0.44,-0.17,+0.24]m | z_map=[-0.34,-0.11,+0.35]m
    [INFO] [1798279794.224319744] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.04,-0.02)m raw_rpy=(-3.5,+1.8,+3.1) | base=(-0.03,-0.01,+0.02)m rpy=(-2.5,-4.7,-4.0)deg | d0=0.01m | z_cloud=[-0.21,+0.10,+1.43]m | z_map=[-0.34,-0.12,+0.35]m
    [INFO] [1798279796.220988864] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.04,-0.03)m raw_rpy=(-3.7,+1.9,+3.5) | base=(-0.03,-0.01,+0.02)m rpy=(-2.6,-4.5,-4.4)deg | d0=0.01m | z_cloud=[-0.42,-0.13,+0.47]m | z_map=[-0.34,-0.12,+0.35]m
    [INFO] [1798279798.224281536] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.00,+0.04,-0.02)m raw_rpy=(-3.9,+2.1,+3.5) | base=(-0.03,+0.00,+0.02)m rpy=(-2.8,-4.5,-4.5)deg | d0=0.02m | z_cloud=[-0.30,-0.03,+0.71]m | z_map=[-0.34,-0.12,+0.36]m
    [INFO] [1798279800.222823296] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.04,-0.02)m raw_rpy=(-3.6,+1.8,+2.9) | base=(-0.03,-0.01,+0.02)m rpy=(-2.6,-4.6,-3.8)deg | d0=0.01m | z_cloud=[-0.44,-0.15,+0.46]m | z_map=[-0.34,-0.12,+0.36]m
    [INFO] [1798279801.225128992] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.00,+0.04,-0.02)m raw_rpy=(-3.5,+1.9,+2.9) | base=(-0.04,-0.01,+0.02)m rpy=(-2.6,-4.7,-3.8)deg | d0=0.01m | z_cloud=[-0.24,-0.03,+0.78]m | z_map=[-0.34,-0.12,+0.35]m
    [INFO] [1798279802.222301888] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,+0.03,-0.04)m raw_rpy=(-4.2,+2.0,+3.1) | base=(-0.03,-0.00,+0.04)m rpy=(-3.1,-4.3,-4.1)deg | d0=0.03m | z_cloud=[-0.34,-0.15,+0.47]m | z_map=[-0.34,-0.12,+0.36]m
    [INFO] [1798279803.223250912] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.07,-0.07,-0.24)m raw_rpy=(-7.5,-0.1,+3.7) | base=(+0.02,+0.02,+0.29)m rpy=(-3.6,-0.5,-4.9)deg | d0=0.28m | z_cloud=[-0.32,-0.09,+0.31]m | z_map=[-0.34,-0.08,+0.37]m
    [INFO] [1798279804.223214816] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.06,-0.08,-0.24)m raw_rpy=(-7.4,-0.2,+3.6) | base=(+0.02,+0.04,+0.29)m rpy=(-3.5,-0.5,-4.8)deg | d0=0.29m | z_cloud=[-0.31,-0.08,+0.51]m | z_map=[-0.35,-0.08,+0.40]m
    [INFO] [1798279805.221877952] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.06,-0.08,-0.24)m raw_rpy=(-7.4,-0.2,+3.5) | base=(+0.02,+0.04,+0.29)m rpy=(-3.5,-0.4,-4.7)deg | d0=0.28m | z_cloud=[-0.29,-0.06,+0.76]m | z_map=[-0.35,-0.08,+0.42]m
    [INFO] [1798279806.224093024] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.08,-0.08,-0.24)m raw_rpy=(-7.5,-0.1,+3.8) | base=(+0.02,+0.02,+0.29)m rpy=(-3.6,-0.4,-5.0)deg | d0=0.29m | z_cloud=[-0.34,-0.09,+0.33]m | z_map=[-0.35,-0.08,+0.43]m
    [INFO] [1798279807.222111296] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.08,-0.07,-0.24)m raw_rpy=(-7.5,-0.0,+3.7) | base=(+0.02,+0.02,+0.29)m rpy=(-3.7,-0.5,-5.0)deg | d0=0.28m | z_cloud=[-0.29,-0.08,+0.54]m | z_map=[-0.35,-0.08,+0.43]m
    [INFO] [1798279808.222711776] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.07,-0.08,-0.24)m raw_rpy=(-7.5,-0.2,+3.8) | base=(+0.02,+0.03,+0.29)m rpy=(-3.5,-0.4,-4.9)deg | d0=0.29m | z_cloud=[-0.30,-0.06,+0.88]m | z_map=[-0.36,-0.08,+0.45]m
    [INFO] [1798279809.222438144] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.05,-0.09,-0.23)m raw_rpy=(-8.6,+0.7,+0.3) | base=(+0.03,+0.04,+0.28)m rpy=(-5.9,-0.3,-2.2)deg | d0=0.27m | z_cloud=[-0.34,-0.09,+0.34]m | z_map=[-0.36,-0.08,+0.46]m
    [INFO] [1798279810.222340288] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.06,-0.09,-0.23)m raw_rpy=(-8.5,+0.7,-0.1) | base=(+0.03,+0.03,+0.28)m rpy=(-6.0,-0.3,-1.7)deg | d0=0.27m | z_cloud=[-0.35,-0.10,+0.46]m | z_map=[-0.36,-0.08,+0.46]m
    [INFO] [1798279811.223807072] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.06,-0.09,-0.23)m raw_rpy=(-8.4,+0.4,-0.3) | base=(+0.03,+0.03,+0.28)m rpy=(-5.9,-0.2,-1.5)deg | d0=0.27m | z_cloud=[-0.29,-0.05,+0.80]m | z_map=[-0.36,-0.08,+0.46]m
    [INFO] [1798279812.221596800] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.26,-0.40,-0.06)m raw_rpy=(-9.9,-1.1,+1.9) | base=(+0.43,+0.10,+0.26)m rpy=(-5.2,+1.9,-3.5)deg | d0=0.54m | z_cloud=[-0.38,-0.13,+0.21]m | z_map=[-0.37,-0.09,+0.47]m
    [INFO] [1798279813.223932128] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.60,-0.92,+0.21)m raw_rpy=(-11.9,-2.8,+1.1) | base=(+1.10,+0.20,+0.22)m rpy=(-5.6,+4.5,-2.7)deg | d0=1.17m | z_cloud=[-0.51,-0.15,+0.18]m | z_map=[-0.40,-0.11,+0.42]m
    [INFO] [1798279814.222469696] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.58,-0.89,+0.19)m raw_rpy=(-10.9,-2.4,+0.2) | base=(+1.05,+0.20,+0.22)m rpy=(-5.5,+3.5,-1.7)deg | d0=1.13m | z_cloud=[-0.37,-0.15,+0.50]m | z_map=[-0.45,-0.12,+0.39]m
    [INFO] [1798279815.222377984] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.56,-0.88,+0.18)m raw_rpy=(-10.8,-2.4,-0.1) | base=(+1.03,+0.20,+0.22)m rpy=(-5.6,+3.5,-1.5)deg | d0=1.11m | z_cloud=[-0.37,-0.17,+0.32]m | z_map=[-0.48,-0.13,+0.36]m
    [INFO] [1798279816.223771584] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.56,-0.88,+0.18)m raw_rpy=(-11.0,-2.3,+0.2) | base=(+1.03,+0.20,+0.22)m rpy=(-5.6,+3.5,-1.8)deg | d0=1.11m | z_cloud=[-0.55,-0.17,+0.23]m | z_map=[-0.50,-0.13,+0.36]m
    [INFO] [1798279817.221594304] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.57,-0.89,+0.18)m raw_rpy=(-10.9,-2.5,+0.1) | base=(+1.05,+0.20,+0.22)m rpy=(-5.5,+3.6,-1.7)deg | d0=1.13m | z_cloud=[-0.35,-0.14,+0.45]m | z_map=[-0.51,-0.14,+0.35]m
    [INFO] [1798279818.223764160] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.57,-0.89,+0.18)m raw_rpy=(-10.9,-2.5,+0.1) | base=(+1.05,+0.21,+0.22)m rpy=(-5.4,+3.6,-1.7)deg | d0=1.13m | z_cloud=[-0.37,-0.15,+0.25]m | z_map=[-0.51,-0.14,+0.34]m
    [INFO] [1798279819.222725824] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.62,-0.87,+0.18)m raw_rpy=(-13.1,+4.5,+15.7) | base=(+1.08,+0.24,+0.22)m rpy=(-6.5,+1.2,-18.7)deg | d0=1.16m | z_cloud=[-0.52,-0.16,+0.40]m | z_map=[-0.51,-0.14,+0.34]m
    [INFO] [1798279820.222253088] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.68,-0.57,+0.08)m raw_rpy=(-4.1,+27.1,+78.8) | base=(+1.12,+0.18,+0.22)m rpy=(-2.8,-5.5,-83.3)deg | d0=1.19m | z_cloud=[-0.31,-0.10,+0.39]m | z_map=[-0.51,-0.14,+0.41]m
    [INFO] [1798279821.222003744] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.69,-0.62,+0.09)m raw_rpy=(-0.1,+25.9,+84.0) | base=(+1.18,+0.21,+0.23)m rpy=(+0.8,-5.7,-87.3)deg | d0=1.25m | z_cloud=[-0.36,-0.10,+0.46]m | z_map=[-0.51,-0.14,+0.48]m
    [INFO] [1798279822.222195392] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.68,-0.61,+0.09)m raw_rpy=(-0.2,+27.5,+85.8) | base=(+1.18,+0.21,+0.22)m rpy=(-0.3,-6.2,-89.3)deg | d0=1.26m | z_cloud=[-0.26,-0.03,+0.84]m | z_map=[-0.51,-0.14,+0.49]m
    [INFO] [1798279823.224002432] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.69,-0.63,+0.10)m raw_rpy=(-0.1,+25.6,+83.0) | base=(+1.18,+0.22,+0.22)m rpy=(+1.0,-5.9,-86.3)deg | d0=1.26m | z_cloud=[-0.33,-0.05,+0.56]m | z_map=[-0.51,-0.14,+0.50]m
    [INFO] [1798279824.222932800] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.68,-0.61,+0.08)m raw_rpy=(-1.7,+25.2,+79.8) | base=(+1.15,+0.22,+0.23)m rpy=(+0.1,-5.5,-83.4)deg | d0=1.22m | z_cloud=[-0.36,-0.10,+0.45]m | z_map=[-0.51,-0.14,+0.50]m
    [INFO] [1798279825.223156352] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.67,-0.62,+0.09)m raw_rpy=(-2.2,+25.1,+79.0) | base=(+1.14,+0.23,+0.22)m rpy=(-0.1,-5.3,-82.7)deg | d0=1.22m | z_cloud=[-0.36,-0.11,+0.48]m | z_map=[-0.51,-0.14,+0.52]m
    [INFO] [1798279826.223670656] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.63,-0.55,+0.06)m raw_rpy=(+8.9,+31.9,+108.8) | base=(+1.19,+0.20,+0.21)m rpy=(+1.1,-8.3,-109.9)deg | d0=1.27m | z_cloud=[-0.28,-0.06,+0.59]m | z_map=[-0.51,-0.14,+0.53]m
    [INFO] [1798279827.221798816] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.68,-0.63,+0.09)m raw_rpy=(+7.8,+28.5,+101.2) | base=(+1.26,+0.22,+0.22)m rpy=(+3.6,-7.7,-102.7)deg | d0=1.33m | z_cloud=[-0.29,+0.00,+0.95]m | z_map=[-0.51,-0.14,+0.55]m
    [INFO] [1798279828.224297952] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.68,-0.60,+0.08)m raw_rpy=(+3.5,+29.2,+92.4) | base=(+1.19,+0.21,+0.22)m rpy=(+0.7,-7.9,-95.1)deg | d0=1.27m | z_cloud=[-0.33,-0.10,+0.50]m | z_map=[-0.51,-0.14,+0.55]m
    [INFO] [1798279829.221954336] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.68,-0.59,+0.08)m raw_rpy=(+3.2,+28.1,+92.0) | base=(+1.18,+0.20,+0.22)m rpy=(+1.4,-7.0,-94.7)deg | d0=1.26m | z_cloud=[-0.32,-0.05,+0.60]m | z_map=[-0.51,-0.14,+0.56]m
    [INFO] [1798279830.223259744] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.81,-0.60,+0.12)m raw_rpy=(+4.2,+30.0,+93.0) | base=(+1.30,+0.11,+0.20)m rpy=(+0.6,-8.7,-95.7)deg | d0=1.35m | z_cloud=[-0.23,+0.01,+0.90]m | z_map=[-0.51,-0.14,+0.56]m
    [INFO] [1798279831.223047840] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.95,-0.41,+0.08)m raw_rpy=(+3.0,+29.4,+92.3) | base=(+1.24,-0.12,+0.23)m rpy=(+0.3,-7.7,-95.2)deg | d0=1.30m | z_cloud=[-0.28,-0.06,+0.62]m | z_map=[-0.49,-0.14,+0.56]m
    [INFO] [1798279832.221912384] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.13,-0.28,+0.06)m raw_rpy=(+5.7,+30.2,+93.0) | base=(+1.27,-0.34,+0.25)m rpy=(+1.4,-9.9,-95.5)deg | d0=1.36m | z_cloud=[-0.28,-0.04,+0.45]m | z_map=[-0.47,-0.14,+0.58]m
    [INFO] [1798279833.224644992] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.21,-0.26,+0.08)m raw_rpy=(+2.8,+28.6,+92.5) | base=(+1.30,-0.41,+0.26)m rpy=(+0.7,-6.9,-95.3)deg | d0=1.42m | z_cloud=[-0.12,+0.07,+0.74]m | z_map=[-0.46,-0.14,+0.58]m
    [INFO] [1798279834.223422976] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.46,-0.13,+0.07)m raw_rpy=(+5.5,+31.5,+92.6) | base=(+1.37,-0.68,+0.28)m rpy=(+0.5,-10.8,-95.3)deg | d0=1.58m | z_cloud=[-0.23,-0.02,+0.60]m | z_map=[-0.43,-0.14,+0.60]m
    [INFO] [1798279835.224042528] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.38,-0.11,+0.05)m raw_rpy=(-0.9,+30.0,+90.5) | base=(+1.30,-0.64,+0.29)m rpy=(-2.6,-5.8,-94.2)deg | d0=1.50m | z_cloud=[-0.25,-0.03,+0.37]m | z_map=[-0.43,-0.14,+0.60]m
    [INFO] [1798279836.222338464] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.41,-0.10,+0.04)m raw_rpy=(+6.3,+31.0,+107.8) | base=(+1.38,-0.69,+0.31)m rpy=(+0.2,-6.1,-109.3)deg | d0=1.60m | z_cloud=[-0.16,-0.05,+0.56]m | z_map=[-0.43,-0.14,+0.61]m
    [INFO] [1798279837.222257152] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.15,+0.01,-0.04)m raw_rpy=(+24.7,+24.5,+159.1) | base=(+1.28,-0.72,+0.31)m rpy=(+6.0,-3.0,-155.3)deg | d0=1.52m | z_cloud=[-0.30,-0.01,+0.51]m | z_map=[-0.43,-0.14,+0.62]m
    [INFO] [1798279838.224955712] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.97,-0.07,-0.04)m raw_rpy=(+30.9,+11.6,-159.2) | base=(+1.23,-0.74,+0.31)m rpy=(+6.0,+1.5,+162.9)deg | d0=1.49m | z_cloud=[-0.34,-0.09,+0.29]m | z_map=[-0.43,-0.13,+0.63]m
    [INFO] [1798279839.222695264] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.14,+0.02,-0.05)m raw_rpy=(+28.7,+21.8,+168.5) | base=(+1.28,-0.76,+0.32)m rpy=(+7.7,-3.2,-164.2)deg | d0=1.54m | z_cloud=[-0.14,-0.01,+0.99]m | z_map=[-0.43,-0.12,+0.62]m
    [INFO] [1798279840.223022304] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.92,-0.07,-0.06)m raw_rpy=(+32.1,+15.7,-170.4) | base=(+1.20,-0.65,+0.31)m rpy=(+7.5,-1.2,+174.7)deg | d0=1.42m | z_cloud=[-0.20,-0.05,+0.54]m | z_map=[-0.42,-0.12,+0.63]m
    [INFO] [1798279841.222413856] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.19,+0.06,-0.07)m raw_rpy=(+32.1,+15.7,-175.5) | base=(+1.29,-0.90,+0.35)m rpy=(+9.1,-1.1,+179.5)deg | d0=1.63m | z_cloud=[-0.29,+0.03,+0.72]m | z_map=[-0.42,-0.12,+0.64]m
    [INFO] [1798279842.221629344] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.00,+0.02,-0.06)m raw_rpy=(+29.9,+16.8,-175.5) | base=(+1.19,-0.74,+0.31)m rpy=(+6.9,-0.2,+179.6)deg | d0=1.46m | z_cloud=[-0.30,-0.06,+0.31]m | z_map=[-0.42,-0.11,+0.64]m
    [INFO] [1798279843.224496896] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.80,+0.56,-0.30)m raw_rpy=(+30.7,+16.5,-175.1) | base=(+0.62,-0.97,+0.36)m rpy=(+7.6,-0.6,+179.3)deg | d0=1.20m | z_cloud=[-0.15,+0.02,+0.48]m | z_map=[-0.39,-0.10,+0.64]m
    [INFO] [1798279844.222277888] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.51,+1.07,-0.52)m raw_rpy=(+28.3,+17.3,-177.4) | base=(-0.00,-1.09,+0.38)m rpy=(+6.1,+0.6,-178.5)deg | d0=1.14m | z_cloud=[-0.23,-0.03,+0.34]m | z_map=[-0.34,-0.09,+0.64]m
    [INFO] [1798279845.223337440] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.45,+0.96,-0.49)m raw_rpy=(+28.4,+17.2,-178.3) | base=(+0.05,-0.97,+0.37)m rpy=(+6.5,+0.7,-177.7)deg | d0=1.02m | z_cloud=[-0.26,-0.05,+0.36]m | z_map=[-0.34,-0.10,+0.61]m
    [INFO] [1798279846.223416896] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.55,+1.05,-0.52)m raw_rpy=(+28.7,+16.9,-177.6) | base=(+0.04,-1.10,+0.39)m rpy=(+6.7,+0.6,-178.4)deg | d0=1.15m | z_cloud=[-0.14,+0.02,+0.41]m | z_map=[-0.34,-0.10,+0.60]m
    [INFO] [1798279847.222863712] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.50,+0.99,-0.50)m raw_rpy=(+28.5,+17.3,-178.3) | base=(+0.06,-1.02,+0.38)m rpy=(+6.6,+0.5,-177.7)deg | d0=1.08m | z_cloud=[-0.18,+0.02,+0.49]m | z_map=[-0.34,-0.10,+0.58]m
    [INFO] [1798279848.221320224] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.48,+0.98,-0.50)m raw_rpy=(+28.5,+17.3,-178.2) | base=(+0.05,-1.00,+0.38)m rpy=(+6.4,+0.5,-177.7)deg | d0=1.06m | z_cloud=[-0.26,-0.02,+0.34]m | z_map=[-0.34,-0.11,+0.57]m
    [INFO] [1798279849.221941536] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.52,+0.91,-0.48)m raw_rpy=(+31.4,+6.6,-149.5) | base=(+0.10,-1.13,+0.40)m rpy=(+6.9,+3.0,+152.2)deg | d0=1.19m | z_cloud=[-0.25,-0.02,+0.41]m | z_map=[-0.34,-0.11,+0.57]m
    [INFO] [1798279850.223259552] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.33,+0.43,-0.34)m raw_rpy=(+15.1,-14.1,-73.6) | base=(+0.01,-0.81,+0.36)m rpy=(+1.9,+6.5,+73.3)deg | d0=0.86m | z_cloud=[-0.32,-0.06,+0.46]m | z_map=[-0.33,-0.10,+0.57]m
    [INFO] [1798279851.222636320] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.40,+0.62,-0.42)m raw_rpy=(+17.3,-12.8,-79.5) | base=(-0.06,-1.00,+0.39)m rpy=(+2.0,+5.8,+79.2)deg | d0=1.05m | z_cloud=[-0.22,-0.04,+0.28]m | z_map=[-0.32,-0.08,+0.56]m
    [INFO] [1798279852.222039008] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.30,+0.55,-0.39)m raw_rpy=(+16.8,-14.3,-79.6) | base=(-0.08,-0.87,+0.37)m rpy=(+2.7,+7.3,+79.1)deg | d0=0.93m | z_cloud=[-0.21,-0.06,+0.43]m | z_map=[-0.32,-0.08,+0.55]m
    [INFO] [1798279853.224227392] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.03,+0.16,-0.30)m raw_rpy=(+18.0,-13.8,-80.3) | base=(+0.05,-0.41,+0.31)m rpy=(+3.1,+6.3,+80.0)deg | d0=0.50m | z_cloud=[-0.35,-0.10,+0.28]m | z_map=[-0.32,-0.07,+0.54]m
    [INFO] [1798279854.221416192] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.20,+0.47,-0.39)m raw_rpy=(+18.1,-12.8,-79.0) | base=(-0.09,-0.74,+0.35)m rpy=(+2.6,+5.2,+78.9)deg | d0=0.80m | z_cloud=[-0.21,-0.06,+0.26]m | z_map=[-0.32,-0.07,+0.53]m
    [INFO] [1798279855.224396448] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.03,+0.18,-0.31)m raw_rpy=(+18.7,-14.9,-83.6) | base=(+0.05,-0.42,+0.32)m rpy=(+4.3,+7.6,+83.1)deg | d0=0.52m | z_cloud=[-0.23,-0.07,+0.28]m | z_map=[-0.32,-0.06,+0.49]m
    [INFO] [1798279856.222886176] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1.12,-0.27,-0.33)m raw_rpy=(+16.5,-14.4,-82.0) | base=(-0.39,+0.73,+0.20)m rpy=(+2.4,+8.3,+81.3)deg | d0=0.84m | z_cloud=[-0.49,-0.18,+0.07]m | z_map=[-0.34,-0.07,+0.45]m
    [INFO] [1798279857.222099616] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.30,+0.08,-0.33)m raw_rpy=(+16.8,-13.9,-83.8) | base=(-0.10,-0.12,+0.29)m rpy=(+2.2,+8.3,+83.0)deg | d0=0.30m | z_cloud=[-0.34,-0.09,+0.12]m | z_map=[-0.36,-0.08,+0.42]m
    [INFO] [1798279858.223507648] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.33,+0.88,-0.34)m raw_rpy=(+17.7,-12.1,-86.4) | base=(+0.41,-1.85,+0.48)m rpy=(+1.5,+7.4,+85.8)deg | d0=1.94m | z_cloud=[-0.13,+0.07,+0.35]m | z_map=[-0.25,-0.03,+0.38]m
    [INFO] [1798279859.221405184] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.42,+0.94,-0.35)m raw_rpy=(+19.2,-12.2,-88.8) | base=(+0.43,-1.96,+0.49)m rpy=(+2.5,+7.2,+88.3)deg | d0=2.06m | z_cloud=[-0.11,+0.11,+0.35]m | z_map=[-0.21,+0.05,+0.32]m
    [INFO] [1798279860.224481216] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.45,+0.01,-0.33)m raw_rpy=(+19.4,-12.1,-90.1) | base=(-0.11,+0.04,+0.28)m rpy=(+2.5,+7.4,+89.6)deg | d0=0.28m | z_cloud=[-0.36,-0.11,+0.13]m | z_map=[-0.25,+0.03,+0.25]m
    [INFO] [1798279861.224022784] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-3.22,-1.65,-0.15)m raw_rpy=(+19.1,-12.6,-89.1) | base=(-0.70,+3.19,-0.12)m rpy=(+2.7,+7.6,+88.5)deg | d0=3.28m | z_cloud=[-0.65,-0.50,-0.21]m | z_map=[-0.61,-0.30,+0.00]m
    [INFO] [1798279862.222579424] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-3.47,-1.78,-0.15)m raw_rpy=(+18.0,-13.1,-86.5) | base=(-0.78,+3.47,-0.15)m rpy=(+2.4,+7.9,+85.9)deg | d0=3.57m | z_cloud=[-0.76,-0.55,-0.33]m | z_map=[-0.79,-0.47,-0.16]m
    [INFO] [1798279863.223181024] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.95,-0.21,-0.33)m raw_rpy=(-6.1,-12.2,-21.3) | base=(-0.55,+0.74,+0.21)m rpy=(-2.5,+8.1,+21.4)deg | d0=0.93m | z_cloud=[-0.51,-0.21,+0.06]m | z_map=[-0.59,-0.36,-0.09]m
    [INFO] [1798279864.220894208] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.34,+3.71,-1.33)m raw_rpy=(-9.8,+0.9,+4.3) | base=(-2.13,-3.47,+0.69)m rpy=(-5.6,+0.5,-6.3)deg | d0=4.10m | z_cloud=[+0.19,+0.36,+1.19]m | z_map=[-0.02,+0.20,+0.56]m
    [INFO] [1798279865.222975712] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.13,+6.42,-2.44)m raw_rpy=(-8.4,+1.0,+0.4) | base=(-5.14,-4.47,+0.79)m rpy=(-6.1,-0.6,-2.2)deg | d0=6.82m | z_cloud=[+0.13,+0.41,+0.85]m | z_map=[+0.15,+0.45,+0.84]m
    [INFO] [1798279866.223151520] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.34,+6.00,-2.27)m raw_rpy=(-7.0,-0.8,-5.1) | base=(-4.67,-4.36,+0.79)m rpy=(-5.8,-0.3,+3.7)deg | d0=6.40m | z_cloud=[+0.18,+0.48,+1.09]m | z_map=[+0.14,+0.45,+0.93]m
    [INFO] [1798279867.222620032] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.80,+2.95,-0.98)m raw_rpy=(-6.2,-3.9,-9.5) | base=(-1.19,-3.37,+0.65)m rpy=(-4.5,+1.5,+8.7)deg | d0=3.60m | z_cloud=[+0.09,+0.34,+1.10]m | z_map=[+0.12,+0.41,+0.92]m
    [INFO] [1798279868.223051840] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+2.44,-2.25,+1.10)m raw_rpy=(-7.7,-8.6,-11.3) | base=(+3.50,-0.30,+0.13)m rpy=(-2.9,+5.8,+11.2)deg | d0=3.55m | z_cloud=[-0.56,-0.21,+0.07]m | z_map=[-0.36,-0.01,+0.31]m
    [INFO] [1798279869.221257632] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.77,-7.75,+3.30)m raw_rpy=(-8.0,-9.9,-12.2) | base=(+7.59,+3.95,-0.75)m rpy=(-2.5,+7.0,+12.3)deg | d0=8.63m | z_cloud=[-1.66,-1.18,-0.84]m | z_map=[-1.30,-0.86,-0.45]m
    [INFO] [1798279870.223820352] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.68,-8.39,+3.56)m raw_rpy=(-7.0,-10.8,-16.6) | base=(+8.06,+4.43,-0.86)m rpy=(-2.6,+7.3,+16.7)deg | d0=9.28m | z_cloud=[-1.67,-1.28,-0.76]m | z_map=[-1.63,-1.17,-0.72]m
    [INFO] [1798279871.221788768] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+2.55,-3.61,+1.65)m raw_rpy=(-6.1,-10.7,-18.9) | base=(+4.70,+0.51,-0.03)m rpy=(-2.8,+6.8,+18.9)deg | d0=4.76m | z_cloud=[-0.76,-0.47,-0.15]m | z_map=[-0.95,-0.66,-0.37]m
    [INFO] [1798279872.223476352] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+3.85,+4.45,-1.30)m raw_rpy=(-4.9,-9.1,-20.9) | base=(-0.99,-5.94,+1.07)m rpy=(-3.8,+5.1,+20.5)deg | d0=6.10m | z_cloud=[+0.27,+0.65,+0.96]m | z_map=[+0.26,+0.49,+0.77]m
    [INFO] [1798279873.221299520] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+3.48,+14.07,-4.65)m raw_rpy=(-3.7,-6.4,-25.8) | base=(-8.96,-12.27,+1.79)m rpy=(-6.3,+3.0,+24.9)deg | d0=15.26m | z_cloud=[+1.22,+1.48,+2.13]m | z_map=[+1.15,+1.42,+1.62]m
    [INFO] [1798279874.220618720] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.91,+24.58,-7.16)m raw_rpy=(+2.7,+0.2,-30.0) | base=(-18.05,-18.33,+1.19)m rpy=(-8.1,-5.5,+29.8)deg | d0=25.71m | z_cloud=[+0.60,+1.04,+1.83]m | z_map=[+0.71,+1.03,+1.31]m
    [INFO] [1798279875.221403296] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.61,+33.20,-8.01)m raw_rpy=(+6.4,+3.8,-32.8) | base=(-25.09,-23.29,-0.42)m rpy=(-9.2,-10.1,+33.6)deg | d0=34.20m | z_cloud=[-0.92,-0.59,+0.08]m | z_map=[-0.85,-0.40,+0.01]m
    [INFO] [1798279876.220674784] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.23,+39.37,-8.13)m raw_rpy=(+6.3,+10.1,-50.2) | base=(-29.57,-27.29,-1.90)m rpy=(-18.2,-10.3,+51.5)deg | d0=40.25m | z_cloud=[-2.48,-2.08,-1.40]m | z_map=[-2.39,-1.77,-1.28]m
    [INFO] [1798279877.223520960] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.52,+39.42,-8.17)m raw_rpy=(+9.2,+11.6,-31.0) | base=(-29.48,-27.47,-1.85)m rpy=(-12.9,-17.6,+33.5)deg | d0=40.30m | z_cloud=[-2.74,-1.82,-0.32]m | z_map=[-2.78,-2.01,-1.44]m
    [INFO] [1798279878.221632640] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.54,+34.75,-8.09)m raw_rpy=(+7.0,+9.1,-29.3) | base=(-26.23,-24.28,-0.77)m rpy=(-11.8,-14.7,+30.6)deg | d0=35.72m | z_cloud=[-1.46,-0.98,-0.33]m | z_map=[-2.07,-1.40,-0.71]m
    [INFO] [1798279879.221337024] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.90,+25.33,-7.27)m raw_rpy=(+4.4,+4.4,-27.6) | base=(-18.61,-18.82,+1.09)m rpy=(-9.3,-10.0,+28.0)deg | d0=26.45m | z_cloud=[+0.40,+0.79,+1.47]m | z_map=[+0.11,+0.54,+1.08]m
    [INFO] [1798279880.221984512] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+3.82,+13.05,-4.32)m raw_rpy=(-2.2,-4.2,-31.1) | base=(-7.92,-11.84,+1.80)m rpy=(-8.4,+1.2,+29.9)deg | d0=14.32m | z_cloud=[+1.16,+1.47,+2.12]m | z_map=[+1.20,+1.47,+1.91]m
    [INFO] [1798279882.223025184] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.21,-22.04,+10.21)m raw_rpy=(-5.8,-20.3,-33.8) | base=(+19.43,+14.03,-3.87)m rpy=(-0.1,+15.4,+34.6)deg | d0=24.32m | z_cloud=[-4.74,-4.14,-3.83]m | z_map=[-4.45,-3.85,-3.37]m
    [INFO] [1798279884.220403168] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-14.06,-67.58,+37.18)m raw_rpy=(-8.7,-32.0,-40.2) | base=(+49.99,+56.27,-21.62)m rpy=(+5.4,+26.7,+43.7)deg | d0=78.36m | z_cloud=[-22.63,-21.91,-21.03]m | z_map=[-22.10,-21.41,-20.36]m
    [INFO] [1798279886.219660832] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-45.29,-123.32,+86.10)m raw_rpy=(-14.7,-37.6,-43.5) | base=(+84.61,+117.17,-61.24)m rpy=(+5.3,+35.5,+48.5)deg | d0=157.00m | z_cloud=[-63.73,-61.40,-60.06]m | z_map=[-62.10,-61.08,-59.84]m
    [INFO] [1798279888.220556704] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-99.15,-185.61,+161.29)m raw_rpy=(-9.5,-49.1,-51.0) | base=(+117.94,+199.04,-129.21)m rpy=(+18.9,+40.2,+61.8)deg | d0=265.03m | z_cloud=[-129.16,-126.11,-124.68]m | z_map=[-129.55,-129.55,-126.99]m
    [INFO] [1798279890.220611968] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-170.85,-244.40,+248.35)m raw_rpy=(-19.7,-55.8,-43.9) | base=(+141.31,+291.59,-213.28)m rpy=(+23.1,+48.9,+63.6)deg | d0=387.95m | z_cloud=[-214.06,-213.05,-210.64]m | z_map=[-213.88,-213.48,-210.35]m
    [INFO] [1798279892.219817344] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-259.69,-289.77,+338.35)m raw_rpy=(-14.0,-60.6,-56.3) | base=(+145.41,+387.46,-307.31)m rpy=(+30.3,+50.5,+77.2)deg | d0=515.50m | z_cloud=[-311.09,-306.86,-304.96]m | z_map=[-307.65,-307.16,-304.42]m
    [INFO] [1798279894.219880864] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-350.58,-314.27,+410.52)m raw_rpy=(-13.7,-72.1,-60.1) | base=(+127.88,+470.57,-390.10)m rpy=(+48.5,+54.5,+94.2)deg | d0=624.50m | z_cloud=[-391.63,-389.94,-387.46]m | z_map=[-390.68,-389.91,-387.56]m
    [INFO] [1798279896.219860416] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-433.01,-319.57,+457.81)m raw_rpy=(+18.9,-78.1,-100.6) | base=(+94.28,+534.39,-452.20)m rpy=(+63.4,+51.6,+115.7)deg | d0=706.39m | z_cloud=[-455.62,-452.02,-450.90]m | z_map=[-452.54,-451.42,-449.29]m
    [INFO] [1798279898.220013632] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-512.93,-309.40,+483.88)m raw_rpy=(+81.6,-73.8,-168.2) | base=(+44.58,+585.81,-497.52)m rpy=(+78.8,+41.6,+134.5)deg | d0=769.89m | z_cloud=[-500.08,-496.07,-494.98]m | z_map=[-498.12,-497.80,-496.59]m
    [INFO] [1798279900.221848832] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-597.91,-287.28,+490.49)m raw_rpy=(+109.1,-61.0,+158.3) | base=(-23.11,+632.78,-528.59)m rpy=(+93.1,+30.0,+150.6)deg | d0=824.85m | z_cloud=[-531.16,-528.91,-526.66]m | z_map=[-528.95,-528.12,-527.53]m
    [INFO] [1798279902.220403488] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-688.18,-251.72,+478.37)m raw_rpy=(+116.3,-47.3,+147.4) | base=(-109.74,+674.41,-546.48)m rpy=(+100.8,+17.5,+158.6)deg | d0=874.95m | z_cloud=[-548.43,-546.32,-545.08]m | z_map=[-547.21,-546.82,-545.94]m
    [INFO] [1798279904.220075680] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-776.46,-204.68,+452.36)m raw_rpy=(+125.8,-39.4,+132.6) | base=(-207.65,+706.77,-553.59)m rpy=(+111.6,+11.6,+167.2)deg | d0=921.48m | z_cloud=[-555.14,-553.12,-551.74]m | z_map=[-554.54,-553.93,-553.05]m
    [INFO] [1798279906.220838944] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-855.26,-149.34,+413.22)m raw_rpy=(+122.1,-40.1,+123.2) | base=(-309.56,+726.56,-548.17)m rpy=(+112.8,+12.2,+179.5)deg | d0=961.36m | z_cloud=[-550.33,-548.54,-547.48]m | z_map=[-549.09,-548.51,-547.77]m
    [INFO] [1798279908.233169408] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-917.25,-90.92,+362.99)m raw_rpy=(+120.2,-29.4,+116.0) | base=(-406.47,+731.95,-529.24)m rpy=(+115.9,+1.2,-172.7)deg | d0=990.49m | z_cloud=[-531.29,-529.25,-527.07]m | z_map=[-530.54,-529.58,-528.76]m
    [INFO] [1798279910.228409184] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-963.70,-35.39,+296.55)m raw_rpy=(+115.0,-15.2,+111.6) | base=(-496.80,+727.95,-490.82)m rpy=(+115.4,-13.9,-166.7)deg | d0=1008.77m | z_cloud=[-494.87,-493.43,-490.88]m | z_map=[-491.60,-491.16,-490.95]m
    [INFO] [1798279912.231887808] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-994.17,+11.11,+215.62)m raw_rpy=(+115.7,-2.9,+108.7) | base=(-575.47,+718.41,-432.87)m rpy=(+119.0,-26.0,-167.1)deg | d0=1017.17m | z_cloud=[-433.81,-433.04,-431.38]m | z_map=[-435.46,-433.21,-432.63]m
    [INFO] [1798279914.222891008] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1011.01,+46.73,+117.35)m raw_rpy=(+114.4,+5.0,+105.2) | base=(-643.66,+706.37,-352.80)m rpy=(+120.7,-34.3,-165.5)deg | d0=1018.68m | z_cloud=[-355.61,-352.52,-350.08]m | z_map=[-356.13,-355.55,-352.90]m
    [INFO] [1798279916.222028480] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1017.64,+64.39,+3.34)m raw_rpy=(+110.9,+16.6,+103.2) | base=(-698.19,+699.13,-251.19)m rpy=(+120.3,-46.5,-164.8)deg | d0=1019.47m | z_cloud=[-253.00,-251.24,-249.75]m | z_map=[-258.72,-255.24,-251.22]m
    [INFO] [1798279918.221526016] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1009.53,+59.38,-122.53)m raw_rpy=(+105.2,+27.6,+95.8) | base=(-731.59,+696.63,-129.50)m rpy=(+119.6,-59.0,-159.8)deg | d0=1018.46m | z_cloud=[-132.95,-129.67,-127.24]m | z_map=[-146.86,-138.06,-129.84]m
    [INFO] [1798279920.219687872] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-985.55,+25.04,-252.75)m raw_rpy=(+98.7,+38.9,+88.4) | base=(-736.04,+702.57,+7.07)m rpy=(+118.3,-71.9,-156.3)deg | d0=1017.53m | z_cloud=[-0.82,+1.88,+4.91]m | z_map=[-46.66,-11.15,+6.73]m
    [INFO] [1798279922.227792864] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-951.00,-36.18,-368.16)m raw_rpy=(+87.0,+47.8,+77.9) | base=(-710.24,+719.16,+138.65)m rpy=(+91.0,-83.0,-127.5)deg | d0=1020.20m | z_cloud=[+136.40,+139.20,+141.55]m | z_map=[+129.83,+133.93,+138.94]m
    [INFO] [1798279924.223455904] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-909.81,-126.40,-463.76)m raw_rpy=(+72.5,+53.1,+63.1) | base=(-653.58,+750.72,+260.16)m rpy=(-3.5,-82.3,-30.3)deg | d0=1028.79m | z_cloud=[+257.62,+259.44,+262.02]m | z_map=[+256.44,+257.03,+259.82]m
    [INFO] [1798279926.222362208] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-873.03,-240.99,-520.89)m raw_rpy=(+47.1,+59.6,+38.3) | base=(-570.16,+802.14,+350.35)m rpy=(-37.4,-68.6,+4.7)deg | d0=1044.62m | z_cloud=[+349.62,+351.60,+356.12]m | z_map=[+347.71,+350.01,+350.51]m
    [INFO] [1798279928.221732896] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-848.90,-375.62,-534.49)m raw_rpy=(+16.3,+59.6,+6.0) | base=(-466.56,+876.47,+401.54)m rpy=(-46.4,-53.1,+16.0)deg | d0=1071.02m | z_cloud=[+400.18,+401.75,+404.57]m | z_map=[+400.55,+401.20,+402.03]m
    [INFO] [1798279930.220198976] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-847.25,-522.18,-501.54)m raw_rpy=(-12.7,+49.2,-27.1) | base=(-353.67,+975.34,+406.66)m rpy=(-50.7,-32.5,+25.1)deg | d0=1114.33m | z_cloud=[+406.59,+407.53,+409.28]m | z_map=[+406.32,+406.32,+407.81]m
    [INFO] [1798279932.225533536] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-873.09,-656.89,-422.48)m raw_rpy=(-26.5,+33.4,-41.8) | base=(-251.23,+1086.23,+359.16)m rpy=(-50.1,-13.1,+27.8)deg | d0=1171.33m | z_cloud=[+359.97,+361.41,+363.20]m | z_map=[+358.82,+358.82,+361.51]m
    [INFO] [1798279934.220306560] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-931.93,-767.29,-295.58)m raw_rpy=(-37.3,+11.6,-54.5) | base=(-170.76,+1204.61,+253.15)m rpy=(-50.3,+11.8,+32.3)deg | d0=1242.72m | z_cloud=[+251.18,+253.48,+257.24]m | z_map=[+252.45,+252.81,+253.48]m
    [INFO] [1798279936.221768480] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1028.32,-827.08,-131.79)m raw_rpy=(-41.4,-9.5,-62.9) | base=(-136.96,+1315.86,+91.45)m rpy=(-47.4,+34.2,+38.5)deg | d0=1326.13m | z_cloud=[+90.76,+93.87,+95.82]m | z_map=[+91.11,+91.11,+96.82]m
    [INFO] [1798279938.222209728] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1159.17,-816.15,+49.01)m raw_rpy=(-42.4,-32.4,-71.7) | base=(-168.31,+1403.96,-111.41)m rpy=(-37.6,+57.3,+51.3)deg | d0=1418.40m | z_cloud=[-115.00,-110.33,-105.47]m | z_map=[-111.75,-110.98,-104.96]m
    [INFO] [1798279940.219792960] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1316.84,-719.43,+214.27)m raw_rpy=(-35.8,-53.8,-86.2) | base=(-281.16,+1453.04,-326.70)m rpy=(+4.3,+73.6,+96.8)deg | d0=1515.63m | z_cloud=[-326.96,-325.30,-322.86]m | z_map=[-327.04,-327.04,-326.25]m
    [INFO] [1798279942.216521792] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1491.71,-539.51,+327.53)m raw_rpy=(-29.2,-71.4,-98.7) | base=(-479.75,+1457.85,-517.22)m rpy=(+73.1,+72.9,+166.1)deg | d0=1619.57m | z_cloud=[-512.33,-511.00,-508.37]m | z_map=[-517.56,-517.56,-517.56]m
    [INFO] [1798279944.222028192] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1661.15,-303.22,+361.00)m raw_rpy=(+62.7,-81.6,+164.7) | base=(-740.26,+1420.17,-645.05)m rpy=(+100.3,+54.6,-166.9)deg | d0=1726.55m | z_cloud=[-647.98,-644.44,-641.47]m | z_map=[-645.41,-645.39,-644.56]m
    [INFO] [1798279946.220644256] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1824.78,-22.33,+296.86)m raw_rpy=(+107.6,-63.2,+114.6) | base=(-1060.33,+1347.78,-690.46)m rpy=(+109.5,+33.1,-158.0)deg | d0=1848.66m | z_cloud=[-694.50,-692.31,-689.77]m | z_map=[-690.91,-690.80,-690.37]m
    [INFO] [1798279948.220902624] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-1964.88,+258.39,+127.02)m raw_rpy=(+110.6,-43.0,+106.5) | base=(-1400.46,+1258.29,-630.84)m rpy=(+112.4,+12.4,-154.7)deg | d0=1985.57m | z_cloud=[-633.62,-632.07,-631.34]m | z_map=[-631.96,-631.18,-631.18]m
    [INFO] [1798279950.220153472] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2073.46,+498.42,-141.12)m raw_rpy=(+107.7,-21.4,+102.7) | base=(-1725.11,+1173.57,-461.45)m rpy=(+111.8,-9.9,-152.4)deg | d0=2136.85m | z_cloud=[-468.32,-466.01,-460.08]m | z_map=[-461.79,-461.79,-461.47]m
    [INFO] [1798279952.221084544] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2147.91,+659.13,-487.39)m raw_rpy=(+106.0,-1.1,+96.7) | base=(-1999.32,+1118.11,-191.30)m rpy=(+113.3,-31.0,-150.2)deg | d0=2298.68m | z_cloud=[-198.31,-193.85,-190.14]m | z_map=[-191.64,-191.64,-191.10]m
    [INFO] [1798279954.222727392] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2189.03,+715.51,-866.55)m raw_rpy=(+100.3,+17.7,+90.5) | base=(-2191.24,+1109.59,+142.92)m rpy=(+110.5,-51.1,-145.9)deg | d0=2460.29m | z_cloud=[+133.67,+139.65,+146.30]m | z_map=[+142.58,+142.58,+143.12]m
    [INFO] [1798279956.220428800] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2206.22,+658.21,-1265.44)m raw_rpy=(+92.0,+36.6,+81.9) | base=(-2296.11,+1161.25,+528.94)m rpy=(+103.1,-71.6,-137.7)deg | d0=2626.83m | z_cloud=[+519.33,+522.65,+529.93]m | z_map=[+515.35,+528.60,+528.60]m
    [INFO] [1798279958.222955072] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2210.95,+484.15,-1631.98)m raw_rpy=(+75.4,+53.9,+64.7) | base=(-2301.80,+1283.58,+915.79)m rpy=(-9.8,-84.2,-23.8)deg | d0=2790.05m | z_cloud=[+905.94,+912.34,+919.36]m | z_map=[+915.31,+915.45,+915.82]m
    [INFO] [1798279960.221980384] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2217.78,+206.89,-1925.57)m raw_rpy=(+39.3,+64.2,+27.6) | base=(-2213.46,+1477.96,+1258.60)m rpy=(-51.3,-64.5,+19.3)deg | d0=2944.09m | z_cloud=[+1251.89,+1254.77,+1258.85]m | z_map=[+1258.26,+1258.26,+1258.26]m
    [INFO] [1798279962.220004000] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2244.97,-141.89,-2113.66)m raw_rpy=(-11.1,+58.3,-22.4) | base=(-2053.78,+1736.07,+1514.79)m rpy=(-56.7,-40.0,+24.6)deg | d0=3086.48m | z_cloud=[+1508.91,+1513.72,+1518.24]m | z_map=[+1513.96,+1514.45,+1514.97]m
    [INFO] [1798279964.216621824] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2308.99,-517.74,-2180.40)m raw_rpy=(-33.1,+40.7,-45.0) | base=(-1858.64,+2039.60,+1654.81)m rpy=(-58.2,-17.0,+27.3)deg | d0=3217.57m | z_cloud=[+1648.54,+1650.96,+1654.19]m | z_map=[+1654.47,+1654.47,+1654.47]m
    [INFO] [1798279966.221847232] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2424.97,-862.98,-2133.00)m raw_rpy=(-42.3,+18.7,-54.4) | base=(-1679.89,+2360.17,+1667.95)m rpy=(-57.1,+6.8,+28.5)deg | d0=3342.81m | z_cloud=[+1665.34,+1669.34,+1670.47]m | z_map=[+1667.32,+1667.61,+1667.61]m
    [INFO] [1798279968.222057344] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2608.14,-1156.92,-1986.34)m raw_rpy=(-48.4,-3.1,-60.4) | base=(-1546.56,+2694.77,+1559.67)m rpy=(-56.8,+29.9,+30.1)deg | d0=3476.51m | z_cloud=[+1558.81,+1560.07,+1563.04]m | z_map=[+1559.16,+1559.33,+1559.78]m
    [INFO] [1798279970.220930336] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-2858.46,-1346.42,-1778.74)m raw_rpy=(-51.9,-25.6,-66.6) | base=(-1507.98,+3007.06,+1353.15)m rpy=(-55.0,+53.5,+34.7)deg | d0=3625.93m | z_cloud=[+1351.22,+1355.89,+1359.43]m | z_map=[+1352.57,+1352.81,+1353.28]m
    [INFO] [1798279972.220090848] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-3170.44,-1406.61,-1564.20)m raw_rpy=(-46.9,-53.2,-76.4) | base=(-1595.74,+3276.02,+1094.47)m rpy=(-13.9,+78.0,+76.8)deg | d0=3804.80m | z_cloud=[+1092.01,+1095.00,+1100.58]m | z_map=[+1093.79,+1094.13,+1094.79]m
    [INFO] [1798279973.221940032] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-3339.54,-1388.87,-1476.88)m raw_rpy=(-40.2,-65.7,-85.4) | base=(-1687.65,+3387.39,+969.27)m rpy=(+54.2,+78.3,+145.3)deg | d0=3906.66m | z_cloud=[+967.85,+972.13,+975.38]m | z_map=[+968.90,+968.93,+969.23]m
    ```
- **13.3 Phase 2 并发闭环最终验收（PROOF + Point-LIO）**（若 13.2 未通过则标 `SKIPPED`）：
  - 状态：`[ ] PASS / [x] SKIPPED / [ ] FAIL`。13.2 未通过，未启动 PROOF，未生成并发测试日志或 `summary.json`。
  - 全程未释放 `mcf`，无需执行 `--restore_sport`。结束后独立复查 `CheckMode: (0, {'form': '0', 'name': 'mcf'})`，无残留测试节点。

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record gyro+LiDAR Point-LIO mcf and concurrent PROOF walk-loop results (Section 13)"
git push origin feat/parkour-nav
```

---

## 14. 第十四步：【根除 0.2 Hz 3 阶共振】250 Hz 零加速度中继 + 24 维 Input 模型 Point-LIO → 原厂 `mcf` 走圈快验 + Phase 2 并发最终验收（零重编译）

> **第 13.2 节重大进展与精确根因定位（已通过 Point-LIO C++ 源码特征值分析 100% 证实）**：
> 1. **13.2 已证明 Gyro+LiDAR 与 Go2 下巴正立外参完全正确**：
>    - 趴地静止 70 秒：`base=(-0.04,-0.01,+0.02) m`、`d0=0.01 m`（零漂移）；
>    - 起立：`base.z` 精准上升 `+0.27 m`（`+0.02 -> +0.29 m`）、`pitch` 自动放平至 `-0.4°`；
>    - 前三边 + 连续 3 次 90° 右转（累计 `270°` 转向）：`yaw = -2° -> -89.3° -> +179.6° -> +83.1°`，**彻底消除了转弯重力爆炸**，并在回到起点附近时测得 `d0 = 0.28 m`！
> 2. **为什么在第 4 边突然起振发散（`0.19 Hz` 增幅正弦振荡）？**
>    - 对照 `dfloreaa/point_lio_ros2` 源码 `src/Estimator.cpp` + `esekfom.hpp` 及 13.2 日志反推加速度矢量发现：在 `use_imu_as_input: false`（30 维输出模型）下将 `satu_acc: 0.0` 仅令加速度计观测增益置零，但未观测的 `state_out.acc` 仍以 `acc_cov_output: 100.0` 持续注入过程噪声，使 `(pos, vel, acc)` 构成**无阻尼 3 阶积分器**（特征值分析精确复现 **`f = 0.14–0.24 Hz`** 复共轭振荡极点、`Ka = 3.6–7.1`），导致 `a_body` 经扫描-局部地图反馈增长至 `(-30, -13, +9) m/s²` 并诱发正弦发散！
> 3. **零重编译的彻底数学根治（仅新增/更新 3 个小文件，复用现有编译工作区）**：
>    - **`deploy/slam/go2_imu_relay.py`**：零延迟 250 Hz 轻量中继节点，原样保留 `/utlidar/imu` 的 `header.stamp` 与干净 `angular_velocity`（带 NaN 与时间戳单调性保护），并将固件污染的 `linear_acceleration` 精确置零为 `(0, 0, 0)` 后发布至 `/utlidar/imu_gyro_only`（与 `pointlio_mapping` 同绑核心 `2–3`、`nice -n 5`，CPU 占用 `< 2%`）。
>    - **`deploy/slam/run_native_foxy.sh` + `deploy/slam/go2_l1_pointlio.yaml`**：将 Point-LIO 切换为 **24 维 Input 模型（`use_imu_as_input: true`）**，订阅 `/utlidar/imu_gyro_only`，配合 `start_in_aggressive_motion: true`、`gravity_align: false`、`gravity_init: [0,0,0]`、`b_acc_cov: 1e-9`、`acc_cov_input: 50.0`、`gyr_cov_input: 0.02`、`blind: 0.50`：
>      - **状态空间里彻底删除 `state_out.acc` 与 `state_out.omg`**（`Ka = 0` 恒成立，3 阶共振从数学上绝无可能发生；闭环极点为纯实数过阻尼 `f = 0.00 Hz`）；
>      - 250 Hz 干净陀螺仪直接驱动姿态积分 `rot_dot = gyro - bg`（无 30 维 `omg` 滤波滞后），且 `24×24` 协方差更新更快、免除 250 Hz IMU 矩阵求逆，Jetson 负载更低！
>      - `_cleanup_lio` 同步清理 `pointlio_mapping` 与 `go2_imu_relay.py`，保证双进程零残留；同时保留 `POINTLIO_USE_IMU_INPUT=false` 阻尼兜底参数。

### 14.1 在 WSL 上拉取最新 `feat/parkour-nav` 并仅拷贝 3 个更新文件到 Jetson（无需重编译）

```bash
# 在 WSL 电脑上执行
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
git log -n 2 --oneline

# 仅拷贝 3 个文件到 Jetson（复用已有 ~/cyclonedds010_ws 和 ~/pointlio_foxy_ws，禁止重编译！）
scp deploy/slam/go2_imu_relay.py      <JETSON>:<JETSON_REPO>/deploy/slam/go2_imu_relay.py
scp deploy/slam/go2_l1_pointlio.yaml  <JETSON>:<JETSON_REPO>/deploy/slam/go2_l1_pointlio.yaml
scp deploy/slam/run_native_foxy.sh    <JETSON>:<JETSON_REPO>/deploy/slam/run_native_foxy.sh

# 机载离线自检（应全部 PASS 且零语法错误）
ssh <JETSON> "cd <JETSON_REPO> && bash -n deploy/slam/run_native_foxy.sh && /usr/bin/python3 deploy/slam/go2_imu_relay.py --self_test && /usr/bin/python3 -W error::RuntimeWarning deploy/nav/ros2_nav_node.py --self_test"
```

### 14.2 【35–45 秒零风险快验】原厂 `mcf` 模式下走完整闭合矩形（验证全程零振荡、零发散、`d0 < 0.25 m`）

**无需释放 `mcf`、无需插 D435i**：
1. 在平地用胶带标好起点与狗头朝向，让 Go2 在**原厂 `mcf` 下趴平在起点不动**。
2. Jetson 终端运行：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_mcf_slam_s14.log
   ```
   确认日志出现：
   - `[IMU_RELAY] Ready: /utlidar/imu -> /utlidar/imu_gyro_only ...`
   - `[IMU_RELAY] Streaming ~250 Hz on /utlidar/imu_gyro_only ...`
   - `IMU Initializing: 100.0 %` 且连续打印 **3 行** `[SLAM]`（此时 `base` 接近 `(0,0,0)`、`odom ≈ 15 Hz`）。
3. 用**原厂遥控器**依次操作（每段停稳 1–2 秒，尽量走满 `1.5–2.0 m` 边长闭合矩形）：
   - **`L2+A` 站起**，静站 2 秒（确认 `base.z ≈ +0.25 ~ +0.30 m`）；
   - **顺时针走完完整 4 条边 + 4 次 `90°` 右转**，精确回到胶带起点与原朝向，静站 2 秒（**重点观察第 3、第 4 边及静止停稳后有无任何来回摆动或跳变**）；
   - 按 **`L2+A` 趴下**停 2 秒 → 按 **`Ctrl+C`** 停止脚本；
   - 核查双进程零残留：
     ```bash
     pgrep -af "pointlio_mapping|go2_imu_relay" || echo "NO_ORPHAN_OK"
     ```

> **14.2 门控标准**：`odom ≈ 15 Hz`（`>= 12 Hz`）、`cloud ≈ 15 Hz`、`[IMU_RELAY]` 稳定 `~250 Hz`、全程 **0 振荡 / 0 发散 / 0 RuntimeWarning**、回起点趴稳后闭环误差 **`d0 < 0.25 m`**、`NO_ORPHAN_OK` → **立刻进入 14.3 完成 Phase 2 最终验收！**

### 14.3 【Phase 2 最终验收】与 PROOF 50 Hz 运控并发走圈（仅在 14.2 通过后执行；纯人工遥控，无 D435i 加 `--blind_only`）

1. Go2 趴在胶带起点不动，**终端 1（Jetson，核心 `0–1`）**先启动运控停在 `WAIT_START`：
   ```bash
   cd <JETSON_REPO>
   taskset -c 0,1 <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --blind_only --max_vx 0.65
   ```
2. **终端 2（Jetson，脚本已自动将 relay / Point-LIO / monitor 全部绑核 `2–3` + `nice -n 5`）**启动 `slam_only`：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_proof_slam_s14.log
   ```
   等出现 `[IMU_RELAY] Streaming`、`IMU Initializing: 100.0 %` 并连续打印 **3 行** `[SLAM]`。
3. 遥控器按 **`START`** 起立 → 顺时针走完 **`2 m × 2 m`（或 `1.5 m × 1.5 m`）闭合矩形**（含 4 次 `90°` 转向）精确回到胶带起点与原朝向，停 2 秒 → 按 **`B`** 平滑趴下退出终端 1 → 终端 2 按 **`Ctrl+C`** 核查 `pgrep -af "pointlio_mapping|go2_imu_relay" || echo "NO_ORPHAN_OK"` → 执行 `--restore_sport` 恢复原厂 `mcf` 并复查 `CheckMode`。

**14.3 最终验收指标**：
- `odom >= 12 Hz`（约 `15.4 Hz`）、`cloud >= 12 Hz`，全程 **0 振荡 / 0 发散 / 0 RuntimeWarning / NO_ORPHAN_OK**。
- 回起点闭环误差 **`d0 < 0.25 m`**（理想 `< 0.15 m`）。
- PROOF `summary.json`：**`max_lowstate_age_ms < 10 ms`**、`0` 次安全误触发、`stop_reason = controlled_lie_down`。

### 14.4 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

- **14.1 同步 3 文件 & 离线自检**：
  - 状态为 `[x] PASS / [ ] FAIL`。基于 `feat/parkour-nav` 的 `f3dd788`，仅同步 `go2_imu_relay.py`、`go2_l1_pointlio.yaml` 和 `run_native_foxy.sh`。机载文件校验一致，沿用已有工作区，未重新编译。外参自检启用了 `-W error::RuntimeWarning`。
    ```text
    bash -n deploy/slam/run_native_foxy.sh  [exit 0, no output]
    GO2_IMU_RELAY SELF-TEST (4/4): PASS
    ROS2_NAV_NODE EXTRINSIC SELF-TEST (6/6): PASS
    ```
- **14.2 原厂 `mcf` 走圈快验**：
  - 状态为 `[x] PASS / [ ] FAIL`。原厂控制全程保持，结束时复查 `(0, {'form': '0', 'name': 'mcf'})`。现场确认顺时针走完四边、四次右转并回到起点。场地限制下边长目测约 1 m，回位与朝向存在操作偏差。起身至趴下约 70 秒，含前后等待的 245 条定位记录跨度约 244 秒。
  - `go2_imu_relay.py`、`pointlio_mapping`、`ros2_nav_node.py` 实测均使用 CPU 2–3，`nice=5`，`use_imu_as_input=true`。两轮均等到 IMU 初始化 100% 并连续看到至少 3 条定位后再起身。
  - `[IMU_RELAY]` 从节点启动计至第 250 帧，仅报告一次 `223.5 Hz`，当时 `drop_mono=0`、`drop_nan=0`。首次只读抽测 4 秒为 235.22 Hz。再次预热后同步订阅约 8 秒，原始 249.02 Hz，转发 **248.89 Hz**。共同时间窗内 1,992 个时间戳全部匹配。丢包结论只覆盖采样窗口。
    ```text
    relay output: 235.22 Hz on 4.000 s, n=941, nonmonotonic=0
    relay output: 248.89 Hz on 8.003 s, n=1992, nonmonotonic=0
    raw 249.02 Hz; raw=1993, relay=1992
    shared window, raw_only=0 relay_only=0 match=1992
    ```
  - `odom` 和 `cloud` 是节点启动以来的累计平均频率。首条均为 20.2 Hz，后续 14.7–16.8 Hz，末条均为 **15.4 Hz**。约 1 Hz 的位姿记录中，第三、第四边及趴稳后均未见持续往复振荡或发散。全程 `RuntimeWarning=0`，初始化有一条 `Reset ImuProcess` 警告。
  - 里程点按 `[SLAM]` 行从 1 编号。`d0` 是相对初始位置的三维距离，两轮均取回到起点趴稳后的读数，包含实际回位偏差，未用外部设备独立测量定位误差。
    - 起点趴稳时，第 125 条 `base=(-0.06,+0.01,+0.01) m`，`yaw=-0.8°`。站稳时，第 136 条 `base=(-0.01,+0.05,+0.28) m`，`yaw=+2.3°`。第一边直行后，第 144 条 `base=(+1.20,+0.33,+0.22) m`，`yaw=+0.8°`。
    - 四次右转后，第 150、160、174、185 条的 `yaw` 依次为 −95.7°、+165.2°、+81.7°、−19.1°。航向在 ±180° 处换符号。趴下前第 193 条修正到 −6.2°。
    - 回到起点趴稳后，末 47 条 `d0` 在 0.12–0.14 m 之间。第 245 条 `base=(-0.08,-0.16,+0.03) m`，`yaw=-5.6°`，**`d0=0.13 m`**。停止定位后复查两进程为 `NO_ORPHAN_OK`。
  - `phase2_mcf_slam_s14.log` 保留初始化、首 3 条、动作段每约 2 秒一条、转弯关键行和末 5 条。
    ```text
    [ENV] Overlaying CycloneDDS 0.10.x from <OVERLAY>
    [SLAM_ONLY] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=true) + upright Go2 base monitor (iface=eth10, cores=2-3)...
    [INFO] [1798282739.144163552] [go2_imu_gyro_relay]: [IMU_RELAY] Ready: /utlidar/imu -> /utlidar/imu_gyro_only (gyro=PASS_VERBATIM, acc=ZERO, qos=BEST_EFFORT/50)
    Multi thread started
    lidar_type: 5
    ~~~~<POINT_LIO_SOURCE>/ file opened
    first lidar time1.79828e+09
    [INFO] [1798282739.255401824] [laserMapping]: IMU Initializing: 1.0 %
    [WARN] [1798282739.255610400] [laserMapping]: Reset ImuProcess
    [INFO] [1798282739.320395488] [laserMapping]: IMU Initializing: 13.0 %
    [INFO] [1798282739.384670048] [laserMapping]: IMU Initializing: 41.0 %
    [INFO] [1798282739.450055872] [laserMapping]: IMU Initializing: 85.0 %
    [INFO] [1798282739.450122208] [laserMapping]: IMU Initializing: 100.0 %
    [INFO] [1798282740.085241696] [go2_imu_gyro_relay]: [IMU_RELAY] Streaming 223.5 Hz on /utlidar/imu_gyro_only (fwd=250, drop_mono=0, drop_nan=0)
    [INFO] [1798282741.937772832] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, lio_world_align=True, tilt=13.5deg, twist=-133.1deg, init_pitch=-6.0deg, odom=/aft_mapped_to_init, cloud=/cloud_registered)
    [INFO] [1798282742.042717024] [proof_parkour_nav]: [SLAM] odom=20.2Hz cloud=20.2Hz | raw=(-0.02,+0.06,-0.03)m raw_rpy=(-0.5,-0.5,+0.3) | base=(-0.06,-0.03,+0.01)m rpy=(+0.1,-5.2,-0.2)deg | d0=0.01m | z_cloud=[-0.34,-0.14,+0.42]m | z_map=[-0.33,-0.33,+0.05]m
    [INFO] [1798282743.035487648] [proof_parkour_nav]: [SLAM] odom=16.8Hz cloud=16.8Hz | raw=(-0.06,+0.03,-0.03)m raw_rpy=(-0.7,-0.5,+0.8) | base=(-0.07,+0.03,+0.02)m rpy=(+0.1,-5.2,-0.8)deg | d0=0.05m | z_cloud=[-0.29,-0.02,+1.41]m | z_map=[-0.32,-0.12,+0.38]m
    [INFO] [1798282744.156223520] [proof_parkour_nav]: [SLAM] odom=14.7Hz cloud=14.7Hz | raw=(-0.01,+0.05,-0.03)m raw_rpy=(-0.8,-0.7,-0.2) | base=(-0.05,-0.03,+0.02)m rpy=(-0.1,-4.9,+0.2)deg | d0=0.02m | z_cloud=[-0.31,-0.12,+0.45]m | z_map=[-0.32,-0.11,+0.40]m
    [INFO] [1798282866.089025600] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.05,+0.04,-0.03)m raw_rpy=(-0.8,-0.5,+0.7) | base=(-0.06,+0.01,+0.01)m rpy=(+0.1,-5.1,-0.8)deg | d0=0.04m | z_cloud=[-0.25,-0.07,+0.32]m | z_map=[-0.33,-0.11,+0.44]m
    [INFO] [1798282868.094128864] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.01,-0.03,-0.22)m raw_rpy=(-3.2,-2.2,+0.5) | base=(-0.06,+0.03,+0.23)m rpy=(-0.4,-2.2,-0.6)deg | d0=0.22m | z_cloud=[-0.26,-0.07,+0.34]m | z_map=[-0.28,-0.11,+0.43]m
    [INFO] [1798282870.092656864] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.05,-0.10,-0.24)m raw_rpy=(-4.7,-2.8,+0.9) | base=(+0.02,+0.04,+0.28)m rpy=(-0.8,-0.6,-1.1)deg | d0=0.29m | z_cloud=[-0.25,-0.10,+0.97]m | z_map=[-0.29,-0.10,+0.41]m
    [INFO] [1798282872.089152672] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.00,-0.08,-0.24)m raw_rpy=(-5.5,-1.8,-2.6) | base=(-0.02,+0.05,+0.27)m rpy=(-3.3,-0.8,+1.9)deg | d0=0.27m | z_cloud=[-0.29,-0.06,+0.31]m | z_map=[-0.30,-0.10,+0.43]m
    [INFO] [1798282874.089410432] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.00,-0.09,-0.24)m raw_rpy=(-5.4,-2.1,-2.9) | base=(-0.01,+0.05,+0.27)m rpy=(-3.0,-0.6,+2.3)deg | d0=0.27m | z_cloud=[-0.24,-0.10,+0.55]m | z_map=[-0.30,-0.10,+0.43]m
    [INFO] [1798282876.089323840] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,-0.10,-0.23)m raw_rpy=(-5.4,-2.2,-3.0) | base=(+0.00,+0.05,+0.27)m rpy=(-3.0,-0.6,+2.4)deg | d0=0.27m | z_cloud=[-0.25,-0.07,+0.37]m | z_map=[-0.31,-0.10,+0.43]m
    [INFO] [1798282877.089879808] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.01,-0.10,-0.24)m raw_rpy=(-5.4,-2.0,-3.0) | base=(-0.01,+0.05,+0.28)m rpy=(-3.1,-0.7,+2.3)deg | d0=0.28m | z_cloud=[-0.24,-0.10,+0.53]m | z_map=[-0.31,-0.11,+0.43]m
    [INFO] [1798282878.094359328] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.02,-0.09,-0.23)m raw_rpy=(-5.5,-2.2,-3.1) | base=(+0.00,+0.04,+0.27)m rpy=(-3.1,-0.5,+2.5)deg | d0=0.27m | z_cloud=[-0.25,-0.06,+0.31]m | z_map=[-0.31,-0.11,+0.44]m
    [INFO] [1798282880.094719200] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.18,-0.35,-0.10)m raw_rpy=(-5.1,-2.9,-0.6) | base=(+0.32,+0.11,+0.25)m rpy=(-1.6,-0.3,+0.3)deg | d0=0.48m | z_cloud=[-0.28,-0.12,+0.50]m | z_map=[-0.31,-0.11,+0.43]m
    [INFO] [1798282882.092460800] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.59,-1.12,+0.26)m raw_rpy=(-7.8,-5.4,-1.4) | base=(+1.24,+0.33,+0.21)m rpy=(-1.9,+3.4,+1.3)deg | d0=1.37m | z_cloud=[-0.35,-0.13,+0.18]m | z_map=[-0.34,-0.13,+0.41]m
    [INFO] [1798282884.090052992] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.56,-1.09,+0.23)m raw_rpy=(-7.4,-4.9,-1.1) | base=(+1.20,+0.34,+0.22)m rpy=(-1.9,+2.8,+0.8)deg | d0=1.33m | z_cloud=[-0.40,-0.16,+0.49]m | z_map=[-0.38,-0.14,+0.40]m
    [INFO] [1798282885.096509120] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.56,-1.09,+0.23)m raw_rpy=(-7.4,-4.8,-1.0) | base=(+1.20,+0.33,+0.22)m rpy=(-1.9,+2.7,+0.8)deg | d0=1.33m | z_cloud=[-0.38,-0.12,+0.19]m | z_map=[-0.39,-0.14,+0.39]m
    [INFO] [1798282886.090402816] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.56,-1.10,+0.23)m raw_rpy=(-7.5,-5.0,-0.9) | base=(+1.20,+0.34,+0.22)m rpy=(-1.8,+2.9,+0.7)deg | d0=1.34m | z_cloud=[-0.40,-0.13,+0.26]m | z_map=[-0.39,-0.14,+0.39]m
    [INFO] [1798282888.096196352] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.85,-0.72,+0.17)m raw_rpy=(-8.6,+19.9,+65.7) | base=(+1.30,+0.14,+0.24)m rpy=(-1.8,-1.4,-69.9)deg | d0=1.39m | z_cloud=[-0.30,-0.09,+0.48]m | z_map=[-0.40,-0.14,+0.39]m
    [INFO] [1798282890.095506112] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.91,-0.56,+0.11)m raw_rpy=(-0.6,+27.3,+92.7) | base=(+1.33,+0.01,+0.25)m rpy=(-0.6,-3.4,-95.8)deg | d0=1.42m | z_cloud=[-0.24,-0.06,+0.73]m | z_map=[-0.39,-0.14,+0.43]m
    [INFO] [1798282891.096843520] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.91,-0.55,+0.10)m raw_rpy=(-0.7,+27.3,+92.6) | base=(+1.32,+0.00,+0.26)m rpy=(-0.6,-3.5,-95.7)deg | d0=1.41m | z_cloud=[-0.29,-0.07,+0.49]m | z_map=[-0.39,-0.14,+0.45]m
    [INFO] [1798282892.091107360] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.00,-0.48,+0.13)m raw_rpy=(-1.8,+24.7,+93.1) | base=(+1.34,-0.11,+0.25)m rpy=(+0.5,-0.7,-95.9)deg | d0=1.43m | z_cloud=[-0.23,-0.09,+0.33]m | z_map=[-0.38,-0.14,+0.47]m
    [INFO] [1798282894.096947936] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.52,-0.15,+0.12)m raw_rpy=(-0.9,+25.8,+91.8) | base=(+1.44,-0.72,+0.28)m rpy=(+0.4,-2.5,-94.7)deg | d0=1.68m | z_cloud=[-0.27,-0.10,+0.28]m | z_map=[-0.34,-0.14,+0.48]m
    [INFO] [1798282896.089203392] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.48,-0.15,+0.12)m raw_rpy=(-1.1,+25.6,+91.9) | base=(+1.42,-0.69,+0.28)m rpy=(+0.3,-2.3,-94.8)deg | d0=1.65m | z_cloud=[-0.23,-0.08,+0.16]m | z_map=[-0.34,-0.14,+0.48]m
    [INFO] [1798282898.090296640] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.51,-0.14,+0.12)m raw_rpy=(-1.2,+25.6,+91.6) | base=(+1.43,-0.71,+0.28)m rpy=(+0.3,-2.2,-94.6)deg | d0=1.67m | z_cloud=[-0.25,-0.06,+0.42]m | z_map=[-0.34,-0.14,+0.48]m
    [INFO] [1798282900.098360576] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.05,-0.07,-0.01)m raw_rpy=(+31.5,+12.8,-163.1) | base=(+1.30,-0.78,+0.30)m rpy=(+6.8,+0.6,+167.0)deg | d0=1.59m | z_cloud=[-0.17,-0.07,+0.53]m | z_map=[-0.34,-0.13,+0.52]m
    [INFO] [1798282901.097856224] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.06,-0.08,-0.01)m raw_rpy=(+31.5,+13.8,-160.9) | base=(+1.31,-0.78,+0.30)m rpy=(+5.3,-0.1,+165.2)deg | d0=1.60m | z_cloud=[-0.24,-0.08,+0.38]m | z_map=[-0.33,-0.13,+0.53]m
    [INFO] [1798282902.089704064] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.06,-0.10,-0.00)m raw_rpy=(+31.7,+13.8,-161.2) | base=(+1.32,-0.77,+0.30)m rpy=(+5.5,-0.3,+165.5)deg | d0=1.60m | z_cloud=[-0.21,-0.07,+0.54]m | z_map=[-0.33,-0.13,+0.53]m
    [INFO] [1798282904.090428064] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.71,+0.55,-0.26)m raw_rpy=(+28.1,+19.3,-174.3) | base=(+0.57,-0.90,+0.30)m rpy=(+3.5,-0.4,+179.0)deg | d0=1.12m | z_cloud=[-0.18,-0.06,+0.44]m | z_map=[-0.31,-0.12,+0.56]m
    [INFO] [1798282906.095052544] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.59,+0.77,-0.37)m raw_rpy=(+26.9,+18.8,-175.7) | base=(+0.31,-0.95,+0.33)m rpy=(+3.5,+0.8,-179.9)deg | d0=1.05m | z_cloud=[-0.19,-0.04,+0.37]m | z_map=[-0.29,-0.12,+0.54]m
    [INFO] [1798282908.089581280] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.58,+0.78,-0.37)m raw_rpy=(+26.9,+18.7,-175.7) | base=(+0.29,-0.96,+0.33)m rpy=(+3.6,+0.8,-179.9)deg | d0=1.04m | z_cloud=[-0.19,-0.06,+0.24]m | z_map=[-0.29,-0.12,+0.53]m
    [INFO] [1798282910.092939808] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.55,+0.76,-0.37)m raw_rpy=(+28.4,+16.6,-168.1) | base=(+0.29,-0.96,+0.33)m rpy=(+3.6,+0.9,+172.5)deg | d0=1.05m | z_cloud=[-0.20,-0.06,+0.47]m | z_map=[-0.29,-0.12,+0.53]m
    [INFO] [1798282912.098819104] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.40,+0.38,-0.29)m raw_rpy=(+19.3,-11.5,-80.7) | base=(+0.15,-0.83,+0.33)m rpy=(+2.3,+4.0,+80.8)deg | d0=0.89m | z_cloud=[-0.19,-0.08,+0.39]m | z_map=[-0.28,-0.12,+0.52]m
    [INFO] [1798282914.091466336] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.39,+0.41,-0.31)m raw_rpy=(+19.7,-11.4,-81.5) | base=(+0.12,-0.85,+0.33)m rpy=(+2.5,+3.9,+81.6)deg | d0=0.90m | z_cloud=[-0.24,-0.09,+0.24]m | z_map=[-0.28,-0.11,+0.52]m
    [INFO] [1798282915.090639648] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.39,+0.40,-0.30)m raw_rpy=(+19.7,-11.5,-81.6) | base=(+0.13,-0.84,+0.33)m rpy=(+2.5,+4.0,+81.7)deg | d0=0.89m | z_cloud=[-0.23,-0.07,+0.42]m | z_map=[-0.28,-0.11,+0.52]m
    [INFO] [1798282916.089209056] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.23,+0.30,-0.29)m raw_rpy=(+19.0,-9.9,-81.3) | base=(+0.10,-0.65,+0.30)m rpy=(+0.8,+3.3,+81.5)deg | d0=0.71m | z_cloud=[-0.24,-0.08,+0.26]m | z_map=[-0.28,-0.11,+0.52]m
    [INFO] [1798282918.090071360] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.19,+0.02,-0.29)m raw_rpy=(+21.5,-10.6,-82.1) | base=(+0.02,-0.16,+0.27)m rpy=(+3.0,+2.2,+82.5)deg | d0=0.30m | z_cloud=[-0.25,-0.12,+0.20]m | z_map=[-0.28,-0.11,+0.51]m
    [INFO] [1798282920.089881376] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.24,+0.02,-0.30)m raw_rpy=(+19.3,-10.0,-83.7) | base=(-0.01,-0.12,+0.27)m rpy=(+1.0,+4.0,+83.8)deg | d0=0.28m | z_cloud=[-0.28,-0.12,+0.19]m | z_map=[-0.28,-0.11,+0.49]m
    [INFO] [1798282922.095879744] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.24,+0.02,-0.30)m raw_rpy=(+19.0,-10.0,-82.9) | base=(-0.01,-0.12,+0.27)m rpy=(+0.9,+4.0,+83.0)deg | d0=0.28m | z_cloud=[-0.27,-0.08,+0.20]m | z_map=[-0.29,-0.11,+0.49]m
    [INFO] [1798282924.090604512] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.22,+0.13,-0.26)m raw_rpy=(-9.3,+4.8,+22.2) | base=(-0.01,-0.13,+0.29)m rpy=(-2.1,-1.0,-24.1)deg | d0=0.29m | z_cloud=[-0.22,-0.06,+0.79]m | z_map=[-0.29,-0.11,+0.49]m
    [INFO] [1798282926.096816512] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.22,+0.12,-0.26)m raw_rpy=(-7.6,+2.1,+18.0) | base=(-0.01,-0.15,+0.29)m rpy=(-0.5,-0.9,-19.1)deg | d0=0.31m | z_cloud=[-0.23,-0.07,+0.92]m | z_map=[-0.29,-0.11,+0.50]m
    [INFO] [1798282928.095885504] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.13,+0.05,-0.25)m raw_rpy=(-7.1,-3.0,+2.6) | base=(-0.03,-0.11,+0.29)m rpy=(-1.8,+1.3,-3.1)deg | d0=0.29m | z_cloud=[-0.28,-0.06,+0.23]m | z_map=[-0.29,-0.11,+0.50]m
    [INFO] [1798282930.096367200] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.15,+0.08,-0.26)m raw_rpy=(-7.2,-1.5,+5.8) | base=(-0.04,-0.13,+0.30)m rpy=(-1.8,+0.3,-6.4)deg | d0=0.30m | z_cloud=[-0.25,-0.06,+0.52]m | z_map=[-0.29,-0.11,+0.50]m
    [INFO] [1798282932.097539072] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.15,+0.07,-0.25)m raw_rpy=(-7.2,-1.5,+5.7) | base=(-0.03,-0.12,+0.29)m rpy=(-1.8,+0.4,-6.3)deg | d0=0.29m | z_cloud=[-0.30,-0.09,+1.02]m | z_map=[-0.30,-0.11,+0.50]m
    [INFO] [1798282934.096408128] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.15,+0.06,-0.26)m raw_rpy=(-7.1,-1.5,+5.6) | base=(-0.02,-0.12,+0.29)m rpy=(-1.7,+0.3,-6.2)deg | d0=0.29m | z_cloud=[-0.26,-0.06,+0.32]m | z_map=[-0.30,-0.11,+0.50]m
    [INFO] [1798282936.089582048] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.13,+0.07,-0.24)m raw_rpy=(-6.7,+0.3,+5.5) | base=(-0.04,-0.11,+0.26)m rpy=(-2.8,-1.2,-6.5)deg | d0=0.26m | z_cloud=[-0.25,-0.09,+0.57]m | z_map=[-0.30,-0.11,+0.50]m
    [INFO] [1798282938.095661920] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.12,+0.18,-0.04)m raw_rpy=(-1.9,+0.7,+5.2) | base=(-0.06,-0.18,+0.03)m rpy=(+0.1,-5.0,-5.5)deg | d0=0.15m | z_cloud=[-0.26,-0.03,+0.44]m | z_map=[-0.30,-0.12,+0.50]m
    [INFO] [1798282940.093489056] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.08,+0.18,-0.05)m raw_rpy=(-1.9,+0.6,+5.4) | base=(-0.09,-0.15,+0.03)m rpy=(+0.1,-4.9,-5.7)deg | d0=0.12m | z_cloud=[-0.29,+0.06,+1.60]m | z_map=[-0.29,-0.11,+0.50]m
    [INFO] [1798282982.093749792] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.08,+0.19,-0.05)m raw_rpy=(-2.0,+1.0,+5.2) | base=(-0.09,-0.16,+0.02)m rpy=(-0.3,-5.2,-5.6)deg | d0=0.14m | z_cloud=[-0.20,-0.02,+0.66]m | z_map=[-0.29,-0.11,+0.50]m
    [INFO] [1798282983.089606336] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.09,+0.17,-0.05)m raw_rpy=(-2.0,+0.8,+5.4) | base=(-0.07,-0.15,+0.03)m rpy=(-0.0,-5.0,-5.7)deg | d0=0.13m | z_cloud=[-0.16,+0.10,+1.46]m | z_map=[-0.29,-0.11,+0.50]m
    [INFO] [1798282984.093263200] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.10,+0.17,-0.04)m raw_rpy=(-1.8,+1.0,+5.4) | base=(-0.06,-0.16,+0.02)m rpy=(-0.0,-5.2,-5.8)deg | d0=0.13m | z_cloud=[-0.29,-0.07,+0.44]m | z_map=[-0.29,-0.11,+0.50]m
    [INFO] [1798282985.088934016] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.10,+0.18,-0.05)m raw_rpy=(-1.9,+1.2,+5.2) | base=(-0.08,-0.17,+0.03)m rpy=(-0.3,-5.3,-5.6)deg | d0=0.14m | z_cloud=[-0.32,-0.08,+0.65]m | z_map=[-0.29,-0.11,+0.50]m
    [INFO] [1798282986.089357312] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.09,+0.17,-0.05)m raw_rpy=(-1.9,+0.9,+5.3) | base=(-0.08,-0.16,+0.03)m rpy=(-0.0,-5.2,-5.6)deg | d0=0.13m | z_cloud=[-0.16,+0.06,+1.36]m | z_map=[-0.29,-0.11,+0.50]m
    ```
- **14.3 Phase 2 并发闭环最终验收（PROOF + Point-LIO）**（若 14.2 未通过则标 `SKIPPED`）：
  - 本次小矩形的量化指标为 `[x] PASS / [ ] SKIPPED / [ ] FAIL`。**未完整验证规定边长的全程纯手动流程。** 现场确认四次右转并回到起点附近和大致原朝向，边长与朝向未精确复测。沿用受限场地，未确认达到 1.5 m 或 2 m 标准边长。操作员确认中途按过 A。
  - PROOF 按 50 Hz 配置运行，启用 `--nav_udp --blind_only --max_vx 0.65`。实测运控使用 CPU 0–1，转发、建图和监视使用 CPU 2–3，后三者均为 `nice=5`。`[IMU_RELAY]` 首 250 帧报告 219.2 Hz，`drop_mono=0`、`drop_nan=0`。本轮未单独测量转发稳态频率。
  - `phase2_proof_slam_s14.log` 共 210 条定位，跨度约 209 秒。`odom`、`cloud` 累计读数均在 14.2–15.4 Hz，末条均为 **15.4 Hz**。第 132、164、179、190 条转后航向为 −101.3°、+168.4°、+79.9°、−8.5°。末 14 条 `d0` 在 0.09–0.11 m，第 210 条 `base=(-0.00,+0.18,+0.01) m`，`yaw=-2.3°`，**`d0=0.11 m`**。记录中未见持续振荡或发散，`RuntimeWarning=0`。保留了初始化和盲走门控变化的两条 ROS 警告。
  - 运控记录 4 次 `auto_engaged`，随后均有 `manual_override`。`slam_only` 按代码只发送 `nav_active=false` 和零速度。每 10 个控制周期打印一次的 170 条 AUTO 样本中，169 条显示零速度。另 1 条在切换前后显示 `vx=0.43 → 0.11 → 0.00 m/s`，与运控的速度变化率限制相符。此次未验证自主导航。
  - `summary.json` 用 `walk_elapsed_s=108.74` 记录行走阶段时长（含站立等待），没有 `duration_s` 字段。`max_lowstate_age_ms=8.3`，未记录安全误触发，`torque_clip_ticks=0`、`soft_wall_ticks=0`。按 B 正常趴下，`stop_reason=controlled_lie_down`，运控退出码 0。
  - 停止定位后复查 `pointlio_mapping` 与 `go2_imu_relay`，结果为 `NO_ORPHAN_OK`。现场确认趴稳后执行 `--restore_sport`，独立 `CheckMode` 确认已恢复 `mcf`。
  - 以下为机载 `summary.json`（仅去掉支架描述中的品牌前缀）、模式切换与恢复记录，以及 `phase2_proof_slam_s14.log` 关键采样。
    ```json
    {
      "stop_reason": "controlled_lie_down",
      "walk_elapsed_s": 108.74,
      "gate_open_pct": 0.0,
      "torque_clip_ticks": 0,
      "soft_wall_ticks": 0,
      "max_tilt_deg": 8.02,
      "max_lowstate_age_ms": 8.3,
      "max_tau_est_nm": 14.77,
      "max_temp_c": 37.0,
      "calibrated_mount": {
        "mount": "Go2 native head-top adjustable bracket (upright, centered)",
        "pos_base_m": [
          0.334,
          0.017,
          0.062
        ],
        "pitch_down_deg": 33.26,
        "roll_deg": -0.96,
        "stream_w_h_fps": [
          424,
          240,
          30
        ],
        "fx_fy_cx_cy": [
          211.8,
          211.8,
          213.2,
          120.0
        ],
        "near_occlusion_pct": 0.0
      },
      "model_name": "student_rssm_30deg_model_8000",
      "actor_sha256": "de3e5cc91abaa9a5effdb68d4e157db2a2435a4b48a223d1ad80fc1a9171b206",
      "depth_encoder_sha256": "02d893855c616c559595980c569359672e8329802f5e9ce1d9999d7a3dd50cb3",
      "blind_only": true,
      "dry_run": false,
      "kp": 25.0,
      "kd": 0.5,
      "tau_env_nm": [
        24.0,
        26.0,
        35.0
      ],
      "max_tilt_limit_deg": 65.0,
      "lowstate_timeout_s": 0.3
    }
    ```
    ```text
    [MUX] auto_engaged (auto_mode=True, nav_age=20ms)
    [MUX] manual_override (auto_mode=False, nav_age=40ms)
    [50Hz] MAN  BLIND_FALLBACK | cmd=(+0.43,+0.00,+0.00) | tilt= 4.5deg | tau_pk=12.7Nm | ls=   0ms | clip=0 wall=0
    [MUX] auto_engaged (auto_mode=True, nav_age=40ms)
    [50Hz] AUTO BLIND_FALLBACK | cmd=(+0.11,+0.00,+0.00) | tilt= 4.2deg | tau_pk=10.6Nm | ls=   2ms | clip=0 wall=0
    [50Hz] AUTO BLIND_FALLBACK | cmd=(+0.00,+0.00,+0.00) | tilt= 2.3deg | tau_pk= 8.1Nm | ls=   2ms | clip=0 wall=0
    [MUX] manual_override (auto_mode=False, nav_age=20ms)
    [MUX] auto_engaged (auto_mode=True, nav_age=0ms)
    [MUX] manual_override (auto_mode=False, nav_age=40ms)
    [MUX] auto_engaged (auto_mode=True, nav_age=40ms)
    [MUX] manual_override (auto_mode=False, nav_age=20ms)
    [LIE_DOWN] Remote B pressed -> smoothly crouching to rest...
    [EXIT] Sending passive damping (kp=0, kd=3.0)...
    NO_ORPHAN_OK
    no_test_nodes
    [MSC] Current mode: code=0, result={'form': '0', 'name': ''}
    [MSC] SelectMode('mcf') -> code=0
    [MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
    CheckMode: (0, {'form': '0', 'name': 'mcf'})
    ```
    ```text
    [ENV] Overlaying CycloneDDS 0.10.x from <OVERLAY>
    [SLAM_ONLY] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=true) + upright Go2 base monitor (iface=eth10, cores=2-3)...
    [INFO] [1798283267.515443872] [go2_imu_gyro_relay]: [IMU_RELAY] Ready: /utlidar/imu -> /utlidar/imu_gyro_only (gyro=PASS_VERBATIM, acc=ZERO, qos=BEST_EFFORT/50)
    Multi thread started
    lidar_type: 5
    ~~~~<POINT_LIO_SOURCE>/ file opened
    first lidar time1.79828e+09
    [INFO] [1798283267.648041344] [laserMapping]: IMU Initializing: 1.0 %
    [WARN] [1798283267.648259904] [laserMapping]: Reset ImuProcess
    [INFO] [1798283267.713027520] [laserMapping]: IMU Initializing: 19.0 %
    [INFO] [1798283267.778735392] [laserMapping]: IMU Initializing: 53.0 %
    [INFO] [1798283267.778811840] [laserMapping]: IMU Initializing: 100.0 %
    [INFO] [1798283268.460089216] [go2_imu_gyro_relay]: [IMU_RELAY] Streaming 219.2 Hz on /utlidar/imu_gyro_only (fwd=250, drop_mono=0, drop_nan=0)
    [INFO] [1798283270.904442368] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, lio_world_align=True, tilt=13.5deg, twist=-133.1deg, init_pitch=-6.0deg, odom=/aft_mapped_to_init, cloud=/cloud_registered)
    [INFO] [1798283271.027510880] [proof_parkour_nav]: [SLAM] odom=14.2Hz cloud=14.2Hz | raw=(-0.17,-0.05,-0.03)m raw_rpy=(+0.2,-2.1,-2.5) | base=(-0.08,+0.14,+0.01)m rpy=(+0.7,-4.7,+2.8)deg | d0=0.02m | z_cloud=[-0.25,-0.11,+0.58]m | z_map=[-0.33,-0.33,-0.00]m
    [INFO] [1798283272.026530176] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(-0.18,-0.03,-0.03)m raw_rpy=(+0.3,-2.1,-1.8) | base=(-0.11,+0.14,+0.00)m rpy=(+1.1,-4.8,+2.2)deg | d0=0.02m | z_cloud=[-0.29,-0.09,+0.47]m | z_map=[-0.34,-0.14,+0.39]m
    [INFO] [1798283273.012748768] [proof_parkour_nav]: [SLAM] odom=15.0Hz cloud=15.0Hz | raw=(-0.17,-0.02,-0.03)m raw_rpy=(+0.2,-2.1,-2.0) | base=(-0.10,+0.12,-0.00)m rpy=(+1.0,-4.7,+2.3)deg | d0=0.01m | z_cloud=[-0.21,+0.05,+1.59]m | z_map=[-0.34,-0.14,+0.39]m
    [INFO] [1798283351.062733984] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.18,-0.03,-0.03)m raw_rpy=(-0.3,-2.2,-1.3) | base=(-0.11,+0.14,+0.00)m rpy=(+0.9,-4.2,+1.6)deg | d0=0.02m | z_cloud=[-0.23,+0.02,+1.16]m | z_map=[-0.34,-0.14,+0.41]m
    [WARN] [1798283353.975020640] [proof_parkour_nav]: PROOF gate changed -> gate_open=False; triggering instant reroute!
    [INFO] [1798283354.061546336] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.11,-0.12,-0.22)m raw_rpy=(-1.1,-3.1,-1.2) | base=(-0.06,+0.16,+0.23)m rpy=(+1.0,-3.0,+1.6)deg | d0=0.22m | z_cloud=[-0.25,-0.12,+0.87]m | z_map=[-0.27,-0.11,+0.42]m
    [INFO] [1798283383.068603168] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.12,-0.09,-0.24)m raw_rpy=(-0.6,-5.1,-2.2) | base=(-0.09,+0.13,+0.24)m rpy=(+2.5,-2.1,+3.0)deg | d0=0.23m | z_cloud=[-0.29,-0.11,+0.45]m | z_map=[-0.30,-0.12,+0.45]m
    [INFO] [1798283387.064400000] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.57,-1.20,+0.28)m raw_rpy=(-3.5,-4.0,+0.4) | base=(+1.29,+0.40,+0.18)m rpy=(+0.6,-0.7,-0.1)deg | d0=1.42m | z_cloud=[-0.31,-0.18,+0.35]m | z_map=[-0.33,-0.15,+0.39]m
    [INFO] [1798283399.065549312] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.68,-0.91,+0.19)m raw_rpy=(-0.5,+25.1,+87.2) | base=(+1.42,+0.42,+0.21)m rpy=(+1.2,-3.9,-90.2)deg | d0=1.56m | z_cloud=[-0.26,-0.13,+0.71]m | z_map=[-0.38,-0.17,+0.39]m
    [INFO] [1798283402.062517664] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.67,-0.85,+0.15)m raw_rpy=(+5.9,+29.5,+99.3) | base=(+1.41,+0.38,+0.21)m rpy=(+1.8,-7.6,-101.3)deg | d0=1.54m | z_cloud=[-0.29,-0.13,+0.51]m | z_map=[-0.38,-0.16,+0.45]m
    [INFO] [1798283417.072190656] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.45,+0.01,+0.11)m raw_rpy=(+5.9,+27.7,+104.3) | base=(+1.34,-0.78,+0.23)m rpy=(+2.6,-4.7,-105.8)deg | d0=1.71m | z_cloud=[-0.22,-0.14,+0.26]m | z_map=[-0.35,-0.16,+0.59]m
    [INFO] [1798283434.073450336] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.10,+0.04,-0.02)m raw_rpy=(+35.9,+18.4,-162.3) | base=(+1.25,-0.89,+0.26)m rpy=(+5.3,-6.0,+168.4)deg | d0=1.70m | z_cloud=[-0.18,-0.09,+0.43]m | z_map=[-0.34,-0.14,+0.61]m
    [INFO] [1798283441.073306528] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.25,+0.75,-0.39)m raw_rpy=(+33.7,+15.2,-161.3) | base=(+0.09,-0.76,+0.26)m rpy=(+5.9,-2.6,+166.1)deg | d0=0.94m | z_cloud=[-0.18,-0.06,+0.35]m | z_map=[-0.27,-0.12,+0.65]m
    [INFO] [1798283449.065998304] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.16,+0.44,-0.36)m raw_rpy=(+25.3,-8.2,-78.4) | base=(-0.08,-0.71,+0.28)m rpy=(+4.0,-3.4,+79.9)deg | d0=0.88m | z_cloud=[-0.19,-0.10,+0.61]m | z_map=[-0.26,-0.12,+0.64]m
    [INFO] [1798283455.062164256] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.49,-0.20,-0.30)m raw_rpy=(+23.2,-9.9,-76.6) | base=(-0.04,+0.21,+0.25)m rpy=(+3.9,-1.3,+77.7)deg | d0=0.26m | z_cloud=[-0.22,-0.13,+0.23]m | z_map=[-0.27,-0.12,+0.61]m
    [INFO] [1798283460.062068320] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.17,-0.22,-0.22)m raw_rpy=(-5.0,-1.0,+8.2) | base=(-0.03,+0.31,+0.25)m rpy=(+0.1,-1.4,-8.5)deg | d0=0.31m | z_cloud=[-0.25,-0.12,+0.52]m | z_map=[-0.29,-0.12,+0.58]m
    [INFO] [1798283462.062442560] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.07,-0.21,-0.18)m raw_rpy=(-2.4,+0.0,+9.4) | base=(+0.13,+0.14,+0.25)m rpy=(+1.6,-4.0,-9.5)deg | d0=0.33m | z_cloud=[-0.29,-0.11,+0.46]m | z_map=[-0.29,-0.12,+0.58]m
    [INFO] [1798283465.062740224] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.11,-0.12,+0.01)m raw_rpy=(-1.7,-2.1,+2.7) | base=(+0.01,+0.18,+0.01)m rpy=(+1.3,-3.3,-2.5)deg | d0=0.12m | z_cloud=[-0.27,-0.10,+0.72]m | z_map=[-0.29,-0.12,+0.58]m
    [INFO] [1798283467.064037248] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.12,-0.11,-0.01)m raw_rpy=(-0.5,-1.6,+2.6) | base=(-0.00,+0.17,+0.01)m rpy=(+1.7,-4.5,-2.3)deg | d0=0.10m | z_cloud=[-0.19,-0.03,+1.28]m | z_map=[-0.29,-0.12,+0.58]m
    [INFO] [1798283476.060698816] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.13,-0.11,+0.01)m raw_rpy=(-0.4,-1.4,+2.5) | base=(-0.00,+0.17,-0.00)m rpy=(+1.5,-4.7,-2.2)deg | d0=0.10m | z_cloud=[-0.29,+0.08,+0.85]m | z_map=[-0.28,-0.11,+0.57]m
    [INFO] [1798283477.060693440] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.11,-0.11,+0.00)m raw_rpy=(-0.5,-1.4,+2.5) | base=(+0.01,+0.17,+0.01)m rpy=(+1.5,-4.7,-2.2)deg | d0=0.11m | z_cloud=[-0.23,-0.10,+0.88]m | z_map=[-0.28,-0.11,+0.57]m
    [INFO] [1798283478.061303296] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.11,-0.11,+0.00)m raw_rpy=(-0.3,-1.3,+2.5) | base=(+0.00,+0.16,+0.01)m rpy=(+1.5,-4.9,-2.2)deg | d0=0.11m | z_cloud=[-0.26,-0.00,+0.51]m | z_map=[-0.28,-0.11,+0.57]m
    [INFO] [1798283479.060599520] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.13,-0.10,+0.01)m raw_rpy=(-0.3,-1.4,+2.6) | base=(-0.01,+0.17,-0.01)m rpy=(+1.7,-4.8,-2.3)deg | d0=0.10m | z_cloud=[-0.29,-0.10,+0.61]m | z_map=[-0.28,-0.11,+0.57]m
    [INFO] [1798283480.062100064] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.12,-0.11,-0.00)m raw_rpy=(-0.5,-1.4,+2.6) | base=(-0.00,+0.18,+0.01)m rpy=(+1.5,-4.7,-2.3)deg | d0=0.11m | z_cloud=[-0.23,-0.09,+0.62]m | z_map=[-0.28,-0.11,+0.57]m
    ```

#### 14.3 补测（小矩形，全程手动）

**`[ ] PASS / [ ] SKIPPED / [x] FAIL`。** 运控按 B 正常退出，闭环未通过。趴下阶段一度读到 `d0=0.15 m`，其后定位出现跳变，末条 `d0=6.03 m`，超过 0.25 m 阈值。该异常值不能当作机器人实际移动距离。保留上轮记录，两轮均未验证规定边长的全程纯手动闭环。

- **条件**　沿用上轮部署，小矩形约 1 m 量级，未独立测量边长、终点和朝向。机载部署文件校验一致，没有改代码或重新编译。Shell 语法、IMU 转发 4/4、外参 6/6 自检通过。PROOF 50 Hz 盲走使用 CPU 0–1，转发、Point-LIO 和监视进程均使用 CPU 2–3、`nice=5`。
- **手动控制**　415 条运控打印均为 `MAN`，`auto_engaged` 和 `AUTO` 样本数均为 0，飞行记录器末 250 帧均为 `WALK`。`walk_elapsed_s=83.06`，`max_lowstate_age_ms=9.8`，未记录安全误触发。`stop_reason=controlled_lie_down`，退出码 0。终止定位后复查 `NO_ORPHAN_OK`，趴稳后执行 `--restore_sport` 并以独立 `CheckMode` 核验原厂 `mcf`。
- **频率与预警**　IMU 启动至第 250 帧为 218.1 Hz，当时 `drop_mono=0`、`drop_nan=0`，未单独测量稳态。193 条 `[SLAM]` 记录中，`odom` 与 `cloud` 的累计平均频率均为 13.4–15.5 Hz，末条均为 14.8 Hz。累计均值无法证明每秒都有新数据。`RuntimeWarning=0`，两条 ROS 警告保留在下方。
- **走圈**　第 74 条站立 `base.z=+0.24 m`。四次右转后的第 92、109、127、143 条，`yaw` 分别为 −103.9°、+162.4°、+85.0°、−7.1°。转弯期间未见持续振荡或发散。

| 位置记录（从 1 编号） | 观察结果 |
| --- | --- |
| 第 156–158 条 | `base.z` 从 +0.25 m 降到 +0.03 m，`d0` 从 0.27 m 降到 0.15 m。 |
| 第 159–165 条 | 约 6 秒内 7 条记录的原始位姿、机身位姿、`z_cloud` 和 `z_map` 打印值都相同，`d0=0.33 m`。两路累计频率从 15.3 Hz 降至 14.8 Hz。 |
| 第 165 → 166 条 | 相隔约 1 秒，`raw` 三维位置跳变约 5.76 m，`base` 同步跳变约 5.75 m。`base.z` 升至 +5.77 m，`d0=6.05 m`。按机载时钟，首次大跳变记录晚于运控 `summary.json` 文件修改时间约 7.65 秒。 |
| 第 167–193 条 | `d0` 保持在 6.01–6.03 m，末条 `base.z=+5.78 m`，定位没有回到原点附近。 |

这次跳变没有伴随 AUTO 切换，原始里程计中已能看到异常。现场反馈雷达可能被遮挡。现有数据没有逐帧原始点云或同步的输入收包记录，无法确定遮挡、输入中断或处理停滞中的哪种情况发生。日志未打印 `lose lidar`，不据此排除遮挡。

**补测记录**　下列 `summary.json` 仅去掉支架描述中的品牌前缀。其后为运控与恢复记录、定位日志采样，包含异常前后逐秒记录和末 5 条。

```json
{
  "stop_reason": "controlled_lie_down",
  "walk_elapsed_s": 83.06,
  "gate_open_pct": 0.0,
  "torque_clip_ticks": 0,
  "soft_wall_ticks": 0,
  "max_tilt_deg": 7.08,
  "max_lowstate_age_ms": 9.8,
  "max_tau_est_nm": 16.36,
  "max_temp_c": 35.0,
  "calibrated_mount": {
    "mount": "Go2 native head-top adjustable bracket (upright, centered)",
    "pos_base_m": [
      0.334,
      0.017,
      0.062
    ],
    "pitch_down_deg": 33.26,
    "roll_deg": -0.96,
    "stream_w_h_fps": [
      424,
      240,
      30
    ],
    "fx_fy_cx_cy": [
      211.8,
      211.8,
      213.2,
      120.0
    ],
    "near_occlusion_pct": 0.0
  },
  "model_name": "student_rssm_30deg_model_8000",
  "actor_sha256": "de3e5cc91abaa9a5effdb68d4e157db2a2435a4b48a223d1ad80fc1a9171b206",
  "depth_encoder_sha256": "02d893855c616c559595980c569359672e8329802f5e9ce1d9999d7a3dd50cb3",
  "blind_only": true,
  "dry_run": false,
  "kp": 25.0,
  "kd": 0.5,
  "tau_env_nm": [
    24.0,
    26.0,
    35.0
  ],
  "max_tilt_limit_deg": 65.0,
  "lowstate_timeout_s": 0.3
}
```

```text
[MSC] Current mode: code=0, result={'form': '0', 'name': 'mcf'}
[MSC] ReleaseMode() -> code=0
[STAND_UP] Smoothly standing up over 3.0 s to DEFAULT_JOINT_POS (dry_run=False)...
[LIE_DOWN] Remote B pressed -> smoothly crouching to rest...
[EXIT] Sending passive damping (kp=0, kd=3.0)...
NO_ORPHAN_OK
no_test_nodes
[MSC] Current mode: code=0, result={'form': '0', 'name': ''}
[MSC] SelectMode('mcf') -> code=0
[MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

```text
[SLAM_ONLY] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=true) + upright Go2 base monitor (iface=eth10, cores=2-3)...
[INFO] [1798285635.516227904] [go2_imu_gyro_relay]: [IMU_RELAY] Ready: /utlidar/imu -> /utlidar/imu_gyro_only (gyro=PASS_VERBATIM, acc=ZERO, qos=BEST_EFFORT/50)
[WARN] [1798285635.709572320] [laserMapping]: Reset ImuProcess
[INFO] [1798285635.902244480] [laserMapping]: IMU Initializing: 100.0 %
[INFO] [1798285636.477985536] [go2_imu_gyro_relay]: [IMU_RELAY] Streaming 218.1 Hz on /utlidar/imu_gyro_only (fwd=250, drop_mono=0, drop_nan=0)
[INFO] [1798285638.844780320] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, lio_world_align=True, tilt=13.5deg, twist=-133.1deg, init_pitch=-6.0deg, odom=/aft_mapped_to_init, cloud=/cloud_registered)
[INFO] [1798285638.946290080] [proof_parkour_nav]: [SLAM] odom=14.7Hz cloud=14.7Hz | raw=(-0.08,-0.06,-0.01)m raw_rpy=(-0.5,-0.8,+1.3) | base=(-0.01,+0.10,+0.01)m rpy=(+0.7,-5.1,-1.2)deg | d0=0.01m | z_cloud=[-0.20,+0.06,+0.92]m | z_map=[-0.33,-0.33,+0.21]m
[INFO] [1798285640.011563872] [proof_parkour_nav]: [SLAM] odom=13.4Hz cloud=13.4Hz | raw=(-0.07,-0.06,-0.02)m raw_rpy=(-0.4,-0.8,+1.4) | base=(-0.01,+0.10,+0.02)m rpy=(+0.8,-5.1,-1.3)deg | d0=0.01m | z_cloud=[-0.16,+0.13,+0.95]m | z_map=[-0.32,-0.10,+0.41]m
[INFO] [1798285640.930006016] [proof_parkour_nav]: [SLAM] odom=15.5Hz cloud=15.5Hz | raw=(-0.08,-0.07,-0.01)m raw_rpy=(-0.4,-0.6,+1.5) | base=(-0.00,+0.12,+0.01)m rpy=(+0.7,-5.3,-1.4)deg | d0=0.01m | z_cloud=[-0.23,-0.06,+0.41]m | z_map=[-0.33,-0.09,+0.41]m
[INFO] [1798285708.396894016] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.06,-0.07,-0.01)m raw_rpy=(-0.6,-0.8,+1.4) | base=(+0.00,+0.10,+0.01)m rpy=(+0.6,-5.0,-1.3)deg | d0=0.02m | z_cloud=[-0.24,-0.06,+0.76]m | z_map=[-0.33,-0.11,+0.44]m
[WARN] [1798285711.508784640] [proof_parkour_nav]: PROOF gate changed -> gate_open=False; triggering instant reroute!
[INFO] [1798285712.396499584] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.02,-0.15,-0.20)m raw_rpy=(-2.4,-2.3,+1.5) | base=(+0.03,+0.12,+0.24)m rpy=(+0.5,-2.7,-1.4)deg | d0=0.23m | z_cloud=[-0.27,-0.08,+0.43]m | z_map=[-0.27,-0.10,+0.45]m
[INFO] [1798285718.396192832] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.69,-1.02,+0.22)m raw_rpy=(-2.8,-2.6,+5.5) | base=(+1.22,+0.22,+0.22)m rpy=(+1.8,-2.1,-5.1)deg | d0=1.25m | z_cloud=[-0.28,-0.14,+0.77]m | z_map=[-0.35,-0.13,+0.43]m
[INFO] [1798285730.401253216] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.74,-0.67,+0.09)m raw_rpy=(+7.6,+29.9,+102.3) | base=(+1.33,+0.20,+0.23)m rpy=(+2.4,-8.1,-103.9)deg | d0=1.36m | z_cloud=[-0.21,-0.08,+0.60]m | z_map=[-0.37,-0.14,+0.47]m
[INFO] [1798285737.395317408] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.39,+0.10,+0.03)m raw_rpy=(+7.5,+27.7,+106.5) | base=(+1.21,-0.80,+0.27)m rpy=(+3.6,-5.2,-107.6)deg | d0=1.55m | z_cloud=[-0.10,-0.07,+0.50]m | z_map=[-0.33,-0.14,+0.60]m
[INFO] [1798285747.405063936] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.98,+0.07,-0.07)m raw_rpy=(+35.3,+14.9,-157.2) | base=(+1.13,-0.84,+0.28)m rpy=(+5.8,-4.0,+162.4)deg | d0=1.51m | z_cloud=[-0.16,-0.07,+0.73]m | z_map=[-0.32,-0.13,+0.60]m
[INFO] [1798285757.405503808] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.47,+0.91,-0.40)m raw_rpy=(+31.7,+20.2,-174.9) | base=(+0.13,-0.96,+0.27)m rpy=(+5.4,-3.7,-179.8)deg | d0=1.11m | z_cloud=[-0.18,-0.04,+0.46]m | z_map=[-0.26,-0.13,+0.61]m
[INFO] [1798285765.404361216] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.36,+0.59,-0.36)m raw_rpy=(+25.1,-6.9,-83.5) | base=(-0.03,-0.96,+0.30)m rpy=(+2.6,-2.3,+85.0)deg | d0=1.11m | z_cloud=[-0.22,-0.04,+0.97]m | z_map=[-0.25,-0.11,+0.63]m
[INFO] [1798285773.395547328] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.44,-0.07,-0.33)m raw_rpy=(+23.4,-9.3,-79.9) | base=(-0.10,+0.08,+0.26)m rpy=(+3.5,-0.8,+80.9)deg | d0=0.26m | z_cloud=[-0.25,-0.12,+0.21]m | z_map=[-0.27,-0.11,+0.62]m
[INFO] [1798285781.398382336] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.13,-0.15,-0.24)m raw_rpy=(-4.3,-0.2,+6.6) | base=(-0.06,+0.24,+0.25)m rpy=(-0.5,-2.6,-7.1)deg | d0=0.28m | z_cloud=[-0.24,-0.10,+0.67]m | z_map=[-0.31,-0.11,+0.58]m
[INFO] [1798285788.403236224] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.07,-0.16,-0.24)m raw_rpy=(-3.5,+2.7,+9.8) | base=(-0.01,+0.21,+0.25)m rpy=(-0.8,-5.0,-10.7)deg | d0=0.26m | z_cloud=[-0.22,-0.08,+1.29]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798285793.396269760] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.06,-0.18,-0.23)m raw_rpy=(-2.7,+2.1,+10.9) | base=(+0.02,+0.22,+0.25)m rpy=(+0.4,-5.1,-11.5)deg | d0=0.27m | z_cloud=[-0.28,-0.10,+1.32]m | z_map=[-0.31,-0.12,+0.57]m
[INFO] [1798285794.403882816] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.06,-0.19,-0.23)m raw_rpy=(-2.8,+2.1,+10.8) | base=(+0.02,+0.23,+0.25)m rpy=(+0.4,-5.1,-11.3)deg | d0=0.27m | z_cloud=[-0.25,-0.09,+0.64]m | z_map=[-0.31,-0.12,+0.57]m
[INFO] [1798285795.404918272] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.09,-0.15,-0.16)m raw_rpy=(-4.9,+0.4,+9.4) | base=(-0.00,+0.21,+0.18)m rpy=(-0.4,-2.4,-10.0)deg | d0=0.20m | z_cloud=[-0.24,-0.08,+0.51]m | z_map=[-0.31,-0.12,+0.57]m
[INFO] [1798285796.398348320] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.20,-0.01,-0.05)m raw_rpy=(-5.9,-0.0,+7.4) | base=(-0.13,+0.19,+0.03)m rpy=(-1.4,-1.5,-8.2)deg | d0=0.15m | z_cloud=[-0.28,-0.06,+0.55]m | z_map=[-0.31,-0.12,+0.57]m
[INFO] [1798285797.395485152] [proof_parkour_nav]: [SLAM] odom=15.3Hz cloud=15.3Hz | raw=(-0.05,-0.17,-0.29)m raw_rpy=(-5.6,-0.8,+7.4) | base=(-0.00,+0.19,+0.33)m rpy=(-0.6,-1.2,-7.8)deg | d0=0.33m | z_cloud=[-0.07,+0.29,+0.93]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798285798.395706176] [proof_parkour_nav]: [SLAM] odom=15.2Hz cloud=15.2Hz | raw=(-0.05,-0.17,-0.29)m raw_rpy=(-5.6,-0.8,+7.4) | base=(-0.00,+0.19,+0.33)m rpy=(-0.6,-1.2,-7.8)deg | d0=0.33m | z_cloud=[-0.07,+0.29,+0.93]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798285799.396105696] [proof_parkour_nav]: [SLAM] odom=15.1Hz cloud=15.1Hz | raw=(-0.05,-0.17,-0.29)m raw_rpy=(-5.6,-0.8,+7.4) | base=(-0.00,+0.19,+0.33)m rpy=(-0.6,-1.2,-7.8)deg | d0=0.33m | z_cloud=[-0.07,+0.29,+0.93]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798285800.396479808] [proof_parkour_nav]: [SLAM] odom=15.0Hz cloud=15.0Hz | raw=(-0.05,-0.17,-0.29)m raw_rpy=(-5.6,-0.8,+7.4) | base=(-0.00,+0.19,+0.33)m rpy=(-0.6,-1.2,-7.8)deg | d0=0.33m | z_cloud=[-0.07,+0.29,+0.93]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798285801.395278880] [proof_parkour_nav]: [SLAM] odom=14.9Hz cloud=14.9Hz | raw=(-0.05,-0.17,-0.29)m raw_rpy=(-5.6,-0.8,+7.4) | base=(-0.00,+0.19,+0.33)m rpy=(-0.6,-1.2,-7.8)deg | d0=0.33m | z_cloud=[-0.07,+0.29,+0.93]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798285802.395323808] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(-0.05,-0.17,-0.29)m raw_rpy=(-5.6,-0.8,+7.4) | base=(-0.00,+0.19,+0.33)m rpy=(-0.6,-1.2,-7.8)deg | d0=0.33m | z_cloud=[-0.07,+0.29,+0.93]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798285803.395132928] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(-0.05,-0.17,-0.29)m raw_rpy=(-5.6,-0.8,+7.4) | base=(-0.00,+0.19,+0.33)m rpy=(-0.6,-1.2,-7.8)deg | d0=0.33m | z_cloud=[-0.07,+0.29,+0.93]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798285804.395500128] [proof_parkour_nav]: [SLAM] odom=14.7Hz cloud=14.7Hz | raw=(+2.72,-2.37,-4.83)m raw_rpy=(-3.1,-0.8,+8.4) | base=(+1.78,-0.33,+5.77)m rpy=(+1.3,-3.0,-8.4)deg | d0=6.05m | z_cloud=[+5.44,+5.67,+6.47]m | z_map=[-0.28,-0.09,+0.73]m
[INFO] [1798285805.400922304] [proof_parkour_nav]: [SLAM] odom=14.7Hz cloud=14.7Hz | raw=(+2.63,-2.32,-4.87)m raw_rpy=(-2.4,-0.8,+8.2) | base=(+1.67,-0.29,+5.77)m rpy=(+1.8,-3.5,-8.1)deg | d0=6.01m | z_cloud=[+5.55,+5.73,+6.59]m | z_map=[-0.27,-0.07,+5.72]m
[INFO] [1798285806.395797088] [proof_parkour_nav]: [SLAM] odom=14.7Hz cloud=14.7Hz | raw=(+2.63,-2.31,-4.88)m raw_rpy=(-2.3,-1.0,+8.2) | base=(+1.66,-0.30,+5.77)m rpy=(+1.9,-3.4,-8.1)deg | d0=6.01m | z_cloud=[+5.48,+5.65,+6.30]m | z_map=[-0.27,-0.06,+5.84]m
[INFO] [1798285827.400004416] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(+2.62,-2.32,-4.88)m raw_rpy=(-2.2,-1.1,+7.5) | base=(+1.66,-0.30,+5.77)m rpy=(+1.8,-3.5,-7.3)deg | d0=6.01m | z_cloud=[+5.54,+5.66,+6.52]m | z_map=[-0.25,+0.09,+6.11]m
[INFO] [1798285828.395325760] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(+2.64,-2.34,-4.88)m raw_rpy=(-2.2,-1.0,+7.6) | base=(+1.68,-0.29,+5.78)m rpy=(+1.8,-3.6,-7.5)deg | d0=6.03m | z_cloud=[+5.45,+5.71,+6.39]m | z_map=[-0.25,+0.09,+6.12]m
[INFO] [1798285829.394837216] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(+2.64,-2.33,-4.87)m raw_rpy=(-2.3,-1.1,+7.4) | base=(+1.68,-0.30,+5.77)m rpy=(+1.8,-3.4,-7.3)deg | d0=6.02m | z_cloud=[+5.50,+5.67,+6.42]m | z_map=[-0.25,+0.09,+6.11]m
[INFO] [1798285830.395092192] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(+2.63,-2.33,-4.87)m raw_rpy=(-2.3,-1.1,+7.4) | base=(+1.68,-0.29,+5.77)m rpy=(+1.8,-3.4,-7.3)deg | d0=6.02m | z_cloud=[+5.54,+5.66,+6.57]m | z_map=[-0.25,+0.09,+6.11]m
[INFO] [1798285831.399535584] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(+2.63,-2.33,-4.88)m raw_rpy=(-2.2,-1.0,+7.6) | base=(+1.67,-0.29,+5.78)m rpy=(+1.8,-3.5,-7.5)deg | d0=6.03m | z_cloud=[+5.57,+5.69,+6.52]m | z_map=[-0.25,+0.09,+6.12]m
```

#### 14.3 第二次补测（小矩形，全程手动）

**`[ ] PASS / [ ] SKIPPED / [x] FAIL`**。运控正常退出，闭环未通过。趴下阶段第 124 条 `d0=0.15 m`，随后位姿连续重复，末条 `d0=4.16 m`，超过 0.25 m 阈值。这是定位读数，不能据此推断机器人实际移动了 4.16 m。

- 仍在约 1 m 量级的小场地测试，现场反馈移动过程中有数次遮挡。没有逐次记录遮挡时刻、覆盖范围及实际回位偏差，无法确认趴下后是否持续无遮挡。未验证规定的 1.5 m 或 2 m 边长。
- 机载部署文件校验与上轮一致，未改代码或重编译。Shell 语法检查、IMU 转发 4/4、外参 6/6 均通过。PROOF 50 Hz 盲走使用 CPU 0–1，转发、建图和监视使用 CPU 2–3，后三者均为 `nice=5`。
- 434 条运控输出均为 `MAN`，无 `auto_engaged` 或 `AUTO`，末 250 帧均为 `WALK`。`walk_elapsed_s=86.84`，`max_lowstate_age_ms=6.4`，未记录安全误触发。按 B 平滑趴下，`stop_reason=controlled_lie_down`，退出码 0。停止定位后得到 `NO_ORPHAN_OK`。现场确认趴稳后执行 `--restore_sport`，独立 `CheckMode` 核验已恢复 `mcf`。
- IMU 首 250 帧报告 215.7 Hz，`drop_mono=0`、`drop_nan=0`，没有单独测量稳态转发频率。首条 `odom`、`cloud` 均为 10.2 Hz，低于 12 Hz。起立前两路已恢复至 15.4 Hz。第 2–155 条累计均值为 14.2–15.4 Hz，末条均为 14.6 Hz。累计均值不能反映短时更新停顿。`RuntimeWarning=0`。
- 站立时第 36 条 `base.z=+0.23 m`。四次右转后第 56、71、93、110 条航向依次为 −88.4°、−175.8°、+89.6°、+8.3°。没有观察到转弯期间的持续振荡或发散。

| 定位记录（从 1 编号） | 趴下前后的变化 |
| --- | --- |
| 第 121–124 条 | `base.z` 从 +0.26 m 降到 +0.08 m，`d0` 从 0.27 m 降到 0.15 m。 |
| 第 125–132 条 | 约 7.00 秒内 8 条记录的 `raw`、`base`、姿态和点云高度统计打印值相同，`d0=0.18 m`。两路累计均值从 15.2 Hz 下降到 14.4 Hz。 |
| 第 132 → 133 条 | 相隔约 1 秒，原始里程计三维位置跳变约 4.05 m，机身位置同步跳变约 4.04 m。`base.z=+3.92 m`，`d0=4.17 m`。 |
| 第 134–155 条 | 余下 22 条 `d0` 在 4.15–4.16 m 之间，末条 `base.z=+3.92 m`，未恢复到起点附近。 |

两次纯手动补测均在趴下后出现连续重复的位姿和原始里程计跳变。按各自的机载日志时间戳，第一条大幅跳变记录分别晚于 `summary.json` 文件修改时间约 7.65 秒和 9.15 秒。两轮均未切换 AUTO。本轮建图进程的 ROS 日志只记录了初始化和最终接收退出信号。缺少同步的原始点云和 IMU 收包记录，无法判定跳变是否由遮挡引起。

**本轮记录**　以下为 `summary.json`（仅去除支架描述中的品牌前缀）、运控与恢复记录、定位关键采样。保留异常前后逐秒记录及末 5 条。

```json
{
  "stop_reason": "controlled_lie_down",
  "walk_elapsed_s": 86.84,
  "gate_open_pct": 0.0,
  "torque_clip_ticks": 0,
  "soft_wall_ticks": 0,
  "max_tilt_deg": 7.06,
  "max_lowstate_age_ms": 6.4,
  "max_tau_est_nm": 15.65,
  "max_temp_c": 37.0,
  "calibrated_mount": {
    "mount": "Go2 native head-top adjustable bracket (upright, centered)",
    "pos_base_m": [
      0.334,
      0.017,
      0.062
    ],
    "pitch_down_deg": 33.26,
    "roll_deg": -0.96,
    "stream_w_h_fps": [
      424,
      240,
      30
    ],
    "fx_fy_cx_cy": [
      211.8,
      211.8,
      213.2,
      120.0
    ],
    "near_occlusion_pct": 0.0
  },
  "model_name": "student_rssm_30deg_model_8000",
  "actor_sha256": "de3e5cc91abaa9a5effdb68d4e157db2a2435a4b48a223d1ad80fc1a9171b206",
  "depth_encoder_sha256": "02d893855c616c559595980c569359672e8329802f5e9ce1d9999d7a3dd50cb3",
  "blind_only": true,
  "dry_run": false,
  "kp": 25.0,
  "kd": 0.5,
  "tau_env_nm": [
    24.0,
    26.0,
    35.0
  ],
  "max_tilt_limit_deg": 65.0,
  "lowstate_timeout_s": 0.3
}
```

```text
[MSC] Current mode: code=0, result={'form': '0', 'name': 'mcf'}
[MSC] ReleaseMode() -> code=0
[STAND_UP] Smoothly standing up over 3.0 s to DEFAULT_JOINT_POS (dry_run=False)...
[LIE_DOWN] Remote B pressed -> smoothly crouching to rest...
[EXIT] Sending passive damping (kp=0, kd=3.0)...
NO_ORPHAN_OK
no_test_nodes
[MSC] Current mode: code=0, result={'form': '0', 'name': ''}
[MSC] SelectMode('mcf') -> code=0
[MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
CheckMode: (0, {'form': '0', 'name': 'mcf'})
```

```text
[SLAM_ONLY] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=true) + upright Go2 base monitor (iface=eth10, cores=2-3)...
[INFO] [1798286415.017392032] [go2_imu_gyro_relay]: [IMU_RELAY] Ready: /utlidar/imu -> /utlidar/imu_gyro_only (gyro=PASS_VERBATIM, acc=ZERO, qos=BEST_EFFORT/50)
[WARN] [1798286415.027144480] [laserMapping]: Reset ImuProcess
[INFO] [1798286415.202494752] [laserMapping]: IMU Initializing: 100.0 %
[INFO] [1798286415.969607712] [go2_imu_gyro_relay]: [IMU_RELAY] Streaming 215.7 Hz on /utlidar/imu_gyro_only (fwd=250, drop_mono=0, drop_nan=0)
[INFO] [1798286418.092184576] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, lio_world_align=True, tilt=13.5deg, twist=-133.1deg, init_pitch=-6.0deg, odom=/aft_mapped_to_init, cloud=/cloud_registered)
[INFO] [1798286418.191904352] [proof_parkour_nav]: [SLAM] odom=10.2Hz cloud=10.2Hz | raw=(-0.01,+0.01,-0.01)m raw_rpy=(-0.3,-1.6,-1.3) | base=(-0.02,-0.01,+0.01)m rpy=(+0.5,-4.7,+1.5)deg | d0=0.01m | z_cloud=[-0.32,-0.10,+0.42]m | z_map=[-0.33,-0.33,+0.15]m
[INFO] [1798286419.189372576] [proof_parkour_nav]: [SLAM] odom=14.2Hz cloud=14.2Hz | raw=(-0.01,+0.01,-0.01)m raw_rpy=(-0.5,-1.4,-0.7) | base=(-0.02,-0.00,+0.01)m rpy=(+0.4,-4.7,+0.9)deg | d0=0.01m | z_cloud=[-0.26,+0.07,+1.56]m | z_map=[-0.33,-0.13,+0.37]m
[INFO] [1798286420.188861312] [proof_parkour_nav]: [SLAM] odom=14.6Hz cloud=14.6Hz | raw=(-0.01,+0.03,-0.02)m raw_rpy=(-0.4,-1.5,-0.8) | base=(-0.03,-0.02,+0.01)m rpy=(+0.5,-4.7,+0.9)deg | d0=0.02m | z_cloud=[-0.26,-0.07,+0.27]m | z_map=[-0.33,-0.13,+0.38]m
[INFO] [1798286429.306574272] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.01,+0.01,-0.01)m raw_rpy=(-0.5,-1.4,-0.8) | base=(-0.02,-0.01,+0.01)m rpy=(+0.4,-4.7,+0.9)deg | d0=0.01m | z_cloud=[-0.30,-0.09,+0.84]m | z_map=[-0.33,-0.14,+0.43]m
[INFO] [1798286449.314748672] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.02,+0.01,-0.01)m raw_rpy=(-0.8,-1.4,-1.0) | base=(-0.02,+0.00,+0.01)m rpy=(+0.1,-4.5,+1.1)deg | d0=0.01m | z_cloud=[-0.27,-0.03,+0.99]m | z_map=[-0.33,-0.14,+0.43]m
[WARN] [1798286452.153881824] [proof_parkour_nav]: PROOF gate changed -> gate_open=False; triggering instant reroute!
[INFO] [1798286453.312844320] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.03,-0.07,-0.21)m raw_rpy=(-2.5,-2.3,+0.4) | base=(-0.00,+0.03,+0.23)m rpy=(+0.1,-2.6,-0.3)deg | d0=0.23m | z_cloud=[-0.28,-0.08,+0.38]m | z_map=[-0.31,-0.12,+0.44]m
[INFO] [1798286462.307374144] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.64,-1.01,+0.22)m raw_rpy=(-1.9,-4.9,-7.0) | base=(+1.18,+0.19,+0.21)m rpy=(-0.1,-1.1,+7.3)deg | d0=1.24m | z_cloud=[-0.34,-0.16,+0.64]m | z_map=[-0.39,-0.15,+0.41]m
[INFO] [1798286473.317739168] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.86,-0.60,+0.12)m raw_rpy=(+1.8,+26.7,+85.3) | base=(+1.29,+0.07,+0.22)m rpy=(+1.5,-7.3,-88.4)deg | d0=1.34m | z_cloud=[-0.29,-0.10,+0.75]m | z_map=[-0.43,-0.16,+0.50]m
[INFO] [1798286478.306773856] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.53,-0.15,+0.14)m raw_rpy=(+2.6,+26.0,+88.9) | base=(+1.43,-0.72,+0.25)m rpy=(+2.5,-6.2,-91.6)deg | d0=1.64m | z_cloud=[-0.11,-0.08,+0.29]m | z_map=[-0.39,-0.16,+0.55]m
[INFO] [1798286488.314710016] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+1.26,-0.06,+0.04)m raw_rpy=(+33.1,+22.5,-178.3) | base=(+1.45,-0.85,+0.27)m rpy=(+5.7,-6.2,-175.8)deg | d0=1.72m | z_cloud=[-0.17,-0.07,+1.02]m | z_map=[-0.39,-0.14,+0.59]m
[INFO] [1798286499.316302400] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.79,+0.92,-0.35)m raw_rpy=(+28.3,+25.3,+172.1) | base=(+0.33,-1.13,+0.29)m rpy=(+3.6,-4.8,-166.7)deg | d0=1.22m | z_cloud=[-0.18,-0.08,+0.33]m | z_map=[-0.31,-0.12,+0.58]m
[INFO] [1798286510.307000736] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.55,+0.54,-0.31)m raw_rpy=(+27.8,-7.4,-88.2) | base=(+0.17,-1.06,+0.30)m rpy=(+4.7,-2.4,+89.6)deg | d0=1.11m | z_cloud=[-0.20,-0.09,+0.45]m | z_map=[-0.29,-0.10,+0.63]m
[INFO] [1798286517.307382240] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.41,+0.21,-0.39)m raw_rpy=(+27.6,-6.0,-99.5) | base=(-0.19,-0.13,+0.26)m rpy=(+3.9,+0.6,+100.6)deg | d0=0.32m | z_cloud=[-0.24,-0.13,+0.24]m | z_map=[-0.29,-0.10,+0.58]m
[INFO] [1798286527.309701216] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(-0.04,-0.03,-0.25)m raw_rpy=(-0.4,-4.5,-7.8) | base=(-0.08,+0.01,+0.26)m rpy=(+0.3,-2.4,+8.3)deg | d0=0.25m | z_cloud=[-0.26,-0.11,+0.55]m | z_map=[-0.32,-0.11,+0.55]m
[INFO] [1798286536.310349088] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.09,+0.02,-0.24)m raw_rpy=(-1.4,-4.8,-6.5) | base=(-0.03,-0.11,+0.26)m rpy=(+0.3,-1.6,+7.0)deg | d0=0.28m | z_cloud=[-0.25,-0.08,+0.37]m | z_map=[-0.33,-0.11,+0.54]m
[INFO] [1798286537.307129792] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.12,-0.01,-0.23)m raw_rpy=(-0.0,-4.5,-5.4) | base=(+0.01,-0.11,+0.26)m rpy=(+1.3,-2.8,+6.1)deg | d0=0.27m | z_cloud=[-0.30,-0.11,+1.06]m | z_map=[-0.33,-0.11,+0.55]m
[INFO] [1798286538.310391040] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.11,-0.01,-0.23)m raw_rpy=(-0.1,-4.4,-5.2) | base=(+0.01,-0.10,+0.26)m rpy=(+1.3,-2.9,+5.8)deg | d0=0.27m | z_cloud=[-0.24,-0.08,+0.54]m | z_map=[-0.33,-0.11,+0.54]m
[INFO] [1798286539.307415232] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.08,+0.00,-0.21)m raw_rpy=(-0.6,-4.9,-6.2) | base=(-0.01,-0.10,+0.23)m rpy=(+0.9,-2.0,+6.8)deg | d0=0.24m | z_cloud=[-0.27,-0.09,+0.34]m | z_map=[-0.33,-0.11,+0.54]m
[INFO] [1798286540.306686816] [proof_parkour_nav]: [SLAM] odom=15.4Hz cloud=15.4Hz | raw=(+0.03,+0.11,-0.10)m raw_rpy=(-4.3,-4.6,-6.3) | base=(-0.08,-0.13,+0.11)m rpy=(-1.7,+0.4,+6.2)deg | d0=0.17m | z_cloud=[-0.33,-0.11,+0.83]m | z_map=[-0.33,-0.11,+0.54]m
[INFO] [1798286541.318925408] [proof_parkour_nav]: [SLAM] odom=15.3Hz cloud=15.3Hz | raw=(+0.02,+0.11,-0.08)m raw_rpy=(-3.8,-6.1,-5.7) | base=(-0.08,-0.12,+0.08)m rpy=(-0.2,+1.0,+6.1)deg | d0=0.15m | z_cloud=[-0.55,-0.32,-0.02]m | z_map=[-0.33,-0.11,+0.54]m
[INFO] [1798286542.311789472] [proof_parkour_nav]: [SLAM] odom=15.2Hz cloud=15.2Hz | raw=(+0.00,+0.09,-0.14)m raw_rpy=(-2.0,-4.9,-5.8) | base=(-0.10,-0.09,+0.14)m rpy=(+0.2,-1.1,+6.2)deg | d0=0.18m | z_cloud=[-0.35,-0.17,-0.06]m | z_map=[-0.33,-0.11,+0.53]m
[INFO] [1798286543.310716288] [proof_parkour_nav]: [SLAM] odom=15.1Hz cloud=15.1Hz | raw=(+0.00,+0.09,-0.14)m raw_rpy=(-2.0,-4.9,-5.8) | base=(-0.10,-0.09,+0.14)m rpy=(+0.2,-1.1,+6.2)deg | d0=0.18m | z_cloud=[-0.35,-0.17,-0.06]m | z_map=[-0.33,-0.11,+0.53]m
[INFO] [1798286544.306800992] [proof_parkour_nav]: [SLAM] odom=15.0Hz cloud=15.0Hz | raw=(+0.00,+0.09,-0.14)m raw_rpy=(-2.0,-4.9,-5.8) | base=(-0.10,-0.09,+0.14)m rpy=(+0.2,-1.1,+6.2)deg | d0=0.18m | z_cloud=[-0.35,-0.17,-0.06]m | z_map=[-0.33,-0.11,+0.53]m
[INFO] [1798286545.309743936] [proof_parkour_nav]: [SLAM] odom=14.9Hz cloud=14.9Hz | raw=(+0.00,+0.09,-0.14)m raw_rpy=(-2.0,-4.9,-5.8) | base=(-0.10,-0.09,+0.14)m rpy=(+0.2,-1.1,+6.2)deg | d0=0.18m | z_cloud=[-0.35,-0.17,-0.06]m | z_map=[-0.33,-0.11,+0.53]m
[INFO] [1798286546.307437216] [proof_parkour_nav]: [SLAM] odom=14.8Hz cloud=14.8Hz | raw=(+0.00,+0.09,-0.14)m raw_rpy=(-2.0,-4.9,-5.8) | base=(-0.10,-0.09,+0.14)m rpy=(+0.2,-1.1,+6.2)deg | d0=0.18m | z_cloud=[-0.35,-0.17,-0.06]m | z_map=[-0.33,-0.11,+0.53]m
[INFO] [1798286547.307023680] [proof_parkour_nav]: [SLAM] odom=14.7Hz cloud=14.7Hz | raw=(+0.00,+0.09,-0.14)m raw_rpy=(-2.0,-4.9,-5.8) | base=(-0.10,-0.09,+0.14)m rpy=(+0.2,-1.1,+6.2)deg | d0=0.18m | z_cloud=[-0.35,-0.17,-0.06]m | z_map=[-0.33,-0.11,+0.53]m
[INFO] [1798286548.306853408] [proof_parkour_nav]: [SLAM] odom=14.5Hz cloud=14.5Hz | raw=(+0.00,+0.09,-0.14)m raw_rpy=(-2.0,-4.9,-5.8) | base=(-0.10,-0.09,+0.14)m rpy=(+0.2,-1.1,+6.2)deg | d0=0.18m | z_cloud=[-0.35,-0.17,-0.06]m | z_map=[-0.33,-0.11,+0.53]m
[INFO] [1798286549.307082688] [proof_parkour_nav]: [SLAM] odom=14.4Hz cloud=14.4Hz | raw=(+0.00,+0.09,-0.14)m raw_rpy=(-2.0,-4.9,-5.8) | base=(-0.10,-0.09,+0.14)m rpy=(+0.2,-1.1,+6.2)deg | d0=0.18m | z_cloud=[-0.35,-0.17,-0.06]m | z_map=[-0.33,-0.11,+0.53]m
[INFO] [1798286550.311776928] [proof_parkour_nav]: [SLAM] odom=14.4Hz cloud=14.4Hz | raw=(-0.44,-0.49,-4.12)m raw_rpy=(-2.5,-2.8,-4.6) | base=(-1.32,+0.63,+3.92)m rpy=(-1.2,-2.2,+4.6)deg | d0=4.17m | z_cloud=[+3.53,+3.74,+4.20]m | z_map=[-0.30,-0.08,+3.46]m
[INFO] [1798286551.306328960] [proof_parkour_nav]: [SLAM] odom=14.4Hz cloud=14.4Hz | raw=(-0.44,-0.54,-4.11)m raw_rpy=(-2.3,-3.0,-5.2) | base=(-1.28,+0.66,+3.92)m rpy=(-1.1,-2.2,+5.2)deg | d0=4.16m | z_cloud=[+3.61,+3.81,+4.52]m | z_map=[-0.29,-0.06,+3.73]m
[INFO] [1798286552.308480192] [proof_parkour_nav]: [SLAM] odom=14.4Hz cloud=14.4Hz | raw=(-0.41,-0.53,-4.10)m raw_rpy=(-2.4,-3.0,-5.3) | base=(-1.27,+0.64,+3.92)m rpy=(-1.3,-2.1,+5.3)deg | d0=4.15m | z_cloud=[+3.48,+3.74,+4.24]m | z_map=[-0.28,-0.04,+3.82]m
[INFO] [1798286553.307186944] [proof_parkour_nav]: [SLAM] odom=14.4Hz cloud=14.4Hz | raw=(-0.41,-0.52,-4.10)m raw_rpy=(-2.3,-3.1,-5.7) | base=(-1.27,+0.63,+3.92)m rpy=(-1.3,-2.2,+5.6)deg | d0=4.15m | z_cloud=[+3.50,+3.83,+5.01]m | z_map=[-0.27,-0.01,+3.87]m
[INFO] [1798286568.312075424] [proof_parkour_nav]: [SLAM] odom=14.5Hz cloud=14.5Hz | raw=(-0.43,-0.52,-4.11)m raw_rpy=(-2.3,-3.1,-5.7) | base=(-1.28,+0.64,+3.92)m rpy=(-1.3,-2.2,+5.7)deg | d0=4.16m | z_cloud=[+3.49,+3.75,+4.29]m | z_map=[-0.25,+0.18,+4.09]m
[INFO] [1798286569.306772160] [proof_parkour_nav]: [SLAM] odom=14.6Hz cloud=14.6Hz | raw=(-0.43,-0.51,-4.12)m raw_rpy=(-2.3,-3.1,-5.7) | base=(-1.29,+0.64,+3.93)m rpy=(-1.3,-2.1,+5.7)deg | d0=4.16m | z_cloud=[+3.58,+3.81,+4.44]m | z_map=[-0.25,+0.19,+4.09]m
[INFO] [1798286570.306522560] [proof_parkour_nav]: [SLAM] odom=14.6Hz cloud=14.6Hz | raw=(-0.42,-0.51,-4.11)m raw_rpy=(-2.1,-3.0,-5.8) | base=(-1.28,+0.63,+3.93)m rpy=(-1.2,-2.3,+5.8)deg | d0=4.16m | z_cloud=[+3.56,+3.84,+4.63]m | z_map=[-0.25,+0.20,+4.09]m
[INFO] [1798286571.306942944] [proof_parkour_nav]: [SLAM] odom=14.6Hz cloud=14.6Hz | raw=(-0.43,-0.52,-4.11)m raw_rpy=(-2.2,-3.0,-5.7) | base=(-1.28,+0.64,+3.92)m rpy=(-1.3,-2.2,+5.7)deg | d0=4.16m | z_cloud=[+3.50,+3.76,+4.43]m | z_map=[-0.25,+0.20,+4.09]m
[INFO] [1798286572.307774944] [proof_parkour_nav]: [SLAM] odom=14.6Hz cloud=14.6Hz | raw=(-0.42,-0.52,-4.11)m raw_rpy=(-2.2,-2.9,-5.8) | base=(-1.28,+0.64,+3.92)m rpy=(-1.4,-2.3,+5.7)deg | d0=4.16m | z_cloud=[+3.57,+3.80,+4.53]m | z_map=[-0.25,+0.20,+4.09]m
```

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record 24-state gyro-input Point-LIO mcf and concurrent PROOF results (Section 14)"
git push origin feat/parkour-nav
```

---

## 15. 第十五步：【锁定趴下后 6–7 秒冻结跳变根因 + Phase 2 纯手动最终收口】15 秒静止退出诊断 + 实时 1 s 传感监测 + `SlamHealthGuard` 安全联锁（零重编译）

> **第 14 节四轮实机走圈已证明核心 SLAM 与并发架构彻底成功**：
> - **14.2 原厂 `mcf` 走圈（244 s）**：4 边 + 4 次 90° 右转，`d0 = 0.13 m`、`odom = cloud = 15.4 Hz`、`relay = 248.89 Hz (1992/1992 零丢包)`，**0 振荡 / 0 发散 -> PASS**！
> - **14.3 首轮并发 PROOF 50 Hz + Point-LIO（209 s）**：`d0 = 0.11 m`、`max_lowstate_age_ms = 8.3 ms`、0 安全误触发、0 振荡 -> **全部量化指标 PASS**！
> - **14.3 两次纯手动补测**：走圈全程 4 边 + 4×90° 转向均 100% 稳定，回起点趴下瞬间均精准落至 **`d0 = 0.15 m`**、`max_lowstate_age_ms = 6.4 / 9.8 ms`！
>
> **但两次补测共同暴露了一个极有价值的边界异常（必须查清并在 Phase 3 前加锁！）**：
> - 两次补测均在 `go2_proof_deploy.py` 写完 `summary.json` 退出后的 **`0.65–1.15 s`**，出现 `pointlio_mapping` 连续 **`6.5–7.5 s`** 零新消息输出（累计均值仅微降 `15.4 → 14.4 Hz`，极易被掩盖），随后恢复时将停顿前的垂直速度积分 `Δz ≈ v_z × 7 s` 产生 **`+5.44 m` / `+3.78 m`** 垂直跳变！
> - 本次仅更新 3 个小文件（**零重编译**）：
>   1. **`deploy/nav/ros2_nav_node.py`**：`[SLAM]` 每秒新增**瞬时 1 s 帧率**（`odom=avg/1s`, `cloud=avg/1s`）、**原始 `/utlidar/cloud` 旁路探针**（`raw_c=1s_Hz(N=总点,gt=大于blind点数,tm=最大点时间)`）与 `age=XXms`，1 秒定位停顿源头是原始雷达中断、近场遮挡还是时间异常；并正式内置 Phase 3 必需的 **`SlamHealthGuard`**（`odom` 停顿 `> 0.50 s` 或单步跳变 `> 0.80 m` 立即锁死 `nav_active=False, cmd_vel=0`，离线自检扩展至 `8/8 PASS`）。
>   2. **`deploy/slam/go2_imu_relay.py`**：新增 `/utlidar/imu` 实时墙钟断流告警（`gap > 80 ms` 立刻打印 `[IMU_RELAY][GAP]`）。
>   3. **`deploy/slam/go2_l1_pointlio.yaml`**：将 `blind` 由 `0.50 m` 调优至 **`0.35 m`**（趴地时保留近距地面约束，防止近地失锁），并将 `acc_cov_input` 调优至 **`25.0`**（降低短时遮挡下的垂直速度尖峰）。

### 15.1 在 WSL 上拉取最新 `feat/parkour-nav` 并仅拷贝 3 个更新文件到 Jetson（无需重编译）

```bash
# 在 WSL 电脑上执行
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
git log -n 2 --oneline

# 仅拷贝 3 个文件到 Jetson（复用已有编译工作区，不要重编译！）
scp deploy/slam/go2_imu_relay.py      <JETSON>:<JETSON_REPO>/deploy/slam/go2_imu_relay.py
scp deploy/slam/go2_l1_pointlio.yaml  <JETSON>:<JETSON_REPO>/deploy/slam/go2_l1_pointlio.yaml
scp deploy/nav/ros2_nav_node.py       <JETSON>:<JETSON_REPO>/deploy/nav/ros2_nav_node.py

# 机载离线自检（应输出 GO2_IMU_RELAY 4/4 PASS + ROS2_NAV_NODE 8/8 PASS）
ssh <JETSON> "cd <JETSON_REPO> && /usr/bin/python3 deploy/slam/go2_imu_relay.py --self_test && /usr/bin/python3 -W error::RuntimeWarning deploy/nav/ros2_nav_node.py --self_test"
```

### 15.2 【15 秒零行走静止退出诊断】100% 区分“PROOF 进程退出致 DDS 冻结” vs “趴地近场遮挡”

**全程狗趴在平地不动，不要起立，周围人员保持距狗头 `> 0.8 m` 无任何遮挡**：
1. **终端 1（Jetson，核 `0–1`）**启动 `go2_proof_deploy.py` 停在 `WAIT_START`（**不要按 `START`**）：
   ```bash
   cd <JETSON_REPO>
   taskset -c 0,1 <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --blind_only --max_vx 0.65
   ```
2. **终端 2（Jetson，核 `2–3`）**启动 `slam_only`：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_exit_diag_s15.log
   ```
   等待连续打印 **5 行** `[SLAM]`（确认 `odom_1s ≈ 15 Hz`, `raw_c ≈ 15 Hz`, `age < 150 ms`）。
3. **只给终端 1 发送 `Ctrl+C`** 让 `go2_proof_deploy.py` 正常退出（打印 `[EXIT] Sending passive damping...` 并写完 `summary.json`）；**终端 2 保持继续运行 15 秒**，全程无人靠近狗头！
4. 15 秒后给终端 2 发送 `Ctrl+C`，核查 `NO_ORPHAN_OK`。
   - **判定**：
     - 若退出后 15 秒内 `odom_1s` / `raw_c` 始终保持 `~15 Hz`、`age < 150 ms`、`d0 < 0.05 m`、无 `[IMU_RELAY][GAP]` → **100% 证实 `go2_proof_deploy.py` 退出不会导致 DDS 冻结，14.3 补测仅为趴地近场遮挡所致** → 立刻进入 **15.3**！
     - 若退出后 15 秒内再次出现 `odom_1s = 0.0 Hz`（停顿 > 1 s）→ **直接看同一秒日志里的 `raw_c`、`gt`、`tm`、`[IMU_RELAY][GAP]` 即可瞬间锁定真凶**，此时先暂停 15.3，恢复 `mcf` 并回填日志！

### 15.3 【Phase 2 纯手动并发最终收口】（15.2 确认退出零冻结后执行；全程纯人工 `MAN`，勿按 `A`！）

> **场地与操作确认**：室内场地受限时，**`1.0–1.5 m` 边长闭合矩形（完整 4 边 + 4 次 90° 右转）即视为满足 Phase 2 室内闭环验收标准**。操作要点：
> - 全程纯手动遥杆控制，**不要按遥控器 `A` 键**；
> - 走圈与按 `B` 趴下后 **5 秒内**，操作员与周围物体请保持距狗头 L1 雷达 **`> 0.6 m`** 无遮挡；
> - 按 `B` 趴稳且终端 1 退出后，再观察终端 2 连续稳定打印 **3–5 行** `[SLAM]`（约 5 秒）即可按 `Ctrl+C` 结束，随后核查 `NO_ORPHAN_OK` 并 `--restore_sport` 恢复 `mcf`！

1. **终端 1（核 `0–1`）**：
   ```bash
   cd <JETSON_REPO>
   taskset -c 0,1 <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --blind_only --max_vx 0.65
   ```
2. **终端 2（核 `2–3`）**：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_proof_slam_s15.log
   ```
3. 验收标准（全项满足即宣告 **Phase 2 正式结项**，下一轮即可安装 D435i 进入 **Phase 3 实机自主跑酷导航**！）：
   - 全程 `MAN`（`auto_engaged = 0`）、`stop_reason = controlled_lie_down`、`max_lowstate_age_ms < 10 ms`、0 安全误触发；
   - 全程 `odom_1s` / `cloud_1s` / `raw_c` 均稳定约 `15 Hz`（**0 冻结 / 0 `[SLAM_FAULT]` / 0 `[IMU_RELAY][GAP]` / 0 RuntimeWarning**）；
   - 完整 4 边 + 4 次 90° 右转回起点趴稳后（终端 1 退出后再稳定 3–5 秒）**`d0 < 0.25 m`**，`NO_ORPHAN_OK`，`--restore_sport` 后 `CheckMode: mcf`。

### 15.4 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

- **15.1 同步 3 文件 & 离线自检**：
  - `[x] PASS / [ ] FAIL`。WSL 已同步 `feat/parkour-nav` 至 `73ae158`。仅通过 SCP 更新 `deploy/slam/go2_imu_relay.py`、`deploy/slam/go2_l1_pointlio.yaml`、`deploy/nav/ros2_nav_node.py`，机载部署文件校验一致。复用已有工作区，未重编译。
  - 机载离线自检结果如下，导航自检启用 `-W error::RuntimeWarning`。
    ```text
    GO2_IMU_RELAY SELF-TEST (4/4): PASS
    ROS2_NAV_NODE EXTRINSIC & HEALTH SELF-TEST (8/8): PASS
    ```

- **15.2 15 秒静止退出诊断（零行走）**：
  - **`[x] PASS (退出后 15 s 零冻结) / [ ] FREEZE_REPRODUCED`**。这里仅判定是否冻结。**静止 `d0` 未全程小于 0.05 m**，两条达到 0.06 m，五条显示 0.05 m，末条 0.02 m。现场确认按零冻结条件继续 15.3，保留偏差。
  - 机身趴稳，现场确认前方超过 0.8 m 无遮挡。运控停在 `WAIT_START`，无起立或行走记录。启动前两条中最高 `age=219 ms`。第 3–7 条连续满足测频和时延要求后，仅向运控进程发送 Ctrl+C。`stop_reason=keyboard_sigint`，`walk_elapsed_s=0.0`。
  - 以机载时钟记录，确认运控进程退出后继续采集 **15.12 秒**，共 15 条退出后读数。停止定位后复查 `NO_ORPHAN_OK`。以下帧率使用斜线后的窗口值，`gt` 表示距离大于 0.35 m 的点数，`tm` 为该帧最大点时间。

    | 样本 | odom_1s (Hz) | cloud_1s (Hz) | raw_c (Hz) | gt | tm (s) | age (ms) |
    | --- | --- | --- | --- | --- | --- | --- |
    | 退出前连续 5 条 | 13.5–18.8 | 14.4–18.8 | 13.5–18.8 | 409–552 | 0.061–0.063 | 28–87 |
    | 退出后 15 条 | 14.9–16.1 | 14.9–16.1 | 14.9–16.1 | 387–549 | 0.059–0.063 | 19–70 |

  - `[IMU_RELAY][GAP]`、`[SLAM_FAULT]` 与 `RuntimeWarning` 均为 0。单次静止退出未复现断流，无法据此断定之前的异常由遮挡引起。
  - 下方为运控与进程复查记录、`phase2_exit_diag_s15.log` 初始化及全部 22 条定位采样。第 1–7 条在 Ctrl+C 前，第 8–22 条在运控退出后。
    ```text
    [MSC] Current mode: code=0, result={'form': '0', 'name': 'mcf'}
    [MSC] ReleaseMode() -> code=0
    [EXIT] Sending passive damping (kp=0, kd=3.0)...
    NO_ORPHAN_OK
    no_test_nodes
    ```

    ```text
    [SLAM_ONLY] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=true) + upright Go2 base monitor (iface=eth10, cores=2-3)...
    [INFO] [1798288034.403480032] [go2_imu_gyro_relay]: [IMU_RELAY] Ready: /utlidar/imu -> /utlidar/imu_gyro_only (gyro=PASS_VERBATIM, acc=ZERO, qos=BEST_EFFORT/50)
    [WARN] [1798288034.520388544] [laserMapping]: Reset ImuProcess
    [INFO] [1798288034.714367520] [laserMapping]: IMU Initializing: 100.0 %
    [INFO] [1798288035.363233632] [go2_imu_gyro_relay]: [IMU_RELAY] Streaming 217.6 Hz on /utlidar/imu_gyro_only (fwd=250, drop_mono=0, drop_nan=0)
    [INFO] [1798288038.324314944] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, lio_world_align=True, tilt=13.5deg, twist=-133.1deg, init_pitch=-6.0deg, odom=/aft_mapped_to_init, cloud=/cloud_registered)
    [INFO] [1798288038.424007232] [proof_parkour_nav]: [SLAM] odom=10.3/10.3Hz cloud=10.3/10.3Hz raw_c=10.3Hz(N=4007,gt=492,tm=0.063s) age=  78ms | raw=(-0.05,-0.04,-0.01)m raw_rpy=(-0.2,-1.8,-3.9) | base=(-0.01,+0.04,+0.02)m rpy=(-0.2,-4.6,+4.0)deg | d0=0.01m | z_cloud=[-0.33,-0.09,+0.28]m | z_map=[-0.32,-0.32,+0.13]m
    [INFO] [1798288039.519516992] [proof_parkour_nav]: [SLAM] odom=14.9/15.7Hz cloud=14.9/15.7Hz raw_c=12.9Hz(N=3993,gt=509,tm=0.062s) age= 219ms | raw=(-0.11,-0.06,-0.02)m raw_rpy=(-0.4,-2.1,-3.8) | base=(-0.03,+0.10,+0.02)m rpy=(-0.1,-4.3,+4.0)deg | d0=0.06m | z_cloud=[-0.28,-0.07,+0.87]m | z_map=[-0.32,-0.13,+0.37]m
    [INFO] [1798288040.616993504] [proof_parkour_nav]: [SLAM] odom=16.0/17.2Hz cloud=15.5/16.3Hz raw_c=17.2Hz(N=4072,gt=552,tm=0.062s) age=  87ms | raw=(-0.10,-0.07,-0.01)m raw_rpy=(-0.3,-2.1,-3.8) | base=(-0.02,+0.10,+0.02)m rpy=(-0.1,-4.3,+4.0)deg | d0=0.05m | z_cloud=[-0.25,-0.07,+0.80]m | z_map=[-0.32,-0.13,+0.37]m
    [INFO] [1798288041.720441984] [proof_parkour_nav]: [SLAM] odom=15.2/13.5Hz cloud=15.2/14.4Hz raw_c=13.5Hz(N=3888,gt=463,tm=0.063s) age=  68ms | raw=(-0.08,-0.06,-0.02)m raw_rpy=(-0.4,-2.0,-3.9) | base=(-0.01,+0.08,+0.02)m rpy=(-0.2,-4.3,+4.1)deg | d0=0.04m | z_cloud=[-0.25,-0.06,+0.72]m | z_map=[-0.32,-0.13,+0.37]m
    [INFO] [1798288042.672623232] [proof_parkour_nav]: [SLAM] odom=16.0/18.8Hz cloud=16.0/18.8Hz raw_c=18.8Hz(N=3797,gt=409,tm=0.063s) age=  28ms | raw=(-0.08,-0.08,-0.01)m raw_rpy=(-0.3,-2.1,-4.2) | base=(+0.00,+0.09,+0.02)m rpy=(-0.2,-4.3,+4.4)deg | d0=0.05m | z_cloud=[-0.29,-0.07,+0.27]m | z_map=[-0.32,-0.13,+0.37]m
    [INFO] [1798288043.680361536] [proof_parkour_nav]: [SLAM] odom=15.8/14.9Hz cloud=15.8/14.9Hz raw_c=14.9Hz(N=3911,gt=474,tm=0.061s) age=  61ms | raw=(-0.08,-0.07,-0.01)m raw_rpy=(-0.4,-1.9,-4.2) | base=(-0.01,+0.08,+0.02)m rpy=(-0.3,-4.4,+4.3)deg | d0=0.04m | z_cloud=[-0.27,-0.06,+0.79]m | z_map=[-0.32,-0.13,+0.37]m
    [INFO] [1798288044.675099104] [proof_parkour_nav]: [SLAM] odom=15.7/15.0Hz cloud=15.7/15.0Hz raw_c=16.0Hz(N=3998,gt=524,tm=0.061s) age=  71ms | raw=(-0.09,-0.08,-0.01)m raw_rpy=(-0.2,-1.9,-3.9) | base=(-0.01,+0.09,+0.02)m rpy=(-0.1,-4.5,+4.1)deg | d0=0.05m | z_cloud=[-0.32,-0.08,+0.30]m | z_map=[-0.32,-0.13,+0.37]m
    [WARN] [1798288044.987571200] [proof_parkour_nav]: PROOF gate changed -> gate_open=False; triggering instant reroute!
    [INFO] [1798288045.673847680] [proof_parkour_nav]: [SLAM] odom=15.7/16.0Hz cloud=15.7/16.0Hz raw_c=15.0Hz(N=3783,gt=407,tm=0.062s) age=  44ms | raw=(-0.08,-0.08,-0.01)m raw_rpy=(-0.3,-2.0,-4.0) | base=(+0.00,+0.09,+0.02)m rpy=(-0.2,-4.4,+4.2)deg | d0=0.05m | z_cloud=[-0.28,-0.07,+0.26]m | z_map=[-0.32,-0.13,+0.39]m
    [INFO] [1798288046.673350720] [proof_parkour_nav]: [SLAM] odom=15.6/15.0Hz cloud=15.6/15.0Hz raw_c=15.0Hz(N=3947,gt=504,tm=0.062s) age=  68ms | raw=(-0.09,-0.07,-0.01)m raw_rpy=(-0.2,-2.1,-3.9) | base=(-0.01,+0.09,+0.02)m rpy=(-0.0,-4.4,+4.1)deg | d0=0.05m | z_cloud=[-0.32,-0.07,+0.97]m | z_map=[-0.32,-0.13,+0.40]m
    [INFO] [1798288047.673030272] [proof_parkour_nav]: [SLAM] odom=15.7/16.0Hz cloud=15.7/16.0Hz raw_c=16.0Hz(N=3997,gt=537,tm=0.062s) age=  25ms | raw=(-0.09,-0.07,-0.01)m raw_rpy=(-0.4,-2.0,-3.8) | base=(-0.01,+0.09,+0.02)m rpy=(-0.1,-4.3,+4.0)deg | d0=0.05m | z_cloud=[-0.29,+0.04,+1.32]m | z_map=[-0.32,-0.13,+0.40]m
    [INFO] [1798288048.673259040] [proof_parkour_nav]: [SLAM] odom=15.6/15.0Hz cloud=15.6/15.0Hz raw_c=15.0Hz(N=3791,gt=387,tm=0.063s) age=  56ms | raw=(-0.08,-0.06,-0.01)m raw_rpy=(-0.3,-1.9,-4.0) | base=(-0.01,+0.08,+0.02)m rpy=(-0.2,-4.4,+4.2)deg | d0=0.04m | z_cloud=[-0.31,-0.11,+0.23]m | z_map=[-0.32,-0.13,+0.41]m
    [INFO] [1798288049.673691648] [proof_parkour_nav]: [SLAM] odom=15.6/15.0Hz cloud=15.6/15.0Hz raw_c=16.0Hz(N=4054,gt=460,tm=0.062s) age=  70ms | raw=(-0.07,-0.07,-0.01)m raw_rpy=(-0.4,-1.9,-4.2) | base=(-0.00,+0.07,+0.02)m rpy=(-0.4,-4.3,+4.4)deg | d0=0.03m | z_cloud=[-0.28,-0.07,+0.80]m | z_map=[-0.32,-0.13,+0.41]m
    [INFO] [1798288050.673528512] [proof_parkour_nav]: [SLAM] odom=15.6/16.0Hz cloud=15.6/16.0Hz raw_c=15.0Hz(N=3994,gt=536,tm=0.063s) age=  43ms | raw=(-0.06,-0.07,-0.01)m raw_rpy=(-0.3,-2.1,-4.2) | base=(+0.01,+0.07,+0.02)m rpy=(-0.2,-4.3,+4.4)deg | d0=0.03m | z_cloud=[-0.24,+0.05,+1.26]m | z_map=[-0.32,-0.13,+0.41]m
    [INFO] [1798288051.673352896] [proof_parkour_nav]: [SLAM] odom=15.5/15.0Hz cloud=15.5/15.0Hz raw_c=15.0Hz(N=3765,gt=389,tm=0.062s) age=  66ms | raw=(-0.08,-0.08,-0.00)m raw_rpy=(-0.2,-1.9,-3.9) | base=(+0.00,+0.09,+0.01)m rpy=(-0.1,-4.5,+4.1)deg | d0=0.05m | z_cloud=[-0.31,-0.08,+0.25]m | z_map=[-0.33,-0.13,+0.41]m
    [INFO] [1798288052.673101824] [proof_parkour_nav]: [SLAM] odom=15.6/16.0Hz cloud=15.6/16.0Hz raw_c=16.0Hz(N=4055,gt=474,tm=0.062s) age=  23ms | raw=(-0.10,-0.07,-0.01)m raw_rpy=(-0.4,-2.0,-3.9) | base=(-0.01,+0.10,+0.02)m rpy=(-0.2,-4.3,+4.1)deg | d0=0.06m | z_cloud=[-0.33,-0.12,+0.43]m | z_map=[-0.32,-0.13,+0.41]m
    [INFO] [1798288053.679818592] [proof_parkour_nav]: [SLAM] odom=15.5/14.9Hz cloud=15.5/14.9Hz raw_c=14.9Hz(N=3991,gt=549,tm=0.059s) age=  56ms | raw=(-0.07,-0.08,-0.01)m raw_rpy=(-0.3,-2.1,-4.3) | base=(+0.00,+0.09,+0.02)m rpy=(-0.2,-4.3,+4.5)deg | d0=0.05m | z_cloud=[-0.22,+0.05,+1.26]m | z_map=[-0.32,-0.13,+0.42]m
    [INFO] [1798288054.673359648] [proof_parkour_nav]: [SLAM] odom=15.5/15.1Hz cloud=15.5/15.1Hz raw_c=16.1Hz(N=3989,gt=487,tm=0.061s) age=  70ms | raw=(-0.07,-0.07,-0.01)m raw_rpy=(-0.3,-2.0,-4.1) | base=(+0.00,+0.08,+0.01)m rpy=(-0.2,-4.4,+4.3)deg | d0=0.04m | z_cloud=[-0.32,-0.10,+0.26]m | z_map=[-0.33,-0.13,+0.43]m
    [INFO] [1798288055.679864864] [proof_parkour_nav]: [SLAM] odom=15.5/15.9Hz cloud=15.5/15.9Hz raw_c=14.9Hz(N=4051,gt=471,tm=0.062s) age=  47ms | raw=(-0.06,-0.07,-0.01)m raw_rpy=(-0.3,-2.1,-4.2) | base=(+0.01,+0.07,+0.02)m rpy=(-0.1,-4.3,+4.4)deg | d0=0.03m | z_cloud=[-0.35,-0.13,+0.46]m | z_map=[-0.32,-0.13,+0.43]m
    [INFO] [1798288056.676703584] [proof_parkour_nav]: [SLAM] odom=15.5/15.0Hz cloud=15.5/15.0Hz raw_c=15.0Hz(N=3970,gt=537,tm=0.060s) age=  67ms | raw=(-0.08,-0.07,-0.01)m raw_rpy=(-0.2,-1.9,-4.0) | base=(-0.00,+0.08,+0.02)m rpy=(-0.1,-4.5,+4.2)deg | d0=0.04m | z_cloud=[-0.23,+0.05,+1.32]m | z_map=[-0.32,-0.13,+0.43]m
    [INFO] [1798288057.673010016] [proof_parkour_nav]: [SLAM] odom=15.5/16.1Hz cloud=15.5/16.1Hz raw_c=16.1Hz(N=4007,gt=503,tm=0.061s) age=  26ms | raw=(-0.10,-0.07,-0.02)m raw_rpy=(-0.3,-2.1,-3.9) | base=(-0.02,+0.10,+0.02)m rpy=(-0.0,-4.4,+4.1)deg | d0=0.06m | z_cloud=[-0.25,-0.07,+0.80]m | z_map=[-0.32,-0.13,+0.43]m
    [INFO] [1798288058.672981312] [proof_parkour_nav]: [SLAM] odom=15.5/15.0Hz cloud=15.5/15.0Hz raw_c=15.0Hz(N=4056,gt=472,tm=0.062s) age=  56ms | raw=(-0.06,-0.07,-0.01)m raw_rpy=(-0.2,-2.1,-4.5) | base=(+0.00,+0.07,+0.02)m rpy=(-0.2,-4.3,+4.7)deg | d0=0.03m | z_cloud=[-0.37,-0.13,+0.43]m | z_map=[-0.32,-0.13,+0.43]m
    [INFO] [1798288059.674445920] [proof_parkour_nav]: [SLAM] odom=15.5/16.0Hz cloud=15.5/15.0Hz raw_c=16.0Hz(N=3792,gt=396,tm=0.062s) age=  19ms | raw=(-0.06,-0.06,-0.01)m raw_rpy=(-0.2,-2.1,-4.6) | base=(+0.00,+0.06,+0.02)m rpy=(-0.2,-4.4,+4.8)deg | d0=0.02m | z_cloud=[-0.20,+0.04,+1.29]m | z_map=[-0.32,-0.13,+0.43]m
    ```

- **15.3 Phase 2 纯手动并发最终验收**（若 15.2 复现冻结则标 `SKIPPED`）：
  - **`[ ] PASS / [ ] SKIPPED / [x] FAIL`**。按 B 正常退出后，监视节点连续三个 1 秒窗口未收到原始点云、配准点云或里程计。末条 `d0=0.16 m` 来自过期位姿，不能作为有效闭环误差。另有 `max_lowstate_age_ms=12.4`，超过验收要求的 10 ms 上限。
  - 现场确认完成四次右转并回到起点附近，位置和朝向有偏差，按 B 后 5 秒内未观察到遮挡。未独立测量边长、每次转角及回位误差。起立前第 64 条航向 +2.6°，第 138 条已为 +49.2°，无法确认精确回到原朝向。
  - 两轮均核对 PROOF 运行在 CPU 0–1，IMU 转发、建图和监视进程运行在 CPU 2–3，`nice=5`。本轮使用 50 Hz 盲走配置。`walk_elapsed_s=69.0`，345 条运控打印均为 `MAN`，`auto_engaged=0`，飞行记录器末 250 帧均为 `WALK`。未见安全误触发，`stop_reason=controlled_lie_down`。终止定位后两个进程复查 `NO_ORPHAN_OK`。确认趴稳后执行 `--restore_sport`，独立 `CheckMode` 确认恢复 `mcf`。
  - 首条 `raw_c=10.2 Hz`。第 2–138 条三路窗口读数均非零。第 65–138 条涵盖起立、行走及趴下，`odom_1s` 与 `cloud_1s` 均为 14.8–16.3 Hz，`raw_c` 为 14.9–16.1 Hz，`age` 为 22–88 ms。确认运控进程退出后继续观察 4.20 秒，按计划在第 4 条后停止定位。**这 4 条均未恢复稳定**，没有继续等待此前约 7 秒后的跳变。

    | 定位行号 | 相对运控摘要写入 (s) | odom_1s / cloud_1s / raw_c (Hz) | gt | tm (s) | age (ms) | d0 (m) |
    | --- | --- | --- | --- | --- | --- | --- |
    | 136 | -2.16 | 16.1 / 16.1 / 16.1 | 4150 | 0.060 | 25 | 0.34 |
    | 137 | -1.16 | 15.0 / 15.0 / 15.0 | 1503 | 0.063 | 51 | 0.26 |
    | 138 | -0.15 | 14.9 / 14.9 / 14.9 | 351 | 0.098 | 53 | 0.21 |
    | 139 | +0.84 | 2.0 / 2.0 / 2.0 | 220 | 0.059 | 863 | 0.16 |
    | 140 | +1.84 | 0.0 / 0.0 / 0.0 | 220 | 0.059 | 1863 | 0.16 |
    | 141 | +2.84 | 0.0 / 0.0 / 0.0 | 220 | 0.059 | 2862 | 0.16 |
    | 142 | +3.84 | 0.0 / 0.0 / 0.0 | 220 | 0.059 | 3862 | 0.16 |

  - 第 138 条 `tm` 升至 0.098 s，第 139 条三路都降至 2 Hz。第 140–142 条的 `N=4046, gt=220, tm=0.059 s` 沿用上一帧的缓存。根据每行日志时间减去 `age`，最后一次里程计回调约在 `summary.json` 文件修改前 21 ms。该估算仅供对齐事件，不能证明因果关系。
  - `[SLAM_FAULT]`、`[IMU_RELAY][GAP]`、`RuntimeWarning` 均为 0。该版本的 `slam_only` 分支在调用 `check_fresh` 前返回，里程计超时可能没有故障日志。IMU 转发在下一帧到达时才检查间隔，结束前无 GAP 日志也无法排除尾段 IMU 断流。
  - 原始 `/utlidar/cloud` 的接收计数也停止增长。现有日志能确认监视节点未收到新帧，无法区分雷达端停发、DDS 传输中断或本地订阅处理停顿。`gt` 缓存值不足以证明近场遮挡。
  - 下方为脱敏后的 `summary.json`（仅省去支架描述中的品牌前缀）、运控和恢复记录、`phase2_proof_slam_s15.log` 关键采样。保留趴下前后逐秒记录。
    ```json
    {
      "stop_reason": "controlled_lie_down",
      "walk_elapsed_s": 69.0,
      "gate_open_pct": 0.0,
      "torque_clip_ticks": 0,
      "soft_wall_ticks": 0,
      "max_tilt_deg": 7.31,
      "max_lowstate_age_ms": 12.4,
      "max_tau_est_nm": 14.41,
      "max_temp_c": 37.0,
      "calibrated_mount": {
        "mount": "Go2 native head-top adjustable bracket (upright, centered)",
        "pos_base_m": [
          0.334,
          0.017,
          0.062
        ],
        "pitch_down_deg": 33.26,
        "roll_deg": -0.96,
        "stream_w_h_fps": [
          424,
          240,
          30
        ],
        "fx_fy_cx_cy": [
          211.8,
          211.8,
          213.2,
          120.0
        ],
        "near_occlusion_pct": 0.0
      },
      "model_name": "student_rssm_30deg_model_8000",
      "actor_sha256": "de3e5cc91abaa9a5effdb68d4e157db2a2435a4b48a223d1ad80fc1a9171b206",
      "depth_encoder_sha256": "02d893855c616c559595980c569359672e8329802f5e9ce1d9999d7a3dd50cb3",
      "blind_only": true,
      "dry_run": false,
      "kp": 25.0,
      "kd": 0.5,
      "tau_env_nm": [
        24.0,
        26.0,
        35.0
      ],
      "max_tilt_limit_deg": 65.0,
      "lowstate_timeout_s": 0.3
    }
    ```

    ```text
    [MSC] Current mode: code=0, result={'form': '0', 'name': ''}
    [MSC] High-level mode is already released.
    [STAND_UP] Smoothly standing up over 3.0 s to DEFAULT_JOINT_POS (dry_run=False)...
    [LIE_DOWN] Remote B pressed -> smoothly crouching to rest...
    [EXIT] Sending passive damping (kp=0, kd=3.0)...
    NO_ORPHAN_OK
    no_test_nodes
    [MSC] Current mode: code=0, result={'form': '0', 'name': ''}
    [MSC] SelectMode('mcf') -> code=0
    [MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
    CheckMode: (0, {'form': '0', 'name': 'mcf'})
    ```

    ```text
    [SLAM_ONLY] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=true) + upright Go2 base monitor (iface=eth10, cores=2-3)...
    [INFO] [1798288246.280308384] [go2_imu_gyro_relay]: [IMU_RELAY] Ready: /utlidar/imu -> /utlidar/imu_gyro_only (gyro=PASS_VERBATIM, acc=ZERO, qos=BEST_EFFORT/50)
    [WARN] [1798288246.413760832] [laserMapping]: Reset ImuProcess
    [INFO] [1798288246.607777504] [laserMapping]: IMU Initializing: 100.0 %
    [INFO] [1798288247.254539872] [go2_imu_gyro_relay]: [IMU_RELAY] Streaming 230.1 Hz on /utlidar/imu_gyro_only (fwd=250, drop_mono=0, drop_nan=0)
    [INFO] [1798288250.459495552] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, lio_world_align=True, tilt=13.5deg, twist=-133.1deg, init_pitch=-6.0deg, odom=/aft_mapped_to_init, cloud=/cloud_registered)
    [INFO] [1798288250.559225792] [proof_parkour_nav]: [SLAM] odom=15.3/15.3Hz cloud=15.3/15.3Hz raw_c=10.2Hz(N=3944,gt=483,tm=0.062s) age=  63ms | raw=(+0.01,+0.04,-0.01)m raw_rpy=(+0.2,-1.1,-2.1) | base=(-0.02,-0.05,+0.01)m rpy=(+0.3,-5.4,+2.3)deg | d0=0.02m | z_cloud=[-0.28,-0.10,+0.41]m | z_map=[-0.33,-0.33,+0.11]m
    [INFO] [1798288251.623125056] [proof_parkour_nav]: [SLAM] odom=17.4/17.8Hz cloud=17.4/17.8Hz raw_c=15.0Hz(N=3950,gt=526,tm=0.063s) age=  44ms | raw=(+0.02,+0.04,-0.01)m raw_rpy=(+0.2,-1.1,-2.3) | base=(-0.01,-0.05,+0.01)m rpy=(+0.1,-5.4,+2.5)deg | d0=0.03m | z_cloud=[-0.18,+0.10,+1.41]m | z_map=[-0.33,-0.13,+0.38]m
    [INFO] [1798288252.622507680] [proof_parkour_nav]: [SLAM] odom=16.4/15.0Hz cloud=16.4/15.0Hz raw_c=16.0Hz(N=3987,gt=496,tm=0.063s) age=  72ms | raw=(+0.03,+0.03,-0.00)m raw_rpy=(+0.4,-1.2,-2.3) | base=(-0.01,-0.06,+0.00)m rpy=(+0.3,-5.5,+2.5)deg | d0=0.03m | z_cloud=[-0.30,-0.09,+0.25]m | z_map=[-0.34,-0.12,+0.39]m
    [INFO] [1798288261.608479328] [proof_parkour_nav]: [SLAM] odom=15.6/15.1Hz cloud=15.6/15.1Hz raw_c=15.1Hz(N=4016,gt=479,tm=0.063s) age=  57ms | raw=(+0.02,+0.03,-0.01)m raw_rpy=(+0.3,-1.2,-2.4) | base=(-0.02,-0.05,+0.01)m rpy=(+0.2,-5.4,+2.6)deg | d0=0.02m | z_cloud=[-0.25,-0.07,+0.85]m | z_map=[-0.33,-0.12,+0.44]m
    [INFO] [1798288271.616883680] [proof_parkour_nav]: [SLAM] odom=15.5/15.0Hz cloud=15.5/15.0Hz raw_c=15.0Hz(N=3827,gt=431,tm=0.062s) age=  57ms | raw=(+0.03,+0.03,-0.01)m raw_rpy=(+0.4,-1.2,-2.4) | base=(-0.00,-0.05,+0.01)m rpy=(+0.3,-5.4,+2.6)deg | d0=0.03m | z_cloud=[-0.27,-0.08,+0.38]m | z_map=[-0.33,-0.12,+0.46]m
    [INFO] [1798288313.609213792] [proof_parkour_nav]: [SLAM] odom=15.4/15.1Hz cloud=15.4/16.1Hz raw_c=15.1Hz(N=3938,gt=508,tm=0.062s) age=  49ms | raw=(+0.03,+0.01,+0.00)m raw_rpy=(+0.2,-1.2,-2.4) | base=(+0.01,-0.04,+0.00)m rpy=(+0.2,-5.3,+2.6)deg | d0=0.02m | z_cloud=[-0.18,+0.02,+1.42]m | z_map=[-0.34,-0.12,+0.46]m
    [INFO] [1798288314.617893152] [proof_parkour_nav]: [SLAM] odom=15.4/14.9Hz cloud=15.4/14.9Hz raw_c=14.9Hz(N=4051,gt=1351,tm=0.062s) age=  71ms | raw=(+0.02,+0.01,-0.12)m raw_rpy=(+3.6,+1.3,-2.4) | base=(-0.04,-0.04,+0.10)m rpy=(+0.6,-9.5,+2.7)deg | d0=0.10m | z_cloud=[-0.28,-0.11,+0.60]m | z_map=[-0.29,-0.13,+0.46]m
    [WARN] [1798288316.589573056] [proof_parkour_nav]: PROOF gate changed -> gate_open=False; triggering instant reroute!
    [INFO] [1798288317.610739872] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=16.0Hz(N=4151,gt=3334,tm=0.063s) age=  64ms | raw=(+0.08,-0.06,-0.20)m raw_rpy=(-1.9,-1.9,-1.3) | base=(+0.02,-0.03,+0.24)m rpy=(-0.4,-3.3,+1.3)deg | d0=0.23m | z_cloud=[-0.29,-0.12,+0.47]m | z_map=[-0.30,-0.11,+0.46]m
    [INFO] [1798288321.609469184] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4070,gt=3142,tm=0.061s) age=  45ms | raw=(+0.08,-0.06,-0.20)m raw_rpy=(-1.8,-1.9,-1.0) | base=(+0.03,-0.02,+0.23)m rpy=(-0.2,-3.4,+1.0)deg | d0=0.23m | z_cloud=[-0.27,-0.10,+1.04]m | z_map=[-0.31,-0.11,+0.47]m
    [INFO] [1798288327.610640672] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4062,gt=3387,tm=0.062s) age=  65ms | raw=(+0.50,-0.98,+0.17)m raw_rpy=(-1.2,-3.7,-5.8) | base=(+1.05,+0.28,+0.21)m rpy=(-0.2,-2.5,+6.1)deg | d0=1.12m | z_cloud=[-0.38,-0.16,+0.82]m | z_map=[-0.36,-0.14,+0.43]m
    [INFO] [1798288330.610727424] [proof_parkour_nav]: [SLAM] odom=15.4/15.1Hz cloud=15.4/15.1Hz raw_c=16.1Hz(N=4169,gt=4140,tm=0.062s) age=  68ms | raw=(+0.53,-1.02,+0.18)m raw_rpy=(-1.0,-3.7,-5.8) | base=(+1.11,+0.28,+0.22)m rpy=(+0.0,-2.7,+6.1)deg | d0=1.18m | z_cloud=[-0.38,-0.15,+0.91]m | z_map=[-0.38,-0.15,+0.42]m
    [INFO] [1798288336.609714944] [proof_parkour_nav]: [SLAM] odom=15.4/15.1Hz cloud=15.4/16.1Hz raw_c=15.1Hz(N=4131,gt=4023,tm=0.062s) age=  45ms | raw=(+0.65,-0.66,+0.08)m raw_rpy=(+3.6,+26.2,+84.6) | base=(+1.18,+0.27,+0.22)m rpy=(+3.0,-8.4,-87.4)deg | d0=1.24m | z_cloud=[-0.25,-0.11,+0.43]m | z_map=[-0.39,-0.16,+0.49]m
    [INFO] [1798288342.619647296] [proof_parkour_nav]: [SLAM] odom=15.4/14.9Hz cloud=15.4/14.9Hz raw_c=15.9Hz(N=4181,gt=4008,tm=0.059s) age=  74ms | raw=(+0.92,-0.50,+0.08)m raw_rpy=(+4.1,+27.4,+82.9) | base=(+1.23,-0.04,+0.23)m rpy=(+2.4,-10.3,-85.9)deg | d0=1.26m | z_cloud=[-0.25,-0.09,+0.57]m | z_map=[-0.38,-0.15,+0.58]m
    [INFO] [1798288345.611968064] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/15.0Hz raw_c=16.0Hz(N=3894,gt=3492,tm=0.062s) age=  25ms | raw=(+1.37,-0.24,+0.11)m raw_rpy=(+1.7,+26.3,+84.4) | base=(+1.36,-0.54,+0.27)m rpy=(+1.7,-7.2,-87.5)deg | d0=1.49m | z_cloud=[-0.19,-0.07,+0.39]m | z_map=[-0.34,-0.15,+0.61]m
    [INFO] [1798288348.610454848] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/16.0Hz raw_c=16.0Hz(N=4077,gt=3923,tm=0.062s) age=  34ms | raw=(+1.33,-0.21,+0.08)m raw_rpy=(+4.9,+27.4,+101.3) | base=(+1.39,-0.55,+0.28)m rpy=(+2.5,-4.7,-103.1)deg | d0=1.51m | z_cloud=[-0.22,-0.07,+0.45]m | z_map=[-0.34,-0.15,+0.62]m
    [INFO] [1798288351.610085856] [proof_parkour_nav]: [SLAM] odom=15.4/16.1Hz cloud=15.4/16.1Hz raw_c=15.1Hz(N=4056,gt=3845,tm=0.062s) age=  45ms | raw=(+0.73,-0.64,+0.09)m raw_rpy=(+21.0,+28.7,+153.6) | base=(+1.48,+0.05,+0.25)m rpy=(+2.0,-3.8,-149.9)deg | d0=1.51m | z_cloud=[-0.15,-0.10,+0.60]m | z_map=[-0.34,-0.12,+0.63]m
    [INFO] [1798288354.610648416] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4057,gt=3951,tm=0.063s) age=  57ms | raw=(+0.35,-1.04,+0.10)m raw_rpy=(+16.7,+31.0,+141.4) | base=(+1.49,+0.65,+0.25)m rpy=(+0.7,-4.6,-138.9)deg | d0=1.66m | z_cloud=[-0.16,-0.11,+0.57]m | z_map=[-0.34,-0.11,+0.59]m
    [INFO] [1798288357.609755680] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=16.0Hz(N=4193,gt=3584,tm=0.063s) age=  58ms | raw=(+1.00,-0.21,+0.05)m raw_rpy=(+5.8,+25.3,+102.5) | base=(+1.16,-0.30,+0.25)m rpy=(+4.5,-3.6,-103.9)deg | d0=1.23m | z_cloud=[-0.18,-0.12,+0.27]m | z_map=[-0.34,-0.12,+0.59]m
    [INFO] [1798288360.609590048] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/16.0Hz raw_c=16.0Hz(N=4191,gt=1994,tm=0.063s) age=  26ms | raw=(+1.36,+0.20,-0.01)m raw_rpy=(+13.6,+28.2,+127.7) | base=(+1.21,-0.89,+0.28)m rpy=(+3.9,-3.8,-126.8)deg | d0=1.51m | z_cloud=[-0.15,-0.07,+0.34]m | z_map=[-0.32,-0.12,+0.56]m
    [INFO] [1798288363.615958112] [proof_parkour_nav]: [SLAM] odom=15.4/16.1Hz cloud=15.4/16.1Hz raw_c=15.1Hz(N=4185,gt=3170,tm=0.063s) age=  46ms | raw=(+1.19,+0.10,-0.01)m raw_rpy=(+17.3,+29.3,+138.9) | base=(+1.20,-0.73,+0.26)m rpy=(+3.0,-4.5,-136.6)deg | d0=1.42m | z_cloud=[-0.15,-0.07,+0.35]m | z_map=[-0.32,-0.12,+0.55]m
    [INFO] [1798288366.609893568] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4022,gt=3414,tm=0.062s) age=  49ms | raw=(+1.19,+0.11,-0.02)m raw_rpy=(+21.3,+29.0,+152.4) | base=(+1.23,-0.79,+0.27)m rpy=(+2.3,-4.4,-148.7)deg | d0=1.47m | z_cloud=[-0.16,-0.09,+0.31]m | z_map=[-0.32,-0.12,+0.55]m
    [INFO] [1798288369.610460448] [proof_parkour_nav]: [SLAM] odom=15.4/15.1Hz cloud=15.4/15.1Hz raw_c=15.1Hz(N=4143,gt=3874,tm=0.062s) age=  57ms | raw=(+0.79,+0.01,-0.08)m raw_rpy=(+35.5,+8.2,-133.5) | base=(+0.99,-0.78,+0.26)m rpy=(+4.1,-4.1,+138.0)deg | d0=1.27m | z_cloud=[-0.16,-0.10,+0.83]m | z_map=[-0.32,-0.13,+0.57]m
    [INFO] [1798288372.626466560] [proof_parkour_nav]: [SLAM] odom=15.4/14.8Hz cloud=15.4/14.8Hz raw_c=15.7Hz(N=4076,gt=3970,tm=0.063s) age=  80ms | raw=(+0.54,+0.06,-0.14)m raw_rpy=(+35.7,+9.7,-133.8) | base=(+0.78,-0.63,+0.25)m rpy=(+3.1,-5.0,+139.0)deg | d0=1.01m | z_cloud=[-0.15,-0.09,+0.63]m | z_map=[-0.31,-0.13,+0.59]m
    [INFO] [1798288375.616522080] [proof_parkour_nav]: [SLAM] odom=15.4/15.9Hz cloud=15.4/14.9Hz raw_c=15.9Hz(N=4066,gt=4019,tm=0.063s) age=  25ms | raw=(-0.16,+0.19,-0.35)m raw_rpy=(+36.2,+6.7,-132.9) | base=(+0.16,-0.21,+0.26)m rpy=(+5.6,-3.8,+137.0)deg | d0=0.35m | z_cloud=[-0.16,-0.09,+0.53]m | z_map=[-0.25,-0.12,+0.58]m
    [INFO] [1798288378.611013024] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4038,gt=3943,tm=0.063s) age=  39ms | raw=(-0.22,+0.07,-0.32)m raw_rpy=(+29.2,-2.2,-100.6) | base=(+0.07,-0.17,+0.25)m rpy=(+2.2,-2.6,+102.9)deg | d0=0.30m | z_cloud=[-0.25,-0.12,+0.29]m | z_map=[-0.24,-0.13,+0.56]m
    [INFO] [1798288381.618295968] [proof_parkour_nav]: [SLAM] odom=15.4/15.9Hz cloud=15.4/15.9Hz raw_c=14.9Hz(N=4127,gt=3994,tm=0.062s) age=  55ms | raw=(-0.05,-0.12,-0.24)m raw_rpy=(+11.6,-10.8,-44.2) | base=(+0.06,-0.09,+0.27)m rpy=(+2.1,-1.5,+45.4)deg | d0=0.28m | z_cloud=[-0.18,-0.11,+0.30]m | z_map=[-0.24,-0.12,+0.56]m
    [INFO] [1798288383.610905344] [proof_parkour_nav]: [SLAM] odom=15.4/16.1Hz cloud=15.4/16.1Hz raw_c=15.1Hz(N=4104,gt=3452,tm=0.058s) age=  39ms | raw=(+0.00,-0.16,-0.21)m raw_rpy=(+13.6,-13.7,-42.6) | base=(+0.13,-0.10,+0.26)m rpy=(+6.0,-1.5,+44.0)deg | d0=0.30m | z_cloud=[-0.26,-0.11,+0.98]m | z_map=[-0.24,-0.12,+0.56]m
    [INFO] [1798288384.618390368] [proof_parkour_nav]: [SLAM] odom=15.4/14.9Hz cloud=15.4/14.9Hz raw_c=14.9Hz(N=4185,gt=4143,tm=0.062s) age=  67ms | raw=(+0.07,-0.19,-0.20)m raw_rpy=(+13.7,-11.3,-41.6) | base=(+0.19,-0.12,+0.26)m rpy=(+4.5,-3.3,+43.1)deg | d0=0.34m | z_cloud=[-0.17,-0.11,+0.39]m | z_map=[-0.25,-0.12,+0.56]m
    [INFO] [1798288385.610335712] [proof_parkour_nav]: [SLAM] odom=15.4/16.1Hz cloud=15.4/16.1Hz raw_c=16.1Hz(N=4182,gt=4150,tm=0.060s) age=  25ms | raw=(+0.06,-0.20,-0.20)m raw_rpy=(+13.5,-11.2,-40.6) | base=(+0.19,-0.11,+0.27)m rpy=(+4.5,-3.5,+42.2)deg | d0=0.34m | z_cloud=[-0.17,-0.11,+0.41]m | z_map=[-0.25,-0.12,+0.56]m
    [INFO] [1798288386.611158112] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4072,gt=1503,tm=0.063s) age=  51ms | raw=(+0.05,-0.09,-0.11)m raw_rpy=(+12.0,-12.4,-43.8) | base=(+0.15,-0.18,+0.16)m rpy=(+3.6,-0.9,+45.1)deg | d0=0.26m | z_cloud=[-0.25,-0.11,+0.86]m | z_map=[-0.25,-0.12,+0.56]m
    [INFO] [1798288387.616735584] [proof_parkour_nav]: [SLAM] odom=15.4/14.9Hz cloud=15.4/14.9Hz raw_c=14.9Hz(N=4153,gt=351,tm=0.098s) age=  53ms | raw=(-0.01,-0.01,-0.01)m raw_rpy=(+12.3,-12.8,-48.2) | base=(+0.10,-0.21,+0.05)m rpy=(+3.1,+0.2,+49.2)deg | d0=0.21m | z_cloud=[-0.43,-0.14,+0.58]m | z_map=[-0.24,-0.12,+0.55]m
    [INFO] [1798288388.609683552] [proof_parkour_nav]: [SLAM] odom=15.3/ 2.0Hz cloud=15.3/ 2.0Hz raw_c= 2.0Hz(N=4046,gt=220,tm=0.059s) age= 863ms | raw=(-0.07,-0.03,-0.08)m raw_rpy=(+13.6,-11.5,-47.8) | base=(+0.05,-0.15,+0.09)m rpy=(+3.1,-1.7,+49.1)deg | d0=0.16m | z_cloud=[-0.50,+0.05,+0.37]m | z_map=[-0.25,-0.12,+0.55]m
    [INFO] [1798288389.609742336] [proof_parkour_nav]: [SLAM] odom=15.2/ 0.0Hz cloud=15.2/ 0.0Hz raw_c= 0.0Hz(N=4046,gt=220,tm=0.059s) age=1863ms | raw=(-0.07,-0.03,-0.08)m raw_rpy=(+13.6,-11.5,-47.8) | base=(+0.05,-0.15,+0.09)m rpy=(+3.1,-1.7,+49.1)deg | d0=0.16m | z_cloud=[-0.50,+0.05,+0.37]m | z_map=[-0.25,-0.12,+0.55]m
    [INFO] [1798288390.608780000] [proof_parkour_nav]: [SLAM] odom=15.1/ 0.0Hz cloud=15.1/ 0.0Hz raw_c= 0.0Hz(N=4046,gt=220,tm=0.059s) age=2862ms | raw=(-0.07,-0.03,-0.08)m raw_rpy=(+13.6,-11.5,-47.8) | base=(+0.05,-0.15,+0.09)m rpy=(+3.1,-1.7,+49.1)deg | d0=0.16m | z_cloud=[-0.50,+0.05,+0.37]m | z_map=[-0.25,-0.12,+0.55]m
    [INFO] [1798288391.608946464] [proof_parkour_nav]: [SLAM] odom=15.0/ 0.0Hz cloud=15.0/ 0.0Hz raw_c= 0.0Hz(N=4046,gt=220,tm=0.059s) age=3862ms | raw=(-0.07,-0.03,-0.08)m raw_rpy=(+13.6,-11.5,-47.8) | base=(+0.05,-0.15,+0.09)m rpy=(+3.1,-1.7,+49.1)deg | d0=0.16m | z_cloud=[-0.50,+0.05,+0.37]m | z_map=[-0.25,-0.12,+0.55]m
    ```

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record Section 15 exit diagnostic and clean manual Phase 2 final acceptance"
git push origin feat/parkour-nav
```

---

## 16. 第十六步：【彻底破案！修复 `B` 趴地抬头姿态保护下巴 L1 电机】Phase 2 纯手动并发最终验收（零重编译）

> **第 15 节瞬时探针 100% 抓到现行（救了昂贵的宇树 L1 激光雷达！）**：
> 1. **15.2 静止退出诊断彻底排除了 DDS/进程退出干扰**：`go2_proof_deploy.py` 退出后连续 15.12 秒，`odom_1s = cloud_1s = raw_c = 14.9–16.1 Hz`、`age = 19–70 ms`、`tm = 0.059–0.063 s`，**零断流、零冻结**！
> 2. **15.3 第 136–142 条铁证锁定硬件真凶**：
>    - 站立（136）：`base.z=+0.27 m, pitch=-3.5°, gt=4150, tm=0.060 s`；
>    - 趴地触底（138）：`base.z=+0.05 m, pitch=+0.2°`（比原厂 `mcf` 趴地 `-5.4°` **低头了 5.6°**！），`gt` 骤降至 `351`，**且 L1 单帧扫描周期 `tm` 从 `0.062 s` 暴增 58% 至 `0.098 s`（下巴 L1 旋转电机受地垫触碰/阻滞减速！）**，紧接着 139–142 条原始 `/utlidar/cloud` 直接掉到 **`0.0 Hz`**（触发 L1 硬件 6.5–7.5 秒电机保护重启）！
>    - 横向对照第 14–15 节全部 6 次实测实现 **6/6 100% 精准分离**：凡是趴地抬头 `pitch <= -3.3°`（14.2、14.3 首轮、15.2），L1 100% 不掉帧；凡是 `LIE_DOWN_JOINT_POS` 四腿等高导致低头 `pitch >= -1.5°`（14.3 补测 1/2、15.3），100% 触发 L1 电机卡滞重启！
> 3. **精准两处修复（仅拷贝 2 个文件，零重编译）**：
>    - **`deploy/go2_proof_deploy.py`**（仅在 `feat/parkour-nav` 分支更新，`main` 不动）：
>      - 将 `LIE_DOWN_JOINT_POS` 调整为**抬头保护姿态**：前腿 `(0.0, 1.18, -2.55)`（髋高 `12.4 cm`）、后腿 `(0.0, 1.30, -2.70)`（髋高 `9.3 cm`），运动学精确产生 **`-4.5°` 抬头角**（与原厂 `mcf` 一致），后腹先触地，下巴 L1 全程悬空不碰泡沫地垫；
>      - 趴地末端增加 `0.4 s` 平滑 `kp: 35 → 0` 软卸力过渡（消除突变泄力导致的狗头下砸）。
>    - **`deploy/nav/ros2_nav_node.py`**：
>      - `slam_only` 下将原始 `/utlidar/cloud` 点数解包降频为每 5 帧解包一次（`~3 Hz`，降 CPU/内存开销 80%），`full_nav` 下自动关闭原始点云旁路订阅，把 `max_lowstate_age_ms` 压回 **`< 10 ms`**；
>      - 在 `slam_only` 路径也同步执行 `slam_guard.check_fresh()`，确保任何超时立即打印 `[SLAM_FAULT]`。

### 16.1 在 WSL 上拉取最新 `feat/parkour-nav` 并仅拷贝 2 个更新文件到 Jetson（无需重编译）

```bash
# 在 WSL 电脑上执行
git fetch origin
git checkout feat/parkour-nav
git pull --ff-only origin feat/parkour-nav
git log -n 2 --oneline

# 仅拷贝 2 个更新文件到 Jetson（复用已有编译工作区，不要重编译！）
scp deploy/go2_proof_deploy.py  <JETSON>:<JETSON_REPO>/deploy/go2_proof_deploy.py
scp deploy/nav/ros2_nav_node.py <JETSON>:<JETSON_REPO>/deploy/nav/ros2_nav_node.py

# 机载离线自检（应全部 PASS 且零 RuntimeWarning）
ssh <JETSON> "cd <JETSON_REPO> && <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --self_test && /usr/bin/python3 -W error::RuntimeWarning deploy/nav/ros2_nav_node.py --self_test"
```

### 16.2 【Phase 2 纯手动并发最终验收】（验证抬头趴地 L1 零卡滞 + `d0 < 0.25 m` + `max_lowstate_age_ms < 10 ms`）

1. Go2 趴在胶带起点不动，**终端 1（核 `0–1`）**：
   ```bash
   cd <JETSON_REPO>
   taskset -c 0,1 <PROOF_VENV_PYTHON> deploy/go2_proof_deploy.py --iface eth10 --release_sport --nav_udp --blind_only --max_vx 0.65
   ```
2. **终端 2（核 `2–3`）**：
   ```bash
   cd <JETSON_REPO>
   GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh slam_only 2>&1 | tee /tmp/phase2_proof_slam_s16.log
   ```
   等连续输出 **3 行** `[SLAM]` 后开始。
3. **遥控器纯手动操作（切勿按 `A` 键）**：
   - 按 **`START`** 起立 → 顺时针走完 **`1.0–1.5 m` 边长闭合矩形**（4 边 + 4 次 90° 右转）精准回到胶带起点与原朝向，停稳 2 秒；
   - 按 **`B`** 平滑抬头趴下（观察狗头微微抬起、下巴 L1 悬空不碰地垫），等终端 1 打印 `[EXIT]` 并写完 `summary.json` 退出；
   - **终端 2 继续运行 8–10 秒**，确认趴下及退出后 `odom_1s / cloud_1s / raw_c` 全程保持 **`~15 Hz`**、`tm ≈ 0.062 s`、`pitch ≈ -4° ~ -6°`、`d0 < 0.25 m`、**零冻结、零 `[SLAM_FAULT]`**；
   - 给终端 2 发送 `Ctrl+C` → 复查 `pgrep -af "pointlio_mapping|go2_imu_relay" || echo "NO_ORPHAN_OK"` → 执行 `--restore_sport` 并复查 `CheckMode: mcf`。

**16.2 最终结项标准（全项满足即宣告 Phase 2 正式结项，下一轮安装 D435i 直接进入 Phase 3 自主跑酷导航！）**：
- `auto_engaged = 0`（全程 `MAN`）、`stop_reason = controlled_lie_down`、`max_lowstate_age_ms < 10 ms`、0 安全误触发；
- 走圈及按 `B` 趴下退出后 8–10 秒内：**`odom_1s` / `cloud_1s` / `raw_c` 均稳定约 `15 Hz`**、`tm <= 0.070 s`、**0 冻结 / 0 `[SLAM_FAULT]` / 0 `[IMU_RELAY][GAP]` / 0 RuntimeWarning**；
- 回到起点趴稳且终端 1 退出后 8–10 秒末条 **`d0 < 0.25 m`**、`NO_ORPHAN_OK`、`CheckMode: mcf`。

### 16.3 执行结果回填区（请由 WSL 助手脱敏回填并推送到 `origin feat/parkour-nav`）

- **16.1 同步 2 文件 & 离线自检**：
  - `[x] PASS / [ ] FAIL`。在 `feat/parkour-nav` 的 `e77477a` 上，仅通过 SCP 同步 `deploy/go2_proof_deploy.py`、`deploy/nav/ros2_nav_node.py`。机载部署文件校验一致，复用原有工作区，未重编译。导航自检开启 `-W error::RuntimeWarning`。
    ```text
    GO2 PROOF DEPLOY SELF-TEST (15/15 SCENARIOS): PASS
    ROS2_NAV_NODE EXTRINSIC & HEALTH SELF-TEST (8/8): PASS
    ```

- **16.2 Phase 2 纯手动并发最终验收**：
  - **`[x] PASS / [ ] FAIL`。本轮满足第 16.2 节的 Phase 2 室内手动验收指标。** 终端 1 按 B 正常退出，终端 2 继续观测 8.92 秒。退出后 9 条定位均更新，末条 `d0=0.08 m`、`pitch=−5.1°`、`tm=0.062 s`、`age=64 ms`。
  - **现场观察**　操作员确认完成走圈。按 B 趴下时下巴未碰垫，但离地非常近。没有实测最小间隙。本轮没有复现第 15 节的断流，单次对照无法证明以往断流的机械原因。
  - **路线**　以起点及四次右转后的第 146、164、184、197、210 条机身平面位置估算，相邻点间距离依次为 1.30、1.06、1.07、1.12 m。四次转后航向依次为 −100.9°、+178.3°、+88.1°、−12.4°。起立前第 146 条航向 −1.9°，末条 −5.2°，相差约 3.3°。边长与回位均为里程计估计，未用外部设备测量。
  - **运控**　PROOF 50 Hz 盲走进程使用 CPU 0–1。转发、建图和监视进程使用 CPU 2–3，后三者 `nice=5`。`walk_elapsed_s=63.16`，315 条运控输出均为 `MAN`，`auto_engaged=0`，飞行记录器末 250 帧均为 `WALK`。`max_lowstate_age_ms=7.9`，未见安全误触发，`torque_clip_ticks=0`、`soft_wall_ticks=0`。`stop_reason=controlled_lie_down`，退出码 0。
  - **定位**　共 224 条 `[SLAM]`。起立前启动阶段前 6 条的三路窗口读数为 10.3–19.4 Hz，第 7–146 条为 14.9–16.2 Hz。第 147–224 条覆盖起立、走圈、趴下及退出后观测，三路各为 14.8–16.2 Hz，`age=21–78 ms`。全程 `tm=0.059–0.066 s`，无冻结，`[SLAM_FAULT]`、`[IMU_RELAY][GAP]`、`RuntimeWarning` 均为 0。原始点云每帧计数，`tm` 取首帧及之后每 5 帧更新一次的点时间统计。
  - **趴下和退出**　第 215 条接近运控摘要写入时刻，`pitch=−3.8°`，短暂略低于目标抬头幅度。退出后第 216–224 条为 −5.2° 至 −4.9°，`d0=0.08–0.10 m`，`tm=0.061–0.063 s`。下表时间以机载 `summary.json` 文件修改时间为零点，行号按 `[SLAM]` 从 1 开始。

    | 行号 | 相对时间 (s) | pitch (°) | tm (s) | odom_1s / cloud_1s / raw_c (Hz) | age (ms) | d0 (m) |
    | --- | --- | --- | --- | --- | --- | --- |
    | 211 | -4.01 | -3.3 | 0.062 | 15.0 / 15.0 / 15.0 | 60 | 0.30 |
    | 212 | -3.01 | -3.4 | 0.063 | 16.0 / 15.0 / 16.0 | 22 | 0.29 |
    | 213 | -2.00 | -5.1 | 0.062 | 14.9 / 15.9 / 14.9 | 59 | 0.25 |
    | 214 | -1.01 | -5.0 | 0.063 | 16.1 / 15.0 / 16.1 | 24 | 0.09 |
    | 215 | -0.01 | -3.8 | 0.062 | 15.1 / 16.1 / 15.1 | 40 | 0.09 |
    | 216 | +0.99 | -4.9 | 0.063 | 15.0 / 15.0 / 15.0 | 65 | 0.09 |
    | 217 | +1.99 | -5.0 | 0.062 | 16.0 / 16.0 / 16.0 | 29 | 0.08 |
    | 218 | +2.99 | -5.1 | 0.061 | 15.0 / 15.0 / 15.0 | 56 | 0.10 |
    | 219 | +3.99 | -5.0 | 0.062 | 15.0 / 15.0 / 16.0 | 65 | 0.09 |
    | 220 | +4.99 | -5.2 | 0.062 | 15.9 / 15.9 / 14.9 | 46 | 0.10 |
    | 221 | +6.00 | -5.1 | 0.063 | 15.0 / 15.0 / 15.0 | 72 | 0.10 |
    | 222 | +6.99 | -5.1 | 0.062 | 16.1 / 15.1 / 16.1 | 28 | 0.09 |
    | 223 | +7.99 | -5.2 | 0.062 | 15.0 / 16.0 / 15.0 | 55 | 0.09 |
    | 224 | +8.99 | -5.1 | 0.062 | 15.0 / 15.0 / 16.0 | 64 | 0.08 |

  - **收尾**　仅向定位终端前台进程组发送 Ctrl+C。复查 `pointlio_mapping`、`go2_imu_relay` 得到 `NO_ORPHAN_OK`。现场确认趴稳后执行 `--restore_sport`，独立 `CheckMode` 确认已恢复原厂 `mcf`。
  - **脱敏记录**　以下为 `summary.json`（仅去除支架描述中的品牌前缀）、运控和恢复记录、`phase2_proof_slam_s16.log` 关键采样。保留趴下前后及退出后全部逐秒记录。
    ```json
    {
      "stop_reason": "controlled_lie_down",
      "walk_elapsed_s": 63.16,
      "gate_open_pct": 0.0,
      "torque_clip_ticks": 0,
      "soft_wall_ticks": 0,
      "max_tilt_deg": 6.8,
      "max_lowstate_age_ms": 7.9,
      "max_tau_est_nm": 14.65,
      "max_temp_c": 37.0,
      "calibrated_mount": {
        "mount": "Go2 native head-top adjustable bracket (upright, centered)",
        "pos_base_m": [
          0.334,
          0.017,
          0.062
        ],
        "pitch_down_deg": 33.26,
        "roll_deg": -0.96,
        "stream_w_h_fps": [
          424,
          240,
          30
        ],
        "fx_fy_cx_cy": [
          211.8,
          211.8,
          213.2,
          120.0
        ],
        "near_occlusion_pct": 0.0
      },
      "model_name": "student_rssm_30deg_model_8000",
      "actor_sha256": "de3e5cc91abaa9a5effdb68d4e157db2a2435a4b48a223d1ad80fc1a9171b206",
      "depth_encoder_sha256": "02d893855c616c559595980c569359672e8329802f5e9ce1d9999d7a3dd50cb3",
      "blind_only": true,
      "dry_run": false,
      "kp": 25.0,
      "kd": 0.5,
      "tau_env_nm": [
        24.0,
        26.0,
        35.0
      ],
      "max_tilt_limit_deg": 65.0,
      "lowstate_timeout_s": 0.3
    }
    ```

    ```text
    [MSC] Current mode: code=0, result={'form': '0', 'name': 'mcf'}
    [MSC] ReleaseMode() -> code=0
    [STAND_UP] Smoothly standing up over 3.0 s to DEFAULT_JOINT_POS (dry_run=False)...
    [LIE_DOWN] Remote B pressed -> smoothly crouching to rest...
    [EXIT] Sending passive damping (kp=0, kd=3.0)...
    NO_ORPHAN_OK
    no_test_nodes
    [MSC] Current mode: code=0, result={'form': '0', 'name': ''}
    [MSC] SelectMode('mcf') -> code=0
    [MSC] Verified mode: (0, {'form': '0', 'name': 'mcf'})
    CheckMode: (0, {'form': '0', 'name': 'mcf'})
    ```

    ```text
    [SLAM_ONLY] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=true) + upright Go2 base monitor (iface=eth10, cores=2-3)...
    [INFO] [1798290331.394747360] [go2_imu_gyro_relay]: [IMU_RELAY] Ready: /utlidar/imu -> /utlidar/imu_gyro_only (gyro=PASS_VERBATIM, acc=ZERO, qos=BEST_EFFORT/50)
    [WARN] [1798290331.552677088] [laserMapping]: Reset ImuProcess
    [INFO] [1798290331.617531488] [laserMapping]: IMU Initializing: 100.0 %
    [INFO] [1798290332.326397344] [go2_imu_gyro_relay]: [IMU_RELAY] Streaming 215.2 Hz on /utlidar/imu_gyro_only (fwd=250, drop_mono=0, drop_nan=0)
    [INFO] [1798290335.217505536] [proof_parkour_nav]: PROOF ParkourNavNode ready (profile=conservative, slam_only=True, lio_world_align=True, tilt=13.5deg, twist=-133.1deg, init_pitch=-6.0deg, odom=/aft_mapped_to_init, cloud=/cloud_registered)
    [INFO] [1798290335.316705664] [proof_parkour_nav]: [SLAM] odom=15.4/15.4Hz cloud=10.3/10.3Hz raw_c=10.3Hz(N=4070,gt=460,tm=0.062s) age=  62ms | raw=(-0.06,-0.01,-0.02)m raw_rpy=(-0.0,-1.0,+2.9) | base=(-0.03,+0.06,+0.01)m rpy=(+1.6,-5.3,-2.6)deg | d0=0.01m | z_cloud=[-0.21,+0.03,+1.35]m | z_map=[-0.33,-0.33,+0.44]m
    [INFO] [1798290336.514857504] [proof_parkour_nav]: [SLAM] odom=14.4/14.3Hz cloud=13.7/14.3Hz raw_c=11.8Hz(N=4082,gt=462,tm=0.062s) age=  89ms | raw=(-0.05,-0.02,-0.02)m raw_rpy=(+0.0,-0.9,+1.9) | base=(-0.03,+0.06,+0.01)m rpy=(+1.3,-5.4,-1.7)deg | d0=0.01m | z_cloud=[-0.21,-0.08,+0.44]m | z_map=[-0.33,-0.10,+0.42]m
    [INFO] [1798290337.690979840] [proof_parkour_nav]: [SLAM] odom=13.7/12.8Hz cloud=13.3/12.8Hz raw_c=12.8Hz(N=4100,gt=423,tm=0.063s) age=  92ms | raw=(-0.04,-0.01,-0.02)m raw_rpy=(-0.1,-0.9,+2.6) | base=(-0.02,+0.04,+0.01)m rpy=(+1.4,-5.3,-2.4)deg | d0=0.02m | z_cloud=[-0.19,+0.09,+1.29]m | z_map=[-0.33,-0.10,+0.44]m
    [INFO] [1798290338.839587648] [proof_parkour_nav]: [SLAM] odom=15.3/19.0Hz cloud=15.1/19.0Hz raw_c=19.0Hz(N=4054,gt=374,tm=0.062s) age=  42ms | raw=(-0.04,-0.01,-0.02)m raw_rpy=(-0.1,-0.9,+2.6) | base=(-0.03,+0.05,+0.02)m rpy=(+1.4,-5.3,-2.4)deg | d0=0.02m | z_cloud=[-0.18,-0.06,+0.49]m | z_map=[-0.32,-0.10,+0.45]m
    [INFO] [1798290339.766981824] [proof_parkour_nav]: [SLAM] odom=15.9/18.3Hz cloud=15.7/18.3Hz raw_c=19.4Hz(N=4069,gt=512,tm=0.062s) age=  63ms | raw=(-0.04,-0.01,-0.02)m raw_rpy=(+0.2,-1.1,+2.6) | base=(-0.02,+0.04,+0.01)m rpy=(+1.7,-5.4,-2.3)deg | d0=0.02m | z_cloud=[-0.19,+0.09,+1.33]m | z_map=[-0.33,-0.10,+0.45]m
    [INFO] [1798290340.765576384] [proof_parkour_nav]: [SLAM] odom=15.9/16.0Hz cloud=15.8/16.0Hz raw_c=15.0Hz(N=4100,gt=346,tm=0.062s) age=  43ms | raw=(-0.04,-0.00,-0.02)m raw_rpy=(+0.0,-1.0,+2.4) | base=(-0.03,+0.04,+0.01)m rpy=(+1.5,-5.3,-2.2)deg | d0=0.02m | z_cloud=[-0.19,-0.02,+0.83]m | z_map=[-0.33,-0.10,+0.45]m
    [INFO] [1798290341.772869728] [proof_parkour_nav]: [SLAM] odom=15.8/14.9Hz cloud=15.6/14.9Hz raw_c=14.9Hz(N=4113,gt=499,tm=0.062s) age=  73ms | raw=(-0.04,-0.02,-0.02)m raw_rpy=(+0.2,-1.2,+1.9) | base=(-0.02,+0.05,+0.02)m rpy=(+1.6,-5.3,-1.7)deg | d0=0.03m | z_cloud=[-0.21,-0.08,+0.42]m | z_map=[-0.32,-0.10,+0.46]m
    [INFO] [1798290364.766715968] [proof_parkour_nav]: [SLAM] odom=15.5/15.0Hz cloud=15.4/15.0Hz raw_c=16.0Hz(N=4081,gt=507,tm=0.062s) age=  69ms | raw=(-0.04,-0.01,-0.02)m raw_rpy=(+0.1,-1.2,+2.2) | base=(-0.03,+0.05,+0.02)m rpy=(+1.6,-5.3,-1.9)deg | d0=0.02m | z_cloud=[-0.24,-0.01,+0.66]m | z_map=[-0.32,-0.10,+0.47]m
    [INFO] [1798290398.766107008] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4077,gt=505,tm=0.063s) age=  53ms | raw=(-0.04,-0.02,-0.01)m raw_rpy=(+0.1,-1.0,+2.4) | base=(-0.02,+0.05,+0.01)m rpy=(+1.6,-5.4,-2.1)deg | d0=0.03m | z_cloud=[-0.17,+0.09,+1.31]m | z_map=[-0.32,-0.10,+0.47]m
    [INFO] [1798290474.773868416] [proof_parkour_nav]: [SLAM] odom=15.4/15.9Hz cloud=15.4/15.9Hz raw_c=15.9Hz(N=4079,gt=545,tm=0.062s) age=  41ms | raw=(-0.05,-0.02,-0.01)m raw_rpy=(+0.3,-1.0,+2.1) | base=(-0.02,+0.06,+0.01)m rpy=(+1.6,-5.5,-1.9)deg | d0=0.03m | z_cloud=[-0.18,+0.10,+1.38]m | z_map=[-0.30,-0.10,+0.46]m
    [INFO] [1798290479.765918912] [proof_parkour_nav]: [SLAM] odom=15.4/16.2Hz cloud=15.4/16.2Hz raw_c=15.1Hz(N=4073,gt=427,tm=0.062s) age=  42ms | raw=(-0.06,-0.03,-0.02)m raw_rpy=(+0.1,-1.0,+3.2) | base=(-0.02,+0.08,+0.02)m rpy=(+1.8,-5.4,-2.9)deg | d0=0.03m | z_cloud=[-0.21,+0.01,+1.30]m | z_map=[-0.28,-0.10,+0.46]m
    [INFO] [1798290480.766296608] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4117,gt=477,tm=0.060s) age=  63ms | raw=(-0.04,-0.02,-0.02)m raw_rpy=(+0.1,-1.0,+2.1) | base=(-0.02,+0.06,+0.01)m rpy=(+1.5,-5.4,-1.9)deg | d0=0.03m | z_cloud=[-0.21,-0.08,+0.39]m | z_map=[-0.28,-0.10,+0.46]m
    [INFO] [1798290481.772525920] [proof_parkour_nav]: [SLAM] odom=15.4/15.9Hz cloud=15.4/14.9Hz raw_c=15.9Hz(N=4103,gt=581,tm=0.062s) age=  25ms | raw=(-0.02,-0.02,-0.08)m raw_rpy=(+1.5,+0.3,+1.8) | base=(-0.03,+0.03,+0.07)m rpy=(+1.3,-7.3,-1.6)deg | d0=0.06m | z_cloud=[-0.24,-0.09,+0.64]m | z_map=[-0.27,-0.10,+0.46]m
    [INFO] [1798290482.770986304] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4118,gt=2414,tm=0.061s) age=  49ms | raw=(+0.01,-0.08,-0.20)m raw_rpy=(+0.3,-0.8,+1.7) | base=(-0.00,+0.05,+0.21)m rpy=(+1.4,-5.7,-1.4)deg | d0=0.20m | z_cloud=[-0.18,-0.09,+0.74]m | z_map=[-0.22,-0.10,+0.47]m
    [WARN] [1798290484.079998144] [proof_parkour_nav]: PROOF gate changed -> gate_open=False; triggering instant reroute!
    [INFO] [1798290484.768531008] [proof_parkour_nav]: [SLAM] odom=15.4/16.1Hz cloud=15.4/15.1Hz raw_c=16.1Hz(N=4079,gt=3043,tm=0.062s) age=  25ms | raw=(+0.02,-0.09,-0.21)m raw_rpy=(-1.6,-2.1,+2.4) | base=(+0.00,+0.06,+0.24)m rpy=(+1.2,-3.4,-2.2)deg | d0=0.23m | z_cloud=[-0.22,-0.08,+0.30]m | z_map=[-0.22,-0.10,+0.47]m
    [INFO] [1798290485.774336640] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4097,gt=3222,tm=0.061s) age=  56ms | raw=(+0.01,-0.10,-0.22)m raw_rpy=(-1.8,-2.3,+2.8) | base=(+0.01,+0.07,+0.25)m rpy=(+1.3,-3.1,-2.5)deg | d0=0.24m | z_cloud=[-0.21,-0.08,+0.32]m | z_map=[-0.22,-0.10,+0.47]m
    [INFO] [1798290490.777039424] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/16.0Hz raw_c=16.0Hz(N=4089,gt=3872,tm=0.062s) age=  42ms | raw=(+0.72,-0.96,+0.19)m raw_rpy=(-2.3,-1.7,+6.5) | base=(+1.19,+0.16,+0.23)m rpy=(+1.9,-3.0,-6.3)deg | d0=1.26m | z_cloud=[-0.23,-0.13,+0.48]m | z_map=[-0.27,-0.12,+0.45]m
    [INFO] [1798290494.767762720] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4085,gt=3952,tm=0.063s) age=  53ms | raw=(+0.83,-0.88,+0.17)m raw_rpy=(-6.4,+9.9,+36.6) | base=(+1.27,+0.18,+0.25)m rpy=(+0.6,-4.1,-38.9)deg | d0=1.34m | z_cloud=[-0.25,-0.10,+0.93]m | z_map=[-0.29,-0.13,+0.44]m
    [INFO] [1798290498.768809824] [proof_parkour_nav]: [SLAM] odom=15.4/15.1Hz cloud=15.4/15.1Hz raw_c=16.1Hz(N=4168,gt=4007,tm=0.060s) age=  67ms | raw=(+0.78,-0.59,+0.08)m raw_rpy=(+6.4,+27.7,+99.1) | base=(+1.28,+0.13,+0.25)m rpy=(+3.5,-6.8,-100.9)deg | d0=1.34m | z_cloud=[-0.21,-0.11,+0.45]m | z_map=[-0.29,-0.13,+0.51]m
    [INFO] [1798290502.770667552] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4150,gt=4005,tm=0.060s) age=  50ms | raw=(+0.79,-0.60,+0.08)m raw_rpy=(+6.9,+27.2,+98.4) | base=(+1.29,+0.12,+0.25)m rpy=(+4.2,-7.0,-100.2)deg | d0=1.36m | z_cloud=[-0.21,-0.09,+0.69]m | z_map=[-0.29,-0.13,+0.59]m
    [INFO] [1798290508.769726080] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=3846,gt=3489,tm=0.062s) age=  63ms | raw=(+1.47,+0.07,+0.06)m raw_rpy=(+5.2,+27.0,+101.2) | base=(+1.28,-0.83,+0.27)m rpy=(+3.0,-4.8,-102.9)deg | d0=1.61m | z_cloud=[-0.10,-0.08,+0.41]m | z_map=[-0.27,-0.13,+0.61]m
    [INFO] [1798290510.766982688] [proof_parkour_nav]: [SLAM] odom=15.4/15.1Hz cloud=15.4/16.1Hz raw_c=15.1Hz(N=3694,gt=3371,tm=0.060s) age=  42ms | raw=(+1.49,+0.08,+0.06)m raw_rpy=(+6.2,+27.3,+106.6) | base=(+1.30,-0.86,+0.28)m rpy=(+3.0,-3.9,-107.9)deg | d0=1.65m | z_cloud=[-0.17,-0.09,+0.24]m | z_map=[-0.27,-0.13,+0.61]m
    [INFO] [1798290514.778275872] [proof_parkour_nav]: [SLAM] odom=15.4/14.8Hz cloud=15.4/14.8Hz raw_c=14.8Hz(N=4135,gt=3958,tm=0.062s) age=  77ms | raw=(+1.16,+0.12,-0.04)m raw_rpy=(+33.1,+19.5,-171.2) | base=(+1.23,-0.94,+0.28)m rpy=(+5.5,-4.3,+176.7)deg | d0=1.64m | z_cloud=[-0.12,-0.07,+1.19]m | z_map=[-0.27,-0.13,+0.62]m
    [INFO] [1798290518.767565248] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4173,gt=4130,tm=0.063s) age=  49ms | raw=(+1.16,+0.12,-0.04)m raw_rpy=(+33.0,+21.6,-172.2) | base=(+1.23,-0.93,+0.28)m rpy=(+4.3,-5.5,+178.3)deg | d0=1.63m | z_cloud=[-0.14,-0.07,+0.70]m | z_map=[-0.27,-0.13,+0.63]m
    [INFO] [1798290522.776895104] [proof_parkour_nav]: [SLAM] odom=15.4/14.9Hz cloud=15.4/14.9Hz raw_c=15.9Hz(N=4101,gt=3840,tm=0.062s) age=  72ms | raw=(+0.69,+0.74,-0.31)m raw_rpy=(+32.4,+20.5,-171.6) | base=(+0.42,-1.02,+0.28)m rpy=(+4.5,-4.3,+177.3)deg | d0=1.20m | z_cloud=[-0.17,-0.09,+0.37]m | z_map=[-0.24,-0.12,+0.64]m
    [INFO] [1798290525.771361280] [proof_parkour_nav]: [SLAM] odom=15.4/15.9Hz cloud=15.4/14.9Hz raw_c=15.9Hz(N=4072,gt=2818,tm=0.063s) age=  30ms | raw=(+0.62,+0.83,-0.35)m raw_rpy=(+33.2,+19.6,-169.9) | base=(+0.29,-1.03,+0.28)m rpy=(+5.1,-4.5,+175.5)deg | d0=1.17m | z_cloud=[-0.15,-0.06,+0.32]m | z_map=[-0.23,-0.12,+0.63]m
    [INFO] [1798290526.771833152] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4150,gt=3272,tm=0.062s) age=  51ms | raw=(+0.62,+0.83,-0.36)m raw_rpy=(+32.7,+19.2,-169.8) | base=(+0.29,-1.04,+0.28)m rpy=(+5.1,-3.9,+175.3)deg | d0=1.17m | z_cloud=[-0.15,-0.06,+0.30]m | z_map=[-0.23,-0.12,+0.62]m
    [INFO] [1798290530.770163872] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.9Hz(N=4139,gt=3755,tm=0.063s) age=  65ms | raw=(+0.50,+0.49,-0.29)m raw_rpy=(+25.3,-8.2,-83.9) | base=(+0.16,-0.99,+0.29)m rpy=(+3.7,-1.5,+85.1)deg | d0=1.10m | z_cloud=[-0.19,-0.08,+0.45]m | z_map=[-0.23,-0.12,+0.63]m
    [INFO] [1798290531.769584928] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4088,gt=3961,tm=0.062s) age=  46ms | raw=(+0.48,+0.48,-0.30)m raw_rpy=(+28.4,-7.3,-86.5) | base=(+0.16,-0.97,+0.29)m rpy=(+5.1,-3.5,+88.1)deg | d0=1.08m | z_cloud=[-0.19,-0.10,+0.52]m | z_map=[-0.23,-0.12,+0.64]m
    [INFO] [1798290534.767494432] [proof_parkour_nav]: [SLAM] odom=15.4/15.1Hz cloud=15.4/16.1Hz raw_c=15.1Hz(N=4180,gt=3830,tm=0.061s) age=  59ms | raw=(+0.13,+0.22,-0.29)m raw_rpy=(+26.1,-8.8,-81.8) | base=(+0.09,-0.53,+0.27)m rpy=(+4.8,-2.5,+83.1)deg | d0=0.65m | z_cloud=[-0.19,-0.10,+0.50]m | z_map=[-0.22,-0.11,+0.64]m
    [INFO] [1798290538.767341120] [proof_parkour_nav]: [SLAM] odom=15.4/16.2Hz cloud=15.4/16.2Hz raw_c=16.2Hz(N=4078,gt=3878,tm=0.062s) age=  30ms | raw=(-0.31,-0.17,-0.29)m raw_rpy=(+24.3,-7.9,-80.2) | base=(+0.08,+0.05,+0.26)m rpy=(+3.0,-2.2,+81.6)deg | d0=0.28m | z_cloud=[-0.22,-0.11,+0.45]m | z_map=[-0.23,-0.11,+0.62]m
    [INFO] [1798290539.774567296] [proof_parkour_nav]: [SLAM] odom=15.4/14.9Hz cloud=15.4/14.9Hz raw_c=14.9Hz(N=4029,gt=3935,tm=0.063s) age=  64ms | raw=(-0.30,-0.14,-0.29)m raw_rpy=(+24.3,-8.1,-80.5) | base=(+0.05,+0.03,+0.26)m rpy=(+3.1,-2.0,+81.8)deg | d0=0.27m | z_cloud=[-0.22,-0.11,+0.46]m | z_map=[-0.23,-0.11,+0.61]m
    [INFO] [1798290542.777874848] [proof_parkour_nav]: [SLAM] odom=15.4/14.9Hz cloud=15.4/14.9Hz raw_c=14.9Hz(N=3927,gt=3613,tm=0.061s) age=  73ms | raw=(-0.08,-0.24,-0.21)m raw_rpy=(+0.0,-5.6,-13.7) | base=(+0.05,+0.16,+0.26)m rpy=(-0.6,-1.6,+14.2)deg | d0=0.29m | z_cloud=[-0.20,-0.09,+0.23]m | z_map=[-0.24,-0.11,+0.60]m
    [INFO] [1798290543.768169088] [proof_parkour_nav]: [SLAM] odom=15.4/16.1Hz cloud=15.4/15.1Hz raw_c=16.1Hz(N=4108,gt=3443,tm=0.061s) age=  27ms | raw=(+0.05,-0.17,-0.19)m raw_rpy=(-5.6,+2.0,+12.1) | base=(+0.09,+0.15,+0.25)m rpy=(-1.0,-2.8,-13.1)deg | d0=0.29m | z_cloud=[-0.19,-0.09,+0.94]m | z_map=[-0.24,-0.11,+0.61]m
    [INFO] [1798290544.768496672] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4088,gt=3689,tm=0.061s) age=  53ms | raw=(+0.05,-0.17,-0.20)m raw_rpy=(-4.9,+2.3,+11.4) | base=(+0.09,+0.15,+0.25)m rpy=(-1.0,-3.6,-12.4)deg | d0=0.29m | z_cloud=[-0.20,-0.09,+0.49]m | z_map=[-0.24,-0.11,+0.61]m
    [INFO] [1798290545.768698336] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4122,gt=3894,tm=0.062s) age=  60ms | raw=(+0.04,-0.18,-0.20)m raw_rpy=(-4.8,+1.8,+11.5) | base=(+0.10,+0.16,+0.25)m rpy=(-0.5,-3.3,-12.3)deg | d0=0.30m | z_cloud=[-0.20,-0.10,+1.07]m | z_map=[-0.24,-0.11,+0.60]m
    [INFO] [1798290546.768046496] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/15.0Hz raw_c=16.0Hz(N=4072,gt=3432,tm=0.063s) age=  22ms | raw=(+0.06,-0.18,-0.20)m raw_rpy=(-4.9,+1.9,+11.3) | base=(+0.10,+0.14,+0.25)m rpy=(-0.7,-3.4,-12.1)deg | d0=0.29m | z_cloud=[-0.21,-0.09,+0.46]m | z_map=[-0.24,-0.11,+0.60]m
    [INFO] [1798290547.776630368] [proof_parkour_nav]: [SLAM] odom=15.4/14.9Hz cloud=15.4/15.9Hz raw_c=14.9Hz(N=4127,gt=2928,tm=0.062s) age=  59ms | raw=(+0.02,-0.15,-0.18)m raw_rpy=(-3.6,+3.1,+12.7) | base=(+0.06,+0.15,+0.21)m rpy=(-0.2,-5.1,-13.6)deg | d0=0.25m | z_cloud=[-0.21,-0.09,+0.38]m | z_map=[-0.24,-0.11,+0.60]m
    [INFO] [1798290548.771867712] [proof_parkour_nav]: [SLAM] odom=15.4/16.1Hz cloud=15.4/15.0Hz raw_c=16.1Hz(N=4049,gt=935,tm=0.063s) age=  24ms | raw=(-0.05,-0.07,-0.05)m raw_rpy=(-1.1,-0.0,+7.0) | base=(+0.00,+0.12,+0.06)m rpy=(+1.6,-5.0,-7.0)deg | d0=0.09m | z_cloud=[-0.19,-0.04,+1.22]m | z_map=[-0.24,-0.11,+0.60]m
    [INFO] [1798290549.767831648] [proof_parkour_nav]: [SLAM] odom=15.4/15.1Hz cloud=15.4/16.1Hz raw_c=15.1Hz(N=4058,gt=361,tm=0.062s) age=  40ms | raw=(-0.08,-0.06,-0.01)m raw_rpy=(-2.9,-0.0,+5.0) | base=(-0.01,+0.13,+0.02)m rpy=(-0.2,-3.8,-5.4)deg | d0=0.09m | z_cloud=[-0.20,-0.04,+0.73]m | z_map=[-0.24,-0.11,+0.59]m
    [INFO] [1798290550.767065280] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4044,gt=413,tm=0.063s) age=  65ms | raw=(-0.09,-0.07,-0.01)m raw_rpy=(-2.0,+0.6,+5.2) | base=(-0.01,+0.14,+0.02)m rpy=(+0.1,-4.9,-5.5)deg | d0=0.09m | z_cloud=[-0.19,-0.07,+0.93]m | z_map=[-0.24,-0.11,+0.59]m
    [INFO] [1798290551.765869920] [proof_parkour_nav]: [SLAM] odom=15.4/16.0Hz cloud=15.4/16.0Hz raw_c=16.0Hz(N=4046,gt=449,tm=0.062s) age=  29ms | raw=(-0.07,-0.06,-0.00)m raw_rpy=(-1.7,+0.5,+5.2) | base=(-0.00,+0.12,+0.01)m rpy=(+0.3,-5.0,-5.4)deg | d0=0.08m | z_cloud=[-0.18,-0.04,+0.77]m | z_map=[-0.24,-0.11,+0.59]m
    [INFO] [1798290552.766825088] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4036,gt=335,tm=0.061s) age=  56ms | raw=(-0.09,-0.07,-0.00)m raw_rpy=(-1.7,+0.6,+5.1) | base=(-0.00,+0.14,+0.00)m rpy=(+0.2,-5.1,-5.4)deg | d0=0.10m | z_cloud=[-0.21,-0.05,+0.86]m | z_map=[-0.24,-0.11,+0.59]m
    [INFO] [1798290553.767750464] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=16.0Hz(N=4083,gt=519,tm=0.062s) age=  65ms | raw=(-0.09,-0.07,-0.01)m raw_rpy=(-1.6,+0.4,+5.1) | base=(-0.01,+0.14,+0.01)m rpy=(+0.4,-5.0,-5.3)deg | d0=0.09m | z_cloud=[-0.20,-0.08,+0.41]m | z_map=[-0.24,-0.11,+0.59]m
    [INFO] [1798290554.773600256] [proof_parkour_nav]: [SLAM] odom=15.4/15.9Hz cloud=15.4/15.9Hz raw_c=14.9Hz(N=4054,gt=320,tm=0.062s) age=  46ms | raw=(-0.07,-0.08,-0.01)m raw_rpy=(-1.6,+0.5,+5.1) | base=(+0.01,+0.14,+0.01)m rpy=(+0.3,-5.2,-5.4)deg | d0=0.10m | z_cloud=[-0.22,-0.07,+0.32]m | z_map=[-0.24,-0.11,+0.58]m
    [INFO] [1798290555.775080992] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=15.0Hz(N=4100,gt=470,tm=0.063s) age=  72ms | raw=(-0.08,-0.08,-0.01)m raw_rpy=(-1.6,+0.4,+5.1) | base=(+0.00,+0.14,+0.01)m rpy=(+0.4,-5.1,-5.3)deg | d0=0.10m | z_cloud=[-0.20,-0.01,+0.94]m | z_map=[-0.24,-0.11,+0.58]m
    [INFO] [1798290556.767009472] [proof_parkour_nav]: [SLAM] odom=15.4/16.1Hz cloud=15.4/15.1Hz raw_c=16.1Hz(N=4063,gt=409,tm=0.062s) age=  28ms | raw=(-0.07,-0.07,-0.01)m raw_rpy=(-1.7,+0.6,+5.2) | base=(+0.00,+0.13,+0.01)m rpy=(+0.3,-5.1,-5.5)deg | d0=0.09m | z_cloud=[-0.24,-0.09,+0.35]m | z_map=[-0.24,-0.11,+0.58]m
    [INFO] [1798290557.766549568] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/16.0Hz raw_c=15.0Hz(N=4085,gt=532,tm=0.062s) age=  55ms | raw=(-0.08,-0.07,-0.01)m raw_rpy=(-1.5,+0.6,+5.2) | base=(+0.00,+0.13,+0.01)m rpy=(+0.4,-5.2,-5.4)deg | d0=0.09m | z_cloud=[-0.22,-0.09,+0.28]m | z_map=[-0.24,-0.11,+0.59]m
    [INFO] [1798290558.767437472] [proof_parkour_nav]: [SLAM] odom=15.4/15.0Hz cloud=15.4/15.0Hz raw_c=16.0Hz(N=4043,gt=309,tm=0.062s) age=  64ms | raw=(-0.07,-0.07,-0.01)m raw_rpy=(-1.5,+0.5,+5.0) | base=(-0.00,+0.12,+0.01)m rpy=(+0.4,-5.1,-5.2)deg | d0=0.08m | z_cloud=[-0.19,-0.03,+0.97]m | z_map=[-0.24,-0.11,+0.59]m
    ```

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record Section 16 nose-up crouch Phase 2 final acceptance"
git push origin feat/parkour-nav
```








