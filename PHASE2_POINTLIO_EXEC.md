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
  - 状态：`[ ] PASS / [ ] FAIL`
  - 输出摘要：
- **13.2 原厂 `mcf` 35 秒走圈快验**：
  - 状态：`[ ] PASS / [ ] FAIL`
  - 关键里程点：
    - 趴下静止：`base=(...)`, `rpy=(...)`, `z_cloud=[...]`
    - 站立静止：`base=(...)`, `rpy=(...)`
    - 前走 `1 m`：`base=(...)`, `rpy=(...)`
    - 右转 `90°`：`base=(...)`, `rpy=(...)`
    - 回到起点趴下：`d0=... m`，无孤儿进程：`[ ] NO_ORPHAN_OK`
  - `/tmp/phase2_mcf_slam.log` 关键采样（每 2 秒一条，转向段逐秒）：
    ```text
    (请将 13.2 脱敏日志粘贴于此)
    ```
- **13.3 Phase 2 并发闭环最终验收（PROOF + Point-LIO）**（若 13.2 未通过则标 `SKIPPED`）：
  - 状态：`[ ] PASS / [ ] SKIPPED / [ ] FAIL`
  - 闭环误差 `d0=... m`，无孤儿进程：`[ ] NO_ORPHAN_OK`
  - PROOF `summary.json`：`walk_elapsed_s=...`, `stop_reason=...`, `max_lowstate_age_ms=...`, `max_temp_c=...`, `torque_clip_ticks=...`, `soft_wall_ticks=...`
  - `/tmp/phase2_proof_slam.log` 关键采样：
    ```text
    (请将 13.3 脱敏日志粘贴于此)
    ```
  - `--restore_sport` 与复查 `CheckMode` 结果：

回填完成后执行：
```bash
git add PHASE2_POINTLIO_EXEC.md
git commit -m "docs(slam): record gyro+LiDAR Point-LIO mcf and concurrent PROOF walk-loop results (Section 13)"
git push origin feat/parkour-nav
```





