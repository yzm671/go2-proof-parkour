# PROOF Go2 EDU 复现指南

[GitHub 仓库](https://github.com/yzm671/go2-proof-parkour) · [训练与评估记录](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/REPRO_NOTES.md) · [真机部署说明](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/DEPLOY_GO2_SIM2REAL.md) · [四轮实机日志](https://github.com/yzm671/go2-proof-parkour/tree/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs) · [仿真视频](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/assets/proof-student-viser.mp4)

[训练与导出](#训练与导出) · [接线与网络](#接线与网络) · [相机标定](#相机安装与标定) · [实机操作](#实机部署顺序) · [实机日志](#实机日志) · [效果视频](#效果视频)

本项目将 PROOF 的视觉策略部署到搭载 RealSense D435i 的 Unitree Go2 EDU。**只想复现实机运行，直接从[接线与网络](#接线与网络)开始。** 仓库已包含推理用的 ONNX 模型，无需先训练。所有命令均从公开仓库出发，电脑端只需 SSH 客户端。

## GitHub 资料索引

| 想做什么 | 公开入口 | 里面有什么 |
|---|---|---|
| 了解方法 | [原作者项目](https://syw-robotics.github.io/proof-loco/) · [上游代码](https://github.com/syw-robotics/proof-loco) · [本仓库复现笔记](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/REPRO_NOTES.md) | PROOF 方法、Go2 复现配置及仿真评估 |
| 配置训练环境 | [安装脚本](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/ops/setup_env.sh) · [环境变量](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/ops/env.sh) | Python 3.12、Isaac Lab、LocoLab、Z-RL |
| 了解训练任务 | [Go2 任务配置](https://github.com/yzm671/go2-proof-parkour/tree/3386367062a3807f39a81a71376427e2aa5ea144/source/proof_parkour/proof_parkour/tasks/locomotion/parkour/config/go2_parkour) · [视觉环境](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/source/proof_parkour/proof_parkour/tasks/locomotion/parkour/config/proof_vision_parkour_env_cfg.py) · [Go2 机器人模型](https://github.com/yzm671/go2-proof-parkour/tree/3386367062a3807f39a81a71376427e2aa5ea144/source/proof_parkour/proof_parkour/assets/robots/unitree/Go2) | 观测、动作、奖励、相机配置与 URDF |
| 训练与蒸馏 | [分阶段命令](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/ops/run_proof_stage.sh) · [训练入口](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/z_rl/train.py) · [RSSM 学生网络](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/source/z_rl_proof/proof_rl/models/proof_gate_student_rssm_model.py) · [蒸馏算法](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/source/z_rl_proof/proof_rl/algorithms/proof_gate_distillation.py) | 高度图教师预训练、跑酷续训、深度视觉学生蒸馏 |
| 评估与导出 | [教师评估](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/ops/eval_teacher_ckpts.py) · [学生评估](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/ops/eval_student_ckpts.py) · [ONNX 导出](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/source/z_rl_proof/proof_rl/models/export/student_export.py) · [一致性检查](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/ops/verify_student_onnx.py) | 选取检查点，比较 PyTorch 与 ONNX 输出 |
| 直接使用模型 | [8000 主模型](https://github.com/yzm671/go2-proof-parkour/tree/3386367062a3807f39a81a71376427e2aa5ea144/deploy/models/student_rssm_30deg_model_8000) · [9999 备用模型](https://github.com/yzm671/go2-proof-parkour/tree/3386367062a3807f39a81a71376427e2aa5ea144/deploy/models/student_rssm_30deg_model_9999) · [8000 接口定义](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/deploy/models/student_rssm_30deg_model_8000/model_info.json) | 每套含 `actor.onnx`、`depth_encoder.onnx` 和 `model_info.json`。四轮实机均使用 8000 |
| 仿真和录制 | [策略回放](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/z_rl/play.py) · [训练视频渲染](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/scripts/ops/render_policy_video.py) · [MuJoCo 验证](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/deploy/sim2sim_mujoco.py) | 训练检查点回放、离线 ONNX 仿真及录屏 |
| 标定与部署 | [D435i 只读标定](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/deploy/calibrate_d435i_readonly.py) · [ONNX 控制器](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/deploy/proof_onnx_controller.py) · [Go2 实机入口](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/deploy/go2_proof_deploy.py) | 相机安装检查、深度预处理和原厂手柄控制 |
| 查看实机记录 | [四轮原始记录](https://github.com/yzm671/go2-proof-parkour/tree/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs) · [逐轮摘要与数据文件](#实机日志) | 空跑、盲走、视觉遮挡、单级台阶 |

### 效果视频

| 来源 | 链接 | 内容 |
|---|---|---|
| 本仓库 | [Viser 仿真视频](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/assets/proof-student-viser.mp4) · [下载 MP4](https://raw.githubusercontent.com/yzm671/go2-proof-parkour/3386367062a3807f39a81a71376427e2aa5ea144/assets/proof-student-viser.mp4) | 约 85 秒，展示仿真中的学生策略越障 |
| 仓库 README | [Train & Play 演示附件](https://github.com/user-attachments/assets/e9bedff1-a38e-41ad-8b9a-14969fff6c33) · [附件所在位置](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/README.md#L97-L102) | README 的 Train & Play 小节所附视频 |
| PROOF 原作者 | [交互演示](https://syw-robotics.github.io/proof-loco/#interactive-demo) · [仿真片段](https://syw-robotics.github.io/proof-loco/#simulation-results) · [真机片段](https://syw-robotics.github.io/proof-loco/#real-world-videos) · [失败案例](https://syw-robotics.github.io/proof-loco/#failure-cases) | 原作者的演示与实验 |

本仓库的四轮 Go2 实机归档包含数据文件，未附对应的现场录像。上表视频不能用于确认这四轮的实机表现。

### 复现时选择哪个版本

| 用途 | 对应版本 | 关键差别 |
|---|---|---|
| 对照四轮实机日志 | [实测代码 `2cd4578`](https://github.com/yzm671/go2-proof-parkour/tree/2cd45789bc4e655a964199cee0699d4cad0a5b68) · [当时的操作手册](https://github.com/yzm671/go2-proof-parkour/blob/2cd45789bc4e655a964199cee0699d4cad0a5b68/SIM2REAL_RUNBOOK.md) | 视觉命令为 `--max_vx 0.80`。下文按这个版本和步骤编号复现 |
| 阅读合并后的说明 | [主分支快照 `3386367`](https://github.com/yzm671/go2-proof-parkour/tree/3386367062a3807f39a81a71376427e2aa5ea144) · [部署手册](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/DEPLOY_GO2_SIM2REAL.md) · [版本差异](https://github.com/yzm671/go2-proof-parkour/commit/3386367062a3807f39a81a71376427e2aa5ea144) | 部署说明已合并，步骤重新编号，视觉示例为 `--max_vx 0.85`。该提交还区分了日志中的倾角峰值与阈值 |

## 训练与导出

训练使用带 NVIDIA GPU 的 Linux 电脑。部署使用 Jetson 的独立 Python 环境。公开仓库提供训练代码和导出的 ONNX 权重，未随上述主分支快照提供训练用的 `.pt` 检查点或完整 TensorBoard 日志。

以下命令在训练机执行。先准备 Git、NVIDIA 驱动和 [uv](https://docs.astral.sh/uv/getting-started/installation/)。安装脚本会在仓库的上级目录创建 `runtime`、`logs` 和 `tmp`，并拉取外部依赖。外部依赖的提交没有全部固定。

```bash
mkdir -p ~/proof-training
cd ~/proof-training
git clone https://github.com/yzm671/go2-proof-parkour.git repo
cd repo
git checkout --detach 3386367062a3807f39a81a71376427e2aa5ea144
bash scripts/ops/setup_env.sh
source ../env.sh
```

在仓库根目录依次完成下列阶段。第二阶段续训前确认选中第一阶段的教师检查点。把示例中的两个 `.pt` 路径换成实际生成的文件。

```bash
bash scripts/ops/run_proof_stage.sh stage1_teacher_pretrain
bash scripts/ops/run_proof_stage.sh stage2_teacher_parkour
```

```bash
TEACHER=/path/to/teacher/model_9999.pt
bash scripts/ops/run_proof_stage.sh stage3_student_rssm "$TEACHER"
```

```bash
STUDENT=/path/to/student/model_8000.pt
bash scripts/ops/run_proof_stage.sh export_student \
  Proof-Vision-Parkour-RSSM-Distill-Go2-Play "$STUDENT"
```

[复现笔记](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/REPRO_NOTES.md)记录了教师预训练 1,500 次、跑酷续训 8,500 次，再蒸馏 RSSM 学生 10,000 次。教师的 `model_9999.pt` 用于蒸馏，学生的 `model_8000.pt` 用于导出实机模型。仓库里的 **9999 备用模型**也来自学生网络。

## 接线与网络

电脑可以使用 Linux、macOS 或 Windows。以下给出 Windows + WSL2 的接线示例，已有 SSH 客户端的读者可直接连接 Jetson。

```text
电脑（SSH 客户端）
    │  专用 USB 网卡 → 网线 → Go2 背部拓展口
    │  SSH
    └─ Jetson  192.168.123.18
          ├─ USB 3.x ← D435i 深度相机
          └─ eth10   ↔ Go2 机身控制板 192.168.123.161
```

相机采集、ONNX 推理和电机控制都在 Jetson 上运行。电脑用 SSH 打开机载终端。D435i 的 USB 线接 Jetson，电脑端无需转接相机或通过网线转发深度图。

| 项目 | 示例配置，按现场设备替换 |
|---|---|
| Windows 专用有线网卡 | 手动 IPv4 `192.168.123.99`，掩码 `255.255.255.0`，不填默认网关 |
| WSL2 | Ubuntu-22.04，[镜像网络](https://learn.microsoft.com/en-us/windows/wsl/networking)，直连接口 `eth2` |
| Jetson | `unitree@192.168.123.18`，连接机身的接口为 `eth10` |
| 机载项目目录 | `~/go2-proof-parkour-2cd4578`，由下一节的克隆命令创建 |

需要 WSL 的 Windows 用户可在管理员 PowerShell 用 `wsl --install -d Ubuntu-22.04` 安装。若使用镜像网络，在 Windows 用户目录的 `.wslconfig` 中设置 `[wsl2]` 下的 `networkingMode=mirrored`，首次配置后重启 WSL。只给专用网卡设置静态地址，同网段设备的地址不能重复。

**在 WSL 或 Linux 终端检查直连并登录。** 其他 SSH 客户端直接使用第三条命令。请使用设备所有者分配的账号和实际地址。

```bash
ip -4 route get 192.168.123.18
ping -c 3 192.168.123.18
ssh unitree@192.168.123.18
```

镜像网络下的示例路由为 `dev eth2 src 192.168.123.99`。首次登录核实主机指纹，密码在 SSH 窗口输入。若网卡变成 `169.254.x.x` 或路由走 Wi-Fi，先检查网线和专用网卡的 IPv4 设置。

**登录 Jetson 后检查机身接口和相机。**

```bash
ip -4 route get 192.168.123.161
lsusb
lsusb -t
```

查看路由中的 `dev`。示例为 `eth10`，下文的 `--iface` 和 `--go2_iface` 以及 `ChannelFactoryInitialize` 都用它。换设备时按实际接口替换。D435i 对应的深度设备应连接在 USB 3.x 上，常见速率显示为 `5000M`。

## Jetson 环境与模型

从这里到实机测试结束，Bash 命令均在 Jetson 的 SSH 终端执行。若已安装相同版本，可跳到[加载运行环境](#加载运行环境)。

### 新机安装

以下为联网安装示例，适用 Linux ARM64、Python 3.8。先用 `uname -m` 和 `python3 -V` 核对。其他 Python 版本需选择对应的依赖包。

```bash
sudo apt update
sudo apt install -y git cmake build-essential python3-dev python3-venv usbutils libgl1 libglib2.0-0
cd ~
git clone https://github.com/yzm671/go2-proof-parkour.git go2-proof-parkour-2cd4578
cd ~/go2-proof-parkour-2cd4578
git checkout --detach 2cd45789bc4e655a964199cee0699d4cad0a5b68
python3 -m venv .venv
```

示例安装目录为 `~/cyclonedds_ws/install/cyclonedds`。已有该安装且能加载 `libddsc.so` 时跳过编译。缺少时按 [宇树 SDK2 Python 安装说明](https://github.com/unitreerobotics/unitree_sdk2_python#installation) 准备 Cyclone DDS。

```bash
mkdir -p ~/cyclonedds_ws
cd ~/cyclonedds_ws
git clone -b releases/0.10.x https://github.com/eclipse-cyclonedds/cyclonedds.git
cmake -S cyclonedds -B build -DCMAKE_INSTALL_PREFIX="$HOME/cyclonedds_ws/install/cyclonedds"
cmake --build build --target install -j2
```

### 加载运行环境

每次打开新的 SSH 终端都执行这一组命令。若设备已有不同的 Cyclone DDS 安装目录，相应调整 `CYCLONEDDS_HOME`。

```bash
cd ~/go2-proof-parkour-2cd4578
source .venv/bin/activate
export CYCLONEDDS_HOME="$HOME/cyclonedds_ws/install/cyclonedds"
export LD_LIBRARY_PATH="$CYCLONEDDS_HOME/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
```

**首次安装 Python 依赖。** 下面是 Python 3.8 的版本组合示例。实机日志没有锁定完整依赖版本，不能据此确认现场 ONNX Runtime 的小版本。若此虚拟环境中已装好宇树 SDK，可跳过最后两行。

```bash
python3 -m pip install -U pip setuptools wheel
python3 -m pip install numpy==1.24.4 onnxruntime==1.18.1 opencv-python==4.10.0.84 pyrealsense2==2.55.1.6486
python3 -m pip install cyclonedds==0.10.2
git clone https://github.com/unitreerobotics/unitree_sdk2_python.git ~/unitree_sdk2_python
python3 -m pip install -e ~/unitree_sdk2_python
```

检查 Python 依赖、宇树 SDK 的 ARM64 动态库和相机枚举。相机列表为空时，检查 [RealSense 的 Jetson 安装与 USB 权限](https://github.com/realsenseai/librealsense/blob/master/doc/installation_jetson.md) 和 USB 线。

```bash
python3 - <<'PY'
import numpy, cv2, onnxruntime, pyrealsense2 as rs
from unitree_sdk2py.utils.crc import CRC
CRC()
print(numpy.__version__, cv2.__version__, onnxruntime.__version__)
for dev in rs.context().query_devices():
    print(dev.get_info(rs.camera_info.name), dev.get_info(rs.camera_info.usb_type_descriptor))
PY
```

### Step 0　离线自检

```bash
python3 deploy/go2_proof_deploy.py --self_test
sha256sum deploy/models/student_rssm_30deg_model_8000/*.onnx
```

自检应显示 `GO2 PROOF DEPLOY SELF-TEST (10/10 SCENARIOS): PASS`。四轮实机日志中记录的模型 SHA-256 如下。

| 文件 | SHA-256 |
|---|---|
| `actor.onnx` | `de3e5cc91abaa9a5effdb68d4e157db2a2435a4b48a223d1ad80fc1a9171b206` |
| `depth_encoder.onnx` | `02d893855c616c559595980c569359672e8329802f5e9ce1d9999d7a3dd50cb3` |

10 项自检覆盖控制逻辑、按键解析和记录器。另按 [实测版部署文档的 Step 0](https://github.com/yzm671/go2-proof-parkour/blob/2cd45789bc4e655a964199cee0699d4cad0a5b68/DEPLOY_GO2_SIM2REAL.md) 运行离线 ONNX 冒烟测试，用 0.9 m 的模拟深度检查视觉门控开启，再输入全零深度检查门控关闭。预期输出为 `OFFLINE ONNX CONTROLLER SMOKE TEST: PASS`。

## 相机安装与标定

### 安装与采集

1. 断电安装。使用 Go2 原厂头顶可调支架，相机正装居中，去掉运输保护膜，光轴先向下约 30°。固定 USB 线，避免线缆牵拉改变角度。
2. 保持原厂控制，让 Go2 在平整地面四脚站稳，前方约 2 m 清空。站立测外参。趴下时的离地高度不能代替站立数据。
3. 确定机身坐标原点 `base` 到地面的垂直高度。现场用四足静止接触时的关节反馈和正运动学估算，四腿结果为 345.4、347.7、349.9、352.6 mm，取平均约 348.9 mm。标定时需手动传入这个高度。换机器或站姿要重新测量，可量前后左右四个髋关节轴心离地高度取平均作近似。
4. 关闭其他占用相机的程序。在 Jetson 项目根目录执行以下只读命令。把 `0.3489` 换成本次的机身高度，单位为米。

```bash
python3 deploy/calibrate_d435i_readonly.py \
  --go2_iface eth10 --base_height_m 0.3489 \
  --width 424 --height 240 --fps 30 --samples 60
```

脚本从 `rt/lowstate` 读取机身 IMU，将深度点反投影到三维，用 RANSAC 拟合地面，输出相机离地高度、俯仰角、横滚角和帧间隔。若提示没有收到机身 IMU，暂不采用相对机身的角度。调整支架后，固定螺丝再以相同站姿复测。

### 站立标定对照

训练标称值来自 [8000 模型配置](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/deploy/models/student_rssm_30deg_model_8000/model_info.json)，实测参考见[部署手册第 2.1 节](https://github.com/yzm671/go2-proof-parkour/blob/3386367062a3807f39a81a71376427e2aa5ea144/DEPLOY_GO2_SIM2REAL.md)。

| 项目 | 实机样例 | 对照 |
|---|---|---|
| 深度流 | USB 3.2，424 × 240，Z16，30 Hz | 帧间隔中位数 33.4 ms，P99 40.1 ms |
| 深度内参 | fx = fy = 211.8，cx = 213.2，cy = 120.0 | 深度单位 0.001 m |
| 地面拟合 | 内点 88.3%，光心离地 419 mm | 机身原点离地约 348.9 mm |
| 相对机身下俯角 | 33.26° | 训练范围 24°–36° |
| 相对机身横滚角 | −0.96° | 训练范围 ±2° |
| 相对机身 Z | 约 62 mm | 训练标称 89 mm，范围 81–97 mm，本次低于范围 |
| X、Y、偏航角 | 334 mm、向左 17 mm、0° | 沿用标称值，未独立实测 |
| 近距遮挡比例 | 0.00% | 站立时，预处理后 23 × 44 图像 |

**复测时有两处差异。** 早期标定工具结合了机身姿态修正高度。仓库的 [只读脚本](https://github.com/yzm671/go2-proof-parkour/blob/2cd45789bc4e655a964199cee0699d4cad0a5b68/deploy/calibrate_d435i_readonly.py) 使用运行脚本设备的 USB，这里在 Jetson 上采集。

- 现场计算考虑了机身略抬头和相机位于机身前方的影响。设 `(a,b,c) = −proj_g` 为机身系的竖直向上单位向量，使用 `Z = (光心离地高度 − base 离地高度 − aX − bY) / c`。当前脚本直接相减，同一组记录得到约 70.1 mm。两种结果均低于 81 mm。
- 两版脚本对地面法向量的俯仰符号处理不同。现场按下俯为正，地面拟合下俯 31.99°，机身下俯 −1.27°，相对下俯约 33.26°。若当前脚本显示相反符号，先核对光轴方向和机身 IMU，不能只按正负号调整支架。

程序把代码内预设的 `calibrated_mount` 写入每轮日志。更换支架后，这一字段不会自动更新。模型实际读取预处理后的深度图，程序没有按这些参数在线校正相机位置。

### 遮挡与恢复

外参采集结束后，让 Go2 在原厂控制下平稳趴下。以下命令使用真实深度和模拟关节状态，不发送电机指令。此时只看第 4 段门控输出。

```bash
python3 deploy/calibrate_d435i_readonly.py \
  --dry_run_onnx deploy/models/student_rssm_30deg_model_8000 \
  --dry_run_seconds 20
```

先保持无遮挡，等出现 `GATE=OPEN`，再从关节活动范围外用长柄不透明挡板覆盖整排镜头约 3 秒，随后移开。观察 `OPEN → CLOSED → OPEN`。如需测量响应延迟，需另外记录挡板开始遮挡和移开的时刻。

## 实机部署顺序

先[加载运行环境](#加载运行环境)，在 Jetson 项目根目录执行。手柄由[仓库原版程序](https://github.com/yzm671/go2-proof-parkour/blob/2cd45789bc4e655a964199cee0699d4cad0a5b68/deploy/go2_proof_deploy.py)读取。每次只启动一条命令，等前一个进程退出后再进入下一步。

### Step 1　空跑联调

```bash
python3 deploy/go2_proof_deploy.py --iface eth10 --dry_run --auto_start
```

保持 Go2 趴稳。确认 `rt/lowstate connected`、`D435i stream active`、持续显示 `[50Hz] VISION`，且 `ls` 小于 30 ms。确认原厂手柄不会让机身移动后，轻推左右摇杆检查 `cmd` 三个分量，再回中。用 `Ctrl+C` 结束。此命令不发布电机指令，原厂控制仍有效。

### Step 2　盲走平地

从本步起会驱动电机。启动前让 Go2 在空旷平地趴稳，手柄按键松开、摇杆回中，确认防坠、现场监护、独立急停及原厂恢复手段就绪。只运行一个控制进程，保持网线连接并留足余量。

```bash
python3 deploy/go2_proof_deploy.py \
  --iface eth10 --release_sport --blind_only \
  --max_vx 0.60 --lowstate_timeout 0.30
```

1. 启动时程序立即请求释放原厂运动服务。核对 `[MSC]` 查询成功，且 `ReleaseMode() -> code=0` 或已确认原厂模式为空。查询或释放失败时，即使看到 `WAIT_START` 也不要起立。可参考[宇树低层控制示例](https://github.com/unitreerobotics/unitree_sdk2/blob/main/example/go2/go2_stand_example.cpp)。
2. `WAIT_START` 阶段已在发送被动阻尼。按手柄 **Start** 一次起立。终端回车也会起立，勿重复按回车。约 3.8 秒后进入 `WALK`。
3. 左杆前后控制前进后退，左杆左右控制横移，右杆左右控制转向。按手册在平地分项测试。盲走显示 `BLIND_FALLBACK` 属于预期。
4. 正常结束时回中，在完整支撑面上单按 **B** 至少 0.1 秒，等约 2 秒趴稳并退出。**L2 + B** 或 **Ctrl+C** 请求紧急阻尼，机身可能失去支撑。B 仅在 `WALK` 阶段触发受控趴下。

### Step 3　视觉平地与遮挡

```bash
python3 deploy/go2_proof_deploy.py \
  --iface eth10 --release_sport \
  --onnx_dir deploy/models/student_rssm_30deg_model_8000 \
  --max_vx 0.80 --ood_max_vx 0.55 --lowstate_timeout 0.30
```

确认原厂控制已释放且显示 `D435i stream active`，在 `WAIT_START` 按 **Start**。先在平地观察约 20 秒，确认 `VISION` 稳定。摇杆回中、机身稳定后，从安全距离用挡板做遮挡与移开测试。观察 `VISION → BLIND_FALLBACK → VISION`。结束后按 **B** 趴下。

策略循环目标为 50 Hz，深度编码目标为 20 Hz。视觉门控连续关闭约 0.5 秒后，前进指令上限降为 0.55 m/s，盲走时也适用。屏幕上的 `cmd` 是速度指令。

### Step 4　视觉上单级台阶

沿用 Step 3 的同一条命令。按手册在 10–15 cm 单级台阶前方 1.0–1.5 m 正对台阶起步，确认台面足以完整支撑机身，防坠和监护就绪。确认 `VISION` 稳定后，手册给出的前进指令范围为 0.65–0.80 m/s。四脚登上台面并站稳后回中，在远离边缘的位置按 **B** 趴下。

### 结束后恢复原厂控制

**B 退出不会自动恢复原厂控制。** 确认策略已退出、机身完全趴稳、四足没有卡住，再执行一次下列命令。

```bash
python3 deploy/go2_proof_deploy.py --iface eth10 --restore_sport
```

用[宇树 SDK 的 CheckMode](https://github.com/unitreerobotics/unitree_sdk2_python/blob/master/unitree_sdk2py/comm/motion_switcher/motion_switcher_client.py) 只读核实控制权。

```bash
python3 - <<'PY'
from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
ChannelFactoryInitialize(0, 'eth10')
m = MotionSwitcherClient()
m.SetTimeout(5.0)
m.Init()
print(m.CheckMode())
PY
```

样例设备曾出现 `normal=7004`、`mcf=7002`，查询成功但模式名为空。现场确认完全趴稳、四足无卡住、无人靠近且无控制进程后，单独请求了一次 `mcf`。当时的做法是将上面代码的最后一行换成 `print(m.SelectMode('mcf'))`，几秒后再执行原只读查询，得到 `(0, {'form': '0', 'name': 'mcf'})`。这是特定设备的恢复记录，先确认固件对应的模式名。已接管时不要重复请求。若断线、机身不稳或控制权未知，不要重复启动策略。

## 实机日志

在 [`logs/go2-20261221` 分支](https://github.com/yzm671/go2-proof-parkour/tree/logs/go2-20261221)查看四轮原始数据。下表链接固定到[归档提交 `66f81df`](https://github.com/yzm671/go2-proof-parkour/tree/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs)。目录以 `1970` 开头源于机载时钟设置，归档日期为 2026 年 12 月 21 日。

| 阶段 | 原始目录 | WALK 计时 | 门控开启占比 | 退出原因 | 文件 |
|---|---|---:|---:|---|---|
| 空跑 | [19700115_192525](https://github.com/yzm671/go2-proof-parkour/tree/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_192525) | 99.18 s | 100% | `keyboard_sigint` | [摘要](https://github.com/yzm671/go2-proof-parkour/blob/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_192525/summary.json) · [遥测](https://github.com/yzm671/go2-proof-parkour/blob/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_192525/telemetry.csv) · [深度](https://raw.githubusercontent.com/yzm671/go2-proof-parkour/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_192525/depth_tail.npz) |
| 平地盲走 | [19700115_193246](https://github.com/yzm671/go2-proof-parkour/tree/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_193246) | 225.66 s | 0% | `controlled_lie_down` | [摘要](https://github.com/yzm671/go2-proof-parkour/blob/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_193246/summary.json) · [遥测](https://github.com/yzm671/go2-proof-parkour/blob/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_193246/telemetry.csv) |
| 视觉平地与遮挡 | [19700115_194115](https://github.com/yzm671/go2-proof-parkour/tree/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_194115) | 61.12 s | 83.2% | `controlled_lie_down` | [摘要](https://github.com/yzm671/go2-proof-parkour/blob/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_194115/summary.json) · [遥测](https://github.com/yzm671/go2-proof-parkour/blob/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_194115/telemetry.csv) · [深度](https://raw.githubusercontent.com/yzm671/go2-proof-parkour/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_194115/depth_tail.npz) |
| 视觉单级台阶 | [19700115_194936](https://github.com/yzm671/go2-proof-parkour/tree/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_194936) | 26.78 s | 93.0% | `controlled_lie_down` | [摘要](https://github.com/yzm671/go2-proof-parkour/blob/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_194936/summary.json) · [遥测](https://github.com/yzm671/go2-proof-parkour/blob/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_194936/telemetry.csv) · [深度](https://raw.githubusercontent.com/yzm671/go2-proof-parkour/66f81df86775d87210b1f27d8156cdf583ec1dfe/logs/go2_runs/19700115_194936/depth_tail.npz) |

四轮共 11 份文件。最后一轮由操作者确认四脚登上台阶并站稳，随后按 B 受控趴下。日志未记录台阶实测高度，也没有自动判定登阶成功的字段。

- **摘要** `summary.json` 给出停机原因、WALK 循环计时、视觉门控开启比例及模型校验值。空跑时长只表示计算循环时长。归档中 `max_tilt_deg=65` 是限值，实测末段倾角看 CSV 的 `tilt_deg`。后续版本用 `max_tilt_limit_deg` 单独保存限值。
- **遥测** `telemetry.csv` 保留末尾最多 250 个控制周期，约 5 秒。可查速度指令、状态延迟、关节反馈及力矩估计。
- **深度** `depth_tail.npz` 保留末尾最多 25 帧预处理深度。盲走没有深度文件。

自行复测时，以 Jetson 终端退出时的 `[LOG]` 路径为准。要下载已归档的 11 份文件，可在任意已克隆本仓库的 Linux 或 WSL 终端执行以下命令。它只导出日志目录，无需切换当前分支。

```bash
git fetch origin refs/heads/logs/go2-20261221
git archive --format=zip --output=go2-runs-20261221.zip FETCH_HEAD logs/go2_runs
```

### 早期诊断记录

[2026-12-20 诊断说明](https://github.com/yzm671/go2-proof-parkour/blob/d2b06e0f646cc9f3358fe0967eec72d70c72d9b3/diagnostics/go2-20261220/README.md) · [标定与模型参数](https://github.com/yzm671/go2-proof-parkour/blob/d2b06e0f646cc9f3358fe0967eec72d70c72d9b3/diagnostics/go2-20261220/metadata.json) · [轮次索引](https://github.com/yzm671/go2-proof-parkour/blob/d2b06e0f646cc9f3358fe0967eec72d70c72d9b3/diagnostics/go2-20261220/runs.csv) · [末段帧数据](https://github.com/yzm671/go2-proof-parkour/blob/d2b06e0f646cc9f3358fe0967eec72d70c72d9b3/diagnostics/go2-20261220/frames.csv)

这组数据采自早期控制程序，用于分析越限、状态超时等问题，不能与上述四轮合并计算通过率。旧分支已不在远端分支列表中，链接指向仍可访问的历史提交 `d2b06e0`，长期可用性取决于 GitHub 是否保留该提交。
