#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/humble/setup.bash
source /opt/pointlio_ws/install/setup.bash

GO2_IFACE="${GO2_IFACE:-eth10}"
sed "s/__GO2_IFACE__/${GO2_IFACE}/g" /opt/proof_repo/deploy/slam/cyclonedds_go2.xml.tmpl > /tmp/cyclonedds_go2.xml
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file:///tmp/cyclonedds_go2.xml"
export PYTHONPATH="/opt/proof_repo:${PYTHONPATH:-}"

MODE="${1:-probe_ros2}"
shift || true

case "${MODE}" in
  probe_ros2)
    echo "[PROBE_ROS2] iface=${GO2_IFACE} | Listing /utlidar/* topics & measuring 5s Hz..."
    ros2 topic list -t | grep -iE "utlidar|lowstate|imu|cloud" || true
    python3 - <<'PY'
import time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2

rclpy.init()
node = Node("go2_l1_humble_probe")
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
st = {"cloud": 0, "imu": 0, "c_frame": "", "i_frame": "", "acc_norm": 0.0}
def cb_c(m):
    st["cloud"] += 1
    if not st["c_frame"]:
        st["c_frame"] = m.header.frame_id
def cb_i(m):
    st["imu"] += 1
    if not st["i_frame"]:
        st["i_frame"] = m.header.frame_id
        a = m.linear_acceleration
        st["acc_norm"] = (a.x*a.x + a.y*a.y + a.z*a.z) ** 0.5
node.create_subscription(PointCloud2, "/utlidar/cloud", cb_c, qos)
node.create_subscription(Imu, "/utlidar/imu", cb_i, qos)
t0 = time.monotonic()
while time.monotonic() - t0 < 5.0:
    rclpy.spin_once(node, timeout_sec=0.05)
dur = max(time.monotonic() - t0, 1e-3)
print(f"[RESULT] /utlidar/cloud={st['cloud']/dur:.2f} Hz (frame={st['c_frame']}) | /utlidar/imu={st['imu']/dur:.2f} Hz (frame={st['i_frame']}, |acc|={st['acc_norm']:.2f} m/s^2)")
node.destroy_node()
rclpy.shutdown()
PY
    ;;

  slam_only)
    echo "[SLAM_ONLY] Launching Point-LIO (Go2 L1) + read-only upright base pose monitor (iface=${GO2_IFACE})..."
    ros2 run point_lio pointlio_mapping --ros-args \
      --params-file /opt/proof_repo/deploy/slam/go2_l1_pointlio.yaml \
      -p use_imu_as_input:=false \
      -p prop_at_freq_of_imu:=true \
      -p check_satu:=true \
      -p init_map_size:=10 \
      -p point_filter_num:=1 \
      -p space_down_sample:=true \
      -p filter_size_surf:=0.1 \
      -p filter_size_map:=0.1 \
      -p cube_side_length:=1000.0 \
      -p runtime_pos_log_enable:=false \
      -p odom_only:=false \
      -p odom_header_frame_id:=odom \
      -p odom_child_frame_id:=utlidar_lidar &
    PID_LIO=$!
    trap "kill ${PID_LIO} 2>/dev/null || true" EXIT INT TERM
    sleep 1.0
    python3 /opt/proof_repo/deploy/nav/ros2_nav_node.py --slam_only "$@"
    ;;

  full_nav)
    PROFILE="${1:-conservative}"
    shift || true
    echo "[FULL_NAV] Launching Point-LIO + ParkourNavNode (profile=${PROFILE}, iface=${GO2_IFACE})..."
    ros2 run point_lio pointlio_mapping --ros-args \
      --params-file /opt/proof_repo/deploy/slam/go2_l1_pointlio.yaml \
      -p use_imu_as_input:=false \
      -p prop_at_freq_of_imu:=true \
      -p check_satu:=true \
      -p init_map_size:=10 \
      -p point_filter_num:=1 \
      -p space_down_sample:=true \
      -p filter_size_surf:=0.1 \
      -p filter_size_map:=0.1 \
      -p cube_side_length:=1000.0 \
      -p runtime_pos_log_enable:=false \
      -p odom_only:=false \
      -p odom_header_frame_id:=odom \
      -p odom_child_frame_id:=utlidar_lidar &
    PID_LIO=$!
    trap "kill ${PID_LIO} 2>/dev/null || true" EXIT INT TERM
    sleep 1.0
    python3 /opt/proof_repo/deploy/nav/ros2_nav_node.py --profile "${PROFILE}" "$@"
    ;;

  *)
    exec "${MODE}" "$@"
    ;;
esac
