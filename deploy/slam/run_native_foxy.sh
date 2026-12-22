#!/usr/bin/env bash
# Native ROS 2 Foxy build & run helper for Go2 EDU Jetson Orin NX (Ubuntu 20.04, ARM64).
# Requires ZERO Docker and ZERO internet on the Jetson (source tarball copied from WSL).
#
# Usage:
#   bash deploy/slam/run_native_foxy.sh check       # Inspect Foxy deps & CycloneDDS setup (read-only)
#   bash deploy/slam/run_native_foxy.sh build <src> # Build point_lio_ros2 in ~/pointlio_foxy_ws
#   bash deploy/slam/run_native_foxy.sh probe_ros2  # Read-only /utlidar/cloud & /utlidar/imu Hz check
#   bash deploy/slam/run_native_foxy.sh slam_only   # Run Point-LIO + upright Go2 base pose monitor
#   bash deploy/slam/run_native_foxy.sh full_nav [conservative|standard|aggressive]
set -euo pipefail

# CRITICAL: Strip any active Python .venv so system /opt/ros/foxy + /usr/bin/python3 works cleanly!
unset VIRTUAL_ENV PYTHONHOME PYTHONPATH
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS_DIR="${POINTLIO_WS:-$HOME/pointlio_foxy_ws}"
GO2_IFACE="${GO2_IFACE:-eth10}"
MODE="${1:-check}"
shift || true

_setup_ros2_env() {
  set +u
  source /opt/ros/foxy/setup.bash
  # Also source Unitree CycloneDDS / ros2 workspace if installed in common locations
  for cand in \
    "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash" \
    "/opt/unitree_ros2/cyclonedds_ws/install/setup.bash" \
    "/unitree/ros2/setup.bash"; do
    if [ -f "${cand}" ]; then
      echo "[ENV] Sourcing ${cand}"
      source "${cand}"
    fi
  done
  if [ -f "${WS_DIR}/install/setup.bash" ]; then
    source "${WS_DIR}/install/setup.bash"
  fi
  set -u

  sed "s/__GO2_IFACE__/${GO2_IFACE}/g" "${REPO_ROOT}/deploy/slam/cyclonedds_go2.xml.tmpl" > /tmp/cyclonedds_go2.xml
  if ros2 pkg list 2>/dev/null | grep -qx "rmw_cyclonedds_cpp"; then
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI="file:///tmp/cyclonedds_go2.xml"
  else
    echo "[WARN] rmw_cyclonedds_cpp not found in Foxy pkgs; using default RMW (${RMW_IMPLEMENTATION:-default})"
  fi
  export PYTHONPATH="${REPO_ROOT}:${PYTHONPATH:-}"
}

case "${MODE}" in
  check)
    echo "=== [1] Clean Foxy environment check ==="
    _setup_ros2_env
    echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<default>}"
    echo "CYCLONEDDS_URI=${CYCLONEDDS_URI:-<unset>}"
    echo "=== [2] Required ROS 2 Foxy & C++ packages ==="
    for pkg in rclcpp rclpy sensor_msgs nav_msgs geometry_msgs tf2_ros pcl_ros pcl_conversions visualization_msgs rmw_cyclonedds_cpp; do
      if ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
        echo "  [OK]   ros2 pkg ${pkg}"
      else
        echo "  [MISS] ros2 pkg ${pkg}"
      fi
    done
    for hdr in /usr/include/eigen3/Eigen/Core /usr/include/pcl-1.10/pcl/point_cloud.h /usr/include/python3.8/Python.h; do
      if [ -f "${hdr}" ]; then
        echo "  [OK]   header ${hdr}"
      else
        echo "  [MISS] header ${hdr}"
      fi
    done
    echo "=== [3] Existing unitree_ros2 / cyclonedds installs ==="
    find /opt "$HOME" -maxdepth 3 \( -iname "*unitree_ros*" -o -iname "*cyclonedds*" -o -iname "*lio*" \) 2>/dev/null | sed "s|$HOME|~|g" | head -n 30 || true
    ;;

  build)
    SRC_DIR="${1:-}"
    if [ -z "${SRC_DIR}" ] || [ ! -f "${SRC_DIR}/CMakeLists.txt" ]; then
      echo "Usage: bash deploy/slam/run_native_foxy.sh build <path-to-point_lio_ros2-src>" >&2
      exit 2
    fi
    _setup_ros2_env
    mkdir -p "${WS_DIR}/src"
    rm -rf "${WS_DIR}/src/point_lio"
    cp -r "${SRC_DIR}" "${WS_DIR}/src/point_lio"
    # Patch IMU subscriber QoS to SensorDataQoS() so both RELIABLE and BEST_EFFORT /utlidar/imu work
    /usr/bin/python3 - "${WS_DIR}/src/point_lio/src/laserMapping.cpp" <<'PY'
import pathlib, sys
p = pathlib.Path(sys.argv[1])
s = p.read_text(encoding="utf-8")
s2 = s.replace(
    "create_subscription<sensor_msgs::msg::Imu>(imu_topic, 200000, imu_cbk)",
    "create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS(), imu_cbk)",
)
# Foxy compat: pcl_conversions.h is already .h; ensure no Humble-only issues
p.write_text(s2, encoding="utf-8")
print("[PATCH] Patched IMU QoS -> SensorDataQoS() in laserMapping.cpp")
PY
    cd "${WS_DIR}"
    colcon build --packages-select point_lio --cmake-args -DCMAKE_BUILD_TYPE=Release
    echo "[BUILD] SUCCESS! Built point_lio in ${WS_DIR}"
    ;;

  probe_ros2)
    _setup_ros2_env
    echo "[PROBE_ROS2] iface=${GO2_IFACE} | RMW=${RMW_IMPLEMENTATION:-default}"
    ros2 topic list -t 2>&1 | grep -iE "utlidar|lowstate|imu|cloud" || echo "(no matching topics in ros2 topic list)"
    /usr/bin/python3 - <<'PY'
import time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2

rclpy.init()
node = Node("go2_l1_foxy_probe")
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
    _setup_ros2_env
    echo "[SLAM_ONLY] Launching native Foxy Point-LIO + upright Go2 base monitor (iface=${GO2_IFACE})..."
    ros2 run point_lio pointlio_mapping --ros-args \
      --params-file "${REPO_ROOT}/deploy/slam/go2_l1_pointlio.yaml" \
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
    /usr/bin/python3 "${REPO_ROOT}/deploy/nav/ros2_nav_node.py" --slam_only "$@"
    ;;

  full_nav)
    PROFILE="${1:-conservative}"
    shift || true
    _setup_ros2_env
    echo "[FULL_NAV] Launching native Foxy Point-LIO + ParkourNavNode (profile=${PROFILE}, iface=${GO2_IFACE})..."
    ros2 run point_lio pointlio_mapping --ros-args \
      --params-file "${REPO_ROOT}/deploy/slam/go2_l1_pointlio.yaml" \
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
    /usr/bin/python3 "${REPO_ROOT}/deploy/nav/ros2_nav_node.py" --profile "${PROFILE}" "$@"
    ;;

  *)
    echo "Unknown mode: ${MODE}. Use check | build <src> | probe_ros2 | slam_only | full_nav" >&2
    exit 2
    ;;
esac
