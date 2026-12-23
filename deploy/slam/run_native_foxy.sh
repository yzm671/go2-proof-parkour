#!/usr/bin/env bash
# Native ROS 2 Foxy build & run helper for Go2 EDU Jetson Orin NX (Ubuntu 20.04, ARM64).
# Requires ZERO Docker and ZERO internet on the Jetson (sources copied from WSL).
#
# Usage:
#   bash deploy/slam/run_native_foxy.sh check
#   bash deploy/slam/run_native_foxy.sh build_cyclonedds <dir-with-cyclonedds-and-rmw_cyclonedds>
#   bash deploy/slam/run_native_foxy.sh build <path-to-point_lio_ros2-src>
#   bash deploy/slam/run_native_foxy.sh probe_ros2
#   bash deploy/slam/run_native_foxy.sh slam_only
#   bash deploy/slam/run_native_foxy.sh full_nav [conservative|standard|aggressive]
set -euo pipefail

# CRITICAL: Strip any active Python .venv so system /opt/ros/foxy + /usr/bin/python3 works cleanly!
unset VIRTUAL_ENV PYTHONHOME PYTHONPATH
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
WS_DIR="${POINTLIO_WS:-$HOME/pointlio_foxy_ws}"
CDDS_WS="${CYCLONEDDS_WS:-$HOME/cyclonedds010_ws}"
GO2_IFACE="${GO2_IFACE:-eth10}"
MODE="${1:-check}"
shift || true

_setup_ros2_env() {
  local has_cdds010=0
  set +u
  source /opt/ros/foxy/setup.bash
  if [ -f "${CDDS_WS}/install/setup.bash" ]; then
    echo "[ENV] Overlaying CycloneDDS 0.10.x from ${CDDS_WS}"
    source "${CDDS_WS}/install/setup.bash"
    has_cdds010=1
  else
    for cand in \
      "$HOME/unitree_ros2/cyclonedds_ws/install/setup.bash" \
      "/opt/unitree_ros2/cyclonedds_ws/install/setup.bash" \
      "/unitree/ros2/setup.bash"; do
      if [ -f "${cand}" ]; then
        echo "[ENV] Sourcing ${cand}"
        source "${cand}"
        has_cdds010=1
      fi
    done
  fi
  if [ -f "${WS_DIR}/install/setup.bash" ]; then
    source "${WS_DIR}/install/setup.bash"
  fi
  set -u

  if [ "${has_cdds010}" -eq 1 ]; then
    # CycloneDDS 0.10.x syntax: <General><Interfaces><NetworkInterface name="..."/></Interfaces></General>
    sed "s/__GO2_IFACE__/${GO2_IFACE}/g" "${REPO_ROOT}/deploy/slam/cyclonedds_go2.xml.tmpl" > /tmp/cyclonedds_go2_010.xml
    export CYCLONEDDS_URI="file:///tmp/cyclonedds_go2_010.xml"
  else
    # CycloneDDS 0.7/0.8 fallback syntax: <General><NetworkInterfaceAddress>...</NetworkInterfaceAddress></General>
    sed "s/__GO2_IFACE__/${GO2_IFACE}/g" "${REPO_ROOT}/deploy/slam/cyclonedds_go2_foxy.xml.tmpl" > /tmp/cyclonedds_go2_foxy.xml
    export CYCLONEDDS_URI="file:///tmp/cyclonedds_go2_foxy.xml"
  fi

  export ROS_DOMAIN_ID=0
  if ros2 pkg list 2>/dev/null | grep -qx "rmw_cyclonedds_cpp"; then
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  else
    echo "[WARN] rmw_cyclonedds_cpp not found; using default RMW"
  fi
  export PYTHONPATH="${REPO_ROOT}:${PYTHONPATH:-}"
}

case "${MODE}" in
  check)
    echo "=== [1] Clean Foxy environment check ==="
    _setup_ros2_env
    echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-<default>}"
    echo "CYCLONEDDS_URI=${CYCLONEDDS_URI:-<unset>}"
    echo "=== [2] Required ROS 2 Foxy & C++ packages (pcl_ros NOT needed!) ==="
    for pkg in rclcpp rclpy sensor_msgs nav_msgs geometry_msgs tf2_ros pcl_conversions visualization_msgs rmw_cyclonedds_cpp; do
      if ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
        echo "  [OK]   ros2 pkg ${pkg} ($(ros2 pkg prefix "${pkg}"))"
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
    echo "=== [3] System /usr/bin/python3 modules for ros2_nav_node.py ==="
    /usr/bin/python3 -c "
for mod in ('numpy', 'rclpy', 'tf2_ros', 'sensor_msgs', 'nav_msgs', 'geometry_msgs'):
    try:
        m = __import__(mod)
        print(f'  [OK]   py3 {mod} ({getattr(m, \"__version__\", \"ok\")})')
    except Exception as e:
        print(f'  [MISS] py3 {mod}: {e}')
"
    ;;

  build_cyclonedds)
    SRC_PARENT="${1:-}"
    if [ -z "${SRC_PARENT}" ] || [ ! -d "${SRC_PARENT}/cyclonedds" ] || [ ! -d "${SRC_PARENT}/rmw_cyclonedds" ]; then
      echo "Usage: bash deploy/slam/run_native_foxy.sh build_cyclonedds <dir-containing-cyclonedds-and-rmw_cyclonedds>" >&2
      exit 2
    fi
    echo "[CDDS] Building CycloneDDS 0.10.x + rmw_cyclonedds (foxy) overlay in ${CDDS_WS}..."
    rm -rf "${CDDS_WS}"
    mkdir -p "${CDDS_WS}/src"
    cp -r "${SRC_PARENT}/cyclonedds" "${CDDS_WS}/src/cyclonedds"
    cp -r "${SRC_PARENT}/rmw_cyclonedds" "${CDDS_WS}/src/rmw_cyclonedds"

    # Step 1: Build cyclonedds 0.10.x FIRST in a completely clean non-ROS environment!
    cd "${CDDS_WS}"
    echo "[CDDS 1/2] Building cyclonedds (clean env, no /opt/ros/foxy sourced)..."
    colcon build --packages-select cyclonedds --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF

    # Step 2: Source Foxy + our newly built cyclonedds 0.10.x, then build rmw_cyclonedds_cpp
    echo "[CDDS 2/2] Building rmw_cyclonedds_cpp against CycloneDDS 0.10.x..."
    set +u
    source /opt/ros/foxy/setup.bash
    source "${CDDS_WS}/install/setup.bash"
    set -u
    colcon build --packages-skip cyclonedds --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    echo "[CDDS] SUCCESS! Built CycloneDDS 0.10.x overlay in ${CDDS_WS}"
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

    /usr/bin/python3 - "${WS_DIR}/src/point_lio" <<'PY'
import pathlib, re, sys
root = pathlib.Path(sys.argv[1])

lm = root / "src/laserMapping.cpp"
s = lm.read_text(encoding="utf-8")
s = s.replace(
    "create_subscription<sensor_msgs::msg::Imu>(imu_topic, 200000, imu_cbk)",
    "create_subscription<sensor_msgs::msg::Imu>(imu_topic, rclcpp::SensorDataQoS(), imu_cbk)",
)
lm.write_text(s, encoding="utf-8")

cm = root / "CMakeLists.txt"
c = cm.read_text(encoding="utf-8")
c = c.replace("find_package(pcl_ros REQUIRED)", "find_package(PCL REQUIRED)\nadd_definitions(${PCL_DEFINITIONS})")
c = re.sub(r"^\s*pcl_ros\s*$", "", c, flags=re.MULTILINE)
c = c.replace("${EIGEN3_INCLUDE_DIR}", "${EIGEN3_INCLUDE_DIR}\n        ${PCL_INCLUDE_DIRS}")
c = c.replace(
    "target_link_libraries(pointlio_mapping ${PYTHON_LIBRARIES})",
    "target_link_libraries(pointlio_mapping ${PYTHON_LIBRARIES} ${PCL_LIBRARIES})",
)
cm.write_text(c, encoding="utf-8")

px = root / "package.xml"
p = px.read_text(encoding="utf-8")
p = p.replace("<depend>pcl_ros</depend>", "<!-- <depend>pcl_ros</depend> (unused; linked against system PCL) -->")
px.write_text(p, encoding="utf-8")
print("[PATCH] Patched IMU QoS -> SensorDataQoS() and replaced unused pcl_ros with system PCL!")
PY

    cd "${WS_DIR}"
    rm -rf build/point_lio install/point_lio
    colcon build --packages-select point_lio --cmake-args -DCMAKE_BUILD_TYPE=Release
    echo "[BUILD] SUCCESS! Built native Foxy point_lio in ${WS_DIR}"
    ;;

  probe_ros2)
    _setup_ros2_env
    echo "[PROBE_ROS2] iface=${GO2_IFACE} | RMW=${RMW_IMPLEMENTATION:-default} | URI=${CYCLONEDDS_URI:-unset}"
    ros2 topic list -t 2>&1 | grep -iE "utlidar|lowstate|imu|cloud" || echo "(no matching topics in ros2 topic list)"
    /usr/bin/python3 - <<'PY'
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
    echo "Unknown mode: ${MODE}. Use check | build_cyclonedds <dir> | build <src> | probe_ros2 | slam_only | full_nav" >&2
    exit 2
    ;;
esac
