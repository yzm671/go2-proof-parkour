#!/usr/bin/env bash
# Native ROS 2 Foxy build & run helper for Go2 EDU Jetson Orin NX (Ubuntu 20.04, ARM64).
# Requires ZERO Docker and ZERO internet on the Jetson (sources copied from WSL).
#
# Usage:
#   bash deploy/slam/run_native_foxy.sh check
#   bash deploy/slam/run_native_foxy.sh build_cyclonedds <dir-with-cyclonedds-and-rmw_cyclonedds>
#   bash deploy/slam/run_native_foxy.sh build <path-to-point_lio_ros2-src>
#   bash deploy/slam/run_native_foxy.sh probe_ros2
#   bash deploy/slam/run_native_foxy.sh diag_frames
#   bash deploy/slam/run_native_foxy.sh slam_only
#   bash deploy/slam/run_native_foxy.sh full_nav [conservative|standard|aggressive]
#   bash deploy/slam/run_native_foxy.sh send_goal --rel_x 1.2 --rel_y 0.0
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
import math, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2

def unpack_xyz(msg):
    n_pts = int(msg.width) * int(msg.height)
    if n_pts == 0 or not msg.data:
        return np.zeros((0, 3), dtype=np.float32)
    offs = {f.name: int(f.offset) for f in msg.fields if f.name in ("x", "y", "z")}
    if len(offs) < 3:
        return np.zeros((0, 3), dtype=np.float32)
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4", "<f4", "<f4"],
                   "offsets": [offs["x"], offs["y"], offs["z"]], "itemsize": int(msg.point_step)})
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=n_pts)
    pts = np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32)
    return pts[np.all(np.isfinite(pts), axis=1)]

def summarize_cloud(name, pts):
    if pts.shape[0] < 30:
        print(f"[CLOUD {name}] too few points ({pts.shape[0]})")
        return None
    r_xy = np.hypot(pts[:, 0], pts[:, 1])
    # Filter near-field body clutter (<0.45 m) and far noise (>6.0 m)
    near = pts[(r_xy >= 0.45) & (r_xy <= 4.0)]
    if near.shape[0] < 30:
        near = pts
    zp = np.percentile(near[:, 2], [5, 25, 50, 75, 95])
    xp = np.percentile(near[:, 0], [5, 50, 95])
    frac_neg = float(np.mean(near[:, 2] < -0.02))
    frac_pos = float(np.mean(near[:, 2] > +0.02))
    print(
        f"[CLOUD {name}] N={pts.shape[0]} (mid={near.shape[0]}) | "
        f"x[5,50,95]=[{xp[0]:+.2f},{xp[1]:+.2f},{xp[2]:+.2f}]m | "
        f"z[5,25,50,75,95]=[{zp[0]:+.2f},{zp[1]:+.2f},{zp[2]:+.2f},{zp[3]:+.2f},{zp[4]:+.2f}]m | "
        f"z<0:{frac_neg*100:.0f}% z>0:{frac_pos*100:.0f}%"
    )
    # Check floor/ceiling plane slope along X at r_xy in [0.6, 2.5] m
    ring = pts[(r_xy >= 0.6) & (r_xy <= 2.5)]
    if ring.shape[0] < 30:
        return None
    # Pick candidate floor/ground slice: [p5..p30] or [p70..p95] (rejects bottom/top 5% multipath spikes)
    z_p5, z_p30, z_p70, z_p95 = np.percentile(ring[:, 2], [5, 30, 70, 95])
    lo_pts = ring[(ring[:, 2] >= z_p5) & (ring[:, 2] <= z_p30)]
    hi_pts = ring[(ring[:, 2] >= z_p70) & (ring[:, 2] <= z_p95)]

    def fit_plane(sub):
        if sub.shape[0] < 15:
            return (0.0, 0.0, 0.0, 99.0, 99.0)
        A = np.column_stack((sub[:, 0], sub[:, 1], np.ones(sub.shape[0])))
        coef, _, _, _ = np.linalg.lstsq(A, sub[:, 2], rcond=None)
        a, b, c = float(coef[0]), float(coef[1]), float(coef[2])
        resid = float(np.median(np.abs(sub[:, 2] - (a * sub[:, 0] + b * sub[:, 1] + c))))
        tilt_deg = math.degrees(math.atan(math.hypot(a, b)))
        return (a, b, c, tilt_deg, resid)

    la, lb, lc, lt, lr = fit_plane(lo_pts)
    ha, hb, hc, ht, hr = fit_plane(hi_pts)
    print(
        f"[PLANE {name}] low25%: z={la:+.3f}*x {lb:+.3f}*y {lc:+.3f} (tilt={lt:.1f}deg, med_err={lr:.3f}m) | "
        f"high25%: z={ha:+.3f}*x {hb:+.3f}*y {hc:+.3f} (tilt={ht:.1f}deg, med_err={hr:.3f}m)"
    )
    # Print z_lo (10th pct) & z_hi (90th pct) in forward vs backward x bands
    bands = []
    for label, x0, x1 in [("x<-0.5", -3.0, -0.5), ("x+0.5..1.5", 0.5, 1.5), ("x+1.5..2.5", 1.5, 2.5)]:
        bpts = pts[(pts[:, 0] >= x0) & (pts[:, 0] < x1) & (np.abs(pts[:, 1]) < 1.5)]
        if bpts.shape[0] >= 10:
            bands.append(f"{label}:z10={np.percentile(bpts[:,2],10):+.2f},z90={np.percentile(bpts[:,2],90):+.2f}(n={bpts.shape[0]})")
    if bands:
        print(f"[BANDS {name}] " + " | ".join(bands))
    return {"lo": (la, lb, lc, lt, lr), "hi": (ha, hb, hc, ht, hr), "zp": zp}

rclpy.init()
node = Node("go2_l1_foxy_probe")
qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
st = {"cloud": 0, "cbase": 0, "imu": 0, "c_frame": "", "cb_frame": "", "i_frame": "",
      "accs": [], "gyrs": [], "pts_cloud": [], "pts_cbase": []}
def cb_c(m):
    st["cloud"] += 1
    if not st["c_frame"]:
        st["c_frame"] = m.header.frame_id
    if len(st["pts_cloud"]) < 8:
        st["pts_cloud"].append(unpack_xyz(m))
def cb_cb(m):
    st["cbase"] += 1
    if not st["cb_frame"]:
        st["cb_frame"] = m.header.frame_id
    if len(st["pts_cbase"]) < 4:
        st["pts_cbase"].append(unpack_xyz(m))
def cb_i(m):
    st["imu"] += 1
    if not st["i_frame"]:
        st["i_frame"] = m.header.frame_id
    a = m.linear_acceleration
    g = m.angular_velocity
    if len(st["accs"]) < 400:
        st["accs"].append((a.x, a.y, a.z))
        st["gyrs"].append((g.x, g.y, g.z))
node.create_subscription(PointCloud2, "/utlidar/cloud", cb_c, qos)
node.create_subscription(PointCloud2, "/utlidar/cloud_base", cb_cb, qos)
node.create_subscription(Imu, "/utlidar/imu", cb_i, qos)
t0 = time.monotonic()
while time.monotonic() - t0 < 5.0:
    rclpy.spin_once(node, timeout_sec=0.05)
dur = max(time.monotonic() - t0, 1e-3)
acc_m = np.mean(st["accs"], axis=0) if st["accs"] else np.zeros(3)
gyr_m = np.mean(st["gyrs"], axis=0) if st["gyrs"] else np.zeros(3)
acc_norm = float(np.linalg.norm(acc_m))
imu_tilt = math.degrees(math.acos(max(-1.0, min(1.0, abs(float(acc_m[2])) / max(acc_norm, 1e-6)))))
print(
    f"[RESULT] /utlidar/cloud={st['cloud']/dur:.2f} Hz (frame={st['c_frame']}) | "
    f"/utlidar/cloud_base={st['cbase']/dur:.2f} Hz (frame={st['cb_frame']}) | "
    f"/utlidar/imu={st['imu']/dur:.2f} Hz (frame={st['i_frame']}, |acc|={acc_norm:.2f}, "
    f"acc=({acc_m[0]:+.2f},{acc_m[1]:+.2f},{acc_m[2]:+.2f}), tilt={imu_tilt:.1f}deg, "
    f"gyr=({gyr_m[0]:+.3f},{gyr_m[1]:+.3f},{gyr_m[2]:+.3f}))"
)
c_info = summarize_cloud("/utlidar/cloud", np.vstack(st["pts_cloud"])) if st["pts_cloud"] else None
if st["pts_cbase"]:
    summarize_cloud("/utlidar/cloud_base", np.vstack(st["pts_cbase"]))
if c_info is not None and acc_norm > 5.0:
    la, lb, lc, lt, lr = c_info["lo"]
    ha, hb, hc, ht, hr = c_info["hi"]
    zp = c_info["zp"]
    # Upright level check:
    #   1) IMU +Z up & level (acc_z > +8.5, imu_tilt < 6 deg)
    #   2) Cloud +Z up (upper 95% walls/objects above +0.35 m) & floor plane level (tilt < 6 deg, err < 0.06 m)
    #      Note: when Go2 lies down on the floor, chin L1 sits near floor level so low-band z0 can be in [-0.35, +0.15] m.
    if acc_m[2] > 8.5 and imu_tilt < 6.0 and zp[4] > 0.35 and (-0.35 < lc < 0.15) and lt < 6.0 and lr < 0.06:
        print(
            f"[GEOM_CHECK] VERDICT=UPRIGHT_LEVEL (acc_z={acc_m[2]:+.2f}, imu_tilt={imu_tilt:.1f}deg, "
            f"low_plane_z0={lc:+.3f}m tilt={lt:.1f}deg err={lr:.3f}m, z95={zp[4]:+.2f}m -> SAFE for dynamic walk-loop!)"
        )
    else:
        print(
            f"[GEOM_CHECK] VERDICT=CHECK_EXTRINSIC (acc_z={acc_m[2]:+.2f}, imu_tilt={imu_tilt:.1f}deg, "
            f"low_plane_z0={lc:+.3f}m tilt={lt:.1f}deg err={lr:.3f}m, z95={zp[4]:+.2f}m) "
            "-> STOP before walk-loop and report output for exact extrinsic_R calibration!"
        )
node.destroy_node()
rclpy.shutdown()
PY
    ;;

  diag_frames)
    _setup_ros2_env
    echo "[DIAG_FRAMES] Launching 31 s factory-mcf L1 IMU/LiDAR frame & timestamp calibrator (iface=${GO2_IFACE})..."
    /usr/bin/python3 "${REPO_ROOT}/deploy/slam/diag_l1_frames.py" "$@"
    ;;

  slam_only)
    _setup_ros2_env
    # Keep cores 0-1 dedicated for 50 Hz go2_proof_deploy.py + lowstate DDS; pin SLAM to cores 2-3!
    export OMP_NUM_THREADS=2
    USE_IMU_INPUT="${POINTLIO_USE_IMU_INPUT:-true}"
    echo "[SLAM_ONLY] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=${USE_IMU_INPUT}) + upright Go2 base monitor (iface=${GO2_IFACE}, cores=2-3)..."
    LIO_BIN="$(ros2 pkg prefix point_lio)/lib/point_lio/pointlio_mapping"
    if [ ! -x "${LIO_BIN}" ]; then
      echo "[ERR] Missing pointlio_mapping binary at ${LIO_BIN}" >&2
      exit 1
    fi
    PID_RELAY=""
    PID_LIO=""
    _cleanup_lio() {
      [ -n "${PID_LIO}" ] && kill -TERM "${PID_LIO}" 2>/dev/null || true
      [ -n "${PID_RELAY}" ] && kill -TERM "${PID_RELAY}" 2>/dev/null || true
      for _ in 1 2 3 4 5 6 7 8 9 10; do
        local alive=0
        if [ -n "${PID_LIO}" ] && kill -0 "${PID_LIO}" 2>/dev/null; then alive=1; fi
        if [ -n "${PID_RELAY}" ] && kill -0 "${PID_RELAY}" 2>/dev/null; then alive=1; fi
        [ "${alive}" -eq 0 ] && return 0
        sleep 0.2
      done
      [ -n "${PID_LIO}" ] && kill -KILL "${PID_LIO}" 2>/dev/null || true
      [ -n "${PID_RELAY}" ] && kill -KILL "${PID_RELAY}" 2>/dev/null || true
    }
    trap _cleanup_lio EXIT INT TERM
    taskset -c 2,3 nice -n 5 /usr/bin/python3 "${REPO_ROOT}/deploy/slam/go2_imu_relay.py" &
    PID_RELAY=$!
    sleep 0.5
    if ! kill -0 "${PID_RELAY}" 2>/dev/null; then
      echo "[ERR] go2_imu_relay.py exited prematurely" >&2
      exit 1
    fi
    taskset -c 2,3 nice -n 5 "${LIO_BIN}" --ros-args \
      --params-file "${REPO_ROOT}/deploy/slam/go2_l1_pointlio.yaml" \
      -p use_imu_as_input:="${USE_IMU_INPUT}" \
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
    sleep 1.0
    taskset -c 2,3 nice -n 5 /usr/bin/python3 "${REPO_ROOT}/deploy/nav/ros2_nav_node.py" --slam_only "$@"
    ;;

  full_nav)
    PROFILE="${1:-conservative}"
    shift || true
    _setup_ros2_env
    export OMP_NUM_THREADS=2
    USE_IMU_INPUT="${POINTLIO_USE_IMU_INPUT:-true}"
    echo "[FULL_NAV] Launching gyro-only IMU relay + native Foxy Point-LIO (use_imu_as_input=${USE_IMU_INPUT}) + ParkourNavNode (profile=${PROFILE}, iface=${GO2_IFACE}, cores=2-3)..."
    LIO_BIN="$(ros2 pkg prefix point_lio)/lib/point_lio/pointlio_mapping"
    if [ ! -x "${LIO_BIN}" ]; then
      echo "[ERR] Missing pointlio_mapping binary at ${LIO_BIN}" >&2
      exit 1
    fi
    PID_RELAY=""
    PID_LIO=""
    _cleanup_lio() {
      [ -n "${PID_LIO}" ] && kill -TERM "${PID_LIO}" 2>/dev/null || true
      [ -n "${PID_RELAY}" ] && kill -TERM "${PID_RELAY}" 2>/dev/null || true
      for _ in 1 2 3 4 5 6 7 8 9 10; do
        local alive=0
        if [ -n "${PID_LIO}" ] && kill -0 "${PID_LIO}" 2>/dev/null; then alive=1; fi
        if [ -n "${PID_RELAY}" ] && kill -0 "${PID_RELAY}" 2>/dev/null; then alive=1; fi
        [ "${alive}" -eq 0 ] && return 0
        sleep 0.2
      done
      [ -n "${PID_LIO}" ] && kill -KILL "${PID_LIO}" 2>/dev/null || true
      [ -n "${PID_RELAY}" ] && kill -KILL "${PID_RELAY}" 2>/dev/null || true
    }
    trap _cleanup_lio EXIT INT TERM
    taskset -c 2,3 nice -n 5 /usr/bin/python3 "${REPO_ROOT}/deploy/slam/go2_imu_relay.py" &
    PID_RELAY=$!
    sleep 0.5
    if ! kill -0 "${PID_RELAY}" 2>/dev/null; then
      echo "[ERR] go2_imu_relay.py exited prematurely" >&2
      exit 1
    fi
    taskset -c 2,3 nice -n 5 "${LIO_BIN}" --ros-args \
      --params-file "${REPO_ROOT}/deploy/slam/go2_l1_pointlio.yaml" \
      -p use_imu_as_input:="${USE_IMU_INPUT}" \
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
    sleep 1.0
    taskset -c 2,3 nice -n 5 /usr/bin/python3 "${REPO_ROOT}/deploy/nav/ros2_nav_node.py" --profile "${PROFILE}" "$@"
    ;;

  send_goal)
    _setup_ros2_env
    /usr/bin/python3 "${REPO_ROOT}/deploy/nav/send_goal.py" "$@"
    ;;

  *)
    echo "Unknown mode: ${MODE}. Use check | build_cyclonedds <dir> | build <src> | probe_ros2 | diag_frames | slam_only | full_nav | send_goal" >&2
    exit 2
    ;;
esac
