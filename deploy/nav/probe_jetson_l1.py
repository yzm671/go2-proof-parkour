#!/usr/bin/env python3
"""Strictly READ-ONLY Jetson Orin NX environment & Unitree L1 LiDAR probe (Python 3.8).

Run this on Go2 EDU's onboard Jetson Orin NX before Phase 2 SLAM installation
to automatically report:
  1. OS / JetPack (L4T) / CPU / RAM / Disk / Python / Docker / ROS 2 installations.
  2. Live Unitree L1 LiDAR (`rt/utlidar/cloud`, `rt/utlidar/cloud_deskewed`,
     `rt/utlidar/imu`, `rt/lowstate`) rates, frame_ids, point counts, and
     PointCloud2 field layout — using independent per-topic imports so a missing
     IDL in `unitree_sdk2py 1.0.1` (such as `Imu_`) NEVER blocks other topics!
  3. Optional ROS 2 Foxy read-only topic list & `/utlidar/imu` rate check.
  4. Strictly NEVER publishes `rt/lowcmd` or sends any motor command!
"""

from __future__ import annotations

import argparse
import json
import os
import pathlib
import platform
import shutil
import subprocess
import sys
import time


def _run_cmd(cmd: list[str], timeout: float = 5.0) -> str:
    try:
        out = subprocess.check_output(cmd, stderr=subprocess.STDOUT, timeout=timeout)
        return out.decode("utf-8", errors="replace").strip()
    except Exception as exc:
        return f"N/A ({exc.__class__.__name__})"


def probe_system() -> dict:
    ros_distros = []
    opt_ros = pathlib.Path("/opt/ros")
    if opt_ros.exists():
        ros_distros = sorted([p.name for p in opt_ros.iterdir() if p.is_dir()])

    tegra_file = pathlib.Path("/etc/nv_tegra_release")
    l4t = tegra_file.read_text(encoding="utf-8", errors="replace").splitlines()[0].strip() if tegra_file.exists() else "N/A"

    info = {
        "os_release": _run_cmd(["bash", "-lc", "grep PRETTY_NAME /etc/os-release || uname -a"]),
        "l4t_jetpack": l4t,
        "arch": platform.machine(),
        "python": sys.version.split()[0],
        "cpu_count": os.cpu_count(),
        "disk_root": _run_cmd(["bash", "-lc", "df -h / | tail -n 1"]),
        "mem": _run_cmd(["bash", "-lc", "free -h | grep -i mem"]),
        "ros2_opt_distros": ros_distros,
        "colcon": "yes" if shutil.which("colcon") else "no",
        "docker": _run_cmd(["docker", "--version"]) if shutil.which("docker") else "not_installed",
        "nvidia_docker": "yes" if shutil.which("nvidia-container-runtime") else "no",
        "cmake": _run_cmd(["cmake", "--version"]).splitlines()[0] if shutil.which("cmake") else "not_installed",
        "gpp": _run_cmd(["g++", "--version"]).splitlines()[0] if shutil.which("g++") else "not_installed",
    }
    for pkg in ("numpy", "onnxruntime", "cv2", "pyrealsense2", "unitree_sdk2py", "rclpy", "torch"):
        try:
            mod = __import__(pkg)
            info[f"py_{pkg}"] = getattr(mod, "__version__", "installed")
        except Exception:
            info[f"py_{pkg}"] = "missing"
    return info


def probe_l1_sdk2(iface: str, seconds: float) -> dict:
    """Read-only CycloneDDS probe with independent per-topic IDL resolution."""
    stats = {
        "duration_s": float(seconds),
        "available_sensor_idls": [],
        "subscribed_topics": [],
        "skipped_topics": {},
        "cloud_msgs": 0,
        "cloud_deskewed_msgs": 0,
        "imu_msgs": 0,
        "lowstate_msgs": 0,
        "last_cloud_points": 0,
        "cloud_frame_id": "",
        "cloud_point_step": 0,
        "cloud_fields": [],
        "imu_frame_id": "",
        "error": None,
    }
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    except Exception as exc:
        stats["error"] = f"unitree_sdk2py_core_import_failed: {exc}"
        return stats

    try:
        import unitree_sdk2py.idl.sensor_msgs.msg.dds_ as sensor_dds

        stats["available_sensor_idls"] = sorted([n for n in dir(sensor_dds) if n.endswith("_") and not n.startswith("_")])
    except Exception as exc:
        sensor_dds = None
        stats["skipped_topics"]["sensor_msgs_mod"] = str(exc)

    ChannelFactoryInitialize(0, iface)
    subs = []

    # 1. PointCloud2_ -> rt/utlidar/cloud & rt/utlidar/cloud_deskewed
    pc2_cls = getattr(sensor_dds, "PointCloud2_", None) if sensor_dds is not None else None
    if pc2_cls is not None:
        def _on_cloud(msg):
            stats["cloud_msgs"] += 1
            stats["last_cloud_points"] = int(getattr(msg, "width", 0)) * max(1, int(getattr(msg, "height", 1)))
            if not stats["cloud_fields"]:
                hdr = getattr(msg, "header", None)
                stats["cloud_frame_id"] = str(getattr(hdr, "frame_id", "")) if hdr is not None else ""
                stats["cloud_point_step"] = int(getattr(msg, "point_step", 0))
                fields = getattr(msg, "fields", []) or []
                stats["cloud_fields"] = [
                    {
                        "name": str(getattr(f, "name", "")),
                        "offset": int(getattr(f, "offset", 0)),
                        "datatype": int(getattr(f, "datatype", 0)),
                    }
                    for f in fields
                ]

        def _on_deskew(_msg):
            stats["cloud_deskewed_msgs"] += 1

        s1 = ChannelSubscriber("rt/utlidar/cloud", pc2_cls)
        s1.Init(_on_cloud, 10)
        subs.append(s1)
        stats["subscribed_topics"].append("rt/utlidar/cloud")

        s2 = ChannelSubscriber("rt/utlidar/cloud_deskewed", pc2_cls)
        s2.Init(_on_deskew, 10)
        subs.append(s2)
        stats["subscribed_topics"].append("rt/utlidar/cloud_deskewed")
    else:
        stats["skipped_topics"]["rt/utlidar/cloud"] = "PointCloud2_ not in unitree_sdk2py.idl.sensor_msgs.msg.dds_"

    # 2. Imu_ -> rt/utlidar/imu (optional: unitree_sdk2py 1.0.1 omits Imu_, so never fail the rest!)
    imu_cls = getattr(sensor_dds, "Imu_", None) if sensor_dds is not None else None
    if imu_cls is not None:
        def _on_imu(msg):
            stats["imu_msgs"] += 1
            if not stats["imu_frame_id"]:
                hdr = getattr(msg, "header", None)
                stats["imu_frame_id"] = str(getattr(hdr, "frame_id", "")) if hdr is not None else ""

        s3 = ChannelSubscriber("rt/utlidar/imu", imu_cls)
        s3.Init(_on_imu, 10)
        subs.append(s3)
        stats["subscribed_topics"].append("rt/utlidar/imu")
    else:
        stats["skipped_topics"]["rt/utlidar/imu"] = "Imu_ not in unitree_sdk2py.idl.sensor_msgs.msg.dds_ (use ROS2 Foxy probe)"

    # 3. LowState_ -> rt/lowstate (always present; also carries Go2 body IMU at 200-500 Hz)
    try:
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_

        def _on_lowstate(_msg):
            stats["lowstate_msgs"] += 1

        s4 = ChannelSubscriber("rt/lowstate", LowState_)
        s4.Init(_on_lowstate, 10)
        subs.append(s4)
        stats["subscribed_topics"].append("rt/lowstate")
    except Exception as exc:
        stats["skipped_topics"]["rt/lowstate"] = str(exc)

    time.sleep(max(1.0, float(seconds)))
    dur = max(float(seconds), 1e-3)
    stats["cloud_hz"] = round(stats["cloud_msgs"] / dur, 2)
    stats["cloud_deskewed_hz"] = round(stats["cloud_deskewed_msgs"] / dur, 2)
    stats["imu_hz"] = round(stats["imu_msgs"] / dur, 2)
    stats["lowstate_hz"] = round(stats["lowstate_msgs"] / dur, 2)
    return stats


def probe_ros2_utlidar(iface: str, seconds: float) -> dict:
    """Read-only ROS 2 Foxy probe for /utlidar/* topics (including /utlidar/imu rate)."""
    out = {"ros2_available": False, "utlidar_topics": [], "utlidar_imu_hz": "N/A", "utlidar_cloud_hz": "N/A"}
    if not pathlib.Path("/opt/ros/foxy/setup.bash").exists():
        return out
    out["ros2_available"] = True

    dds_xml = (
        f"<CycloneDDS><Domain><General><NetworkInterfaceAddress>{iface}</NetworkInterfaceAddress>"
        f"</General></Domain></CycloneDDS>"
    )
    env_prefix = (
        f"source /opt/ros/foxy/setup.bash && "
        f"export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && "
        f"export CYCLONEDDS_URI='{dds_xml}'"
    )
    topics_raw = _run_cmd(["bash", "-lc", f"{env_prefix} && ros2 topic list -t | grep -iE 'utlidar|lidar|imu|lowstate' || true"], timeout=8.0)
    out["utlidar_topics"] = [line.strip() for line in topics_raw.splitlines() if line.strip()]

    # Measure /utlidar/imu and /utlidar/cloud via lightweight system-python rclpy (works in Foxy!)
    py_hz = (
        "import time, rclpy\n"
        "from rclpy.node import Node\n"
        "from rclpy.qos import QoSProfile, ReliabilityPolicy\n"
        "from sensor_msgs.msg import Imu, PointCloud2\n"
        "rclpy.init()\n"
        "n = Node('l1_hz_probe')\n"
        "c = {'imu': 0, 'cloud': 0, 'imu_frame': '', 'cloud_frame': ''}\n"
        "qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)\n"
        "def cb_i(m): c['imu'] += 1; c['imu_frame'] = m.header.frame_id\n"
        "def cb_c(m): c['cloud'] += 1; c['cloud_frame'] = m.header.frame_id\n"
        "n.create_subscription(Imu, '/utlidar/imu', cb_i, qos)\n"
        "n.create_subscription(PointCloud2, '/utlidar/cloud', cb_c, qos)\n"
        f"t0 = time.monotonic()\nwhile time.monotonic() - t0 < {float(seconds):.1f}: rclpy.spin_once(n, timeout_sec=0.05)\n"
        f"dur = max(time.monotonic() - t0, 1e-3)\n"
        "print(f\"{c['imu']/dur:.2f},{c['cloud']/dur:.2f},{c['imu_frame']},{c['cloud_frame']}\")\n"
        "n.destroy_node(); rclpy.shutdown()\n"
    )
    hz_raw = _run_cmd(["bash", "-lc", f"{env_prefix} && /usr/bin/python3 -c {json.dumps(py_hz)}"], timeout=float(seconds) + 8.0)
    parts = [p.strip() for p in hz_raw.splitlines()[-1].split(",")] if hz_raw else []
    if len(parts) >= 4:
        out["utlidar_imu_hz"] = parts[0]
        out["utlidar_cloud_hz"] = parts[1]
        out["utlidar_imu_frame"] = parts[2]
        out["utlidar_cloud_frame"] = parts[3]
    else:
        out["ros2_hz_raw"] = hz_raw
    return out


def main():
    p = argparse.ArgumentParser(description="Read-only Jetson Orin NX & Unitree L1 LiDAR probe.")
    p.add_argument("--iface", type=str, default=None, help="Go2 Ethernet NIC (e.g. eth10) to probe rt/utlidar/* topics.")
    p.add_argument("--seconds", type=float, default=5.0, help="Seconds to listen to L1 topics.")
    p.add_argument("--skip_ros2", action="store_true", help="Skip ROS 2 Foxy /utlidar/* probe.")
    p.add_argument("--out", type=str, default=None, help="Optional JSON output path.")
    args = p.parse_args()

    report = {"system": probe_system()}
    if args.iface:
        report["utlidar_sdk2"] = probe_l1_sdk2(args.iface, args.seconds)
        if not args.skip_ros2:
            report["utlidar_ros2_foxy"] = probe_ros2_utlidar(args.iface, args.seconds)

    text = json.dumps(report, indent=2, ensure_ascii=False)
    print(text)
    if args.out:
        pathlib.Path(args.out).write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
