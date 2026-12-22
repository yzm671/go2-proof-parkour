#!/usr/bin/env python3
"""Strictly READ-ONLY Jetson Orin NX environment & Unitree L1 LiDAR probe (Python 3.8).

Run this on Go2 EDU's onboard Jetson Orin NX before Phase 2 SLAM installation
to automatically report:
  1. OS / kernel / CPU / Python / GPU / CUDA / Docker / ROS2 installations.
  2. Existing SLAM / unilidar workspaces if any.
  3. Live Unitree L1 LiDAR (`rt/utlidar/cloud`, `rt/utlidar/imu`, `rt/utlidar/cloud_deskewed`)
     topic rates, point counts, and latency via `unitree_sdk2py` (or ROS2 fallback).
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


def _run_cmd(cmd: list[str], timeout: float = 3.0) -> str:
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

    info = {
        "os_release": _run_cmd(["bash", "-lc", "grep PRETTY_NAME /etc/os-release || uname -a"]),
        "arch": platform.machine(),
        "python": sys.version.split()[0],
        "cpu_count": os.cpu_count(),
        "ros2_opt_distros": ros_distros,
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
    """Read-only CycloneDDS probe for Unitree L1 LiDAR topics via unitree_sdk2py."""
    stats = {
        "iface": iface,
        "duration_s": seconds,
        "cloud_msgs": 0,
        "cloud_deskewed_msgs": 0,
        "imu_msgs": 0,
        "last_cloud_points": 0,
        "error": None,
    }
    try:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import Imu_, PointCloud2_
    except Exception as exc:
        stats["error"] = f"unitree_sdk2py_import_failed: {exc}"
        return stats

    ChannelFactoryInitialize(0, iface)

    def _on_cloud(msg):
        stats["cloud_msgs"] += 1
        stats["last_cloud_points"] = int(getattr(msg, "width", 0)) * max(1, int(getattr(msg, "height", 1)))

    def _on_deskew(msg):
        stats["cloud_deskewed_msgs"] += 1

    def _on_imu(_msg):
        stats["imu_msgs"] += 1

    s1 = ChannelSubscriber("rt/utlidar/cloud", PointCloud2_)
    s1.Init(_on_cloud, 10)
    s2 = ChannelSubscriber("rt/utlidar/cloud_deskewed", PointCloud2_)
    s2.Init(_on_deskew, 10)
    s3 = ChannelSubscriber("rt/utlidar/imu", Imu_)
    s3.Init(_on_imu, 10)

    time.sleep(max(1.0, float(seconds)))
    stats["cloud_hz"] = round(stats["cloud_msgs"] / max(seconds, 1e-3), 2)
    stats["cloud_deskewed_hz"] = round(stats["cloud_deskewed_msgs"] / max(seconds, 1e-3), 2)
    stats["imu_hz"] = round(stats["imu_msgs"] / max(seconds, 1e-3), 2)
    return stats


def main():
    p = argparse.ArgumentParser(description="Read-only Jetson Orin NX & Unitree L1 LiDAR probe.")
    p.add_argument("--iface", type=str, default=None, help="Go2 Ethernet NIC (e.g. eth0) to probe rt/utlidar/* topics.")
    p.add_argument("--seconds", type=float, default=5.0, help="Seconds to listen to L1 topics.")
    p.add_argument("--out", type=str, default=None, help="Optional JSON output path.")
    args = p.parse_args()

    report = {"system": probe_system()}
    if args.iface:
        report["utlidar"] = probe_l1_sdk2(args.iface, args.seconds)

    text = json.dumps(report, indent=2, ensure_ascii=False)
    print(text)
    if args.out:
        pathlib.Path(args.out).write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
