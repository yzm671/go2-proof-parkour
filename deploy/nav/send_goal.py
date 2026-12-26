#!/usr/bin/env python3
"""Headless ROS 2 CLI Goal Publisher for PROOF Parkour Autonomous Navigation (Python 3.8+).

Publishes a `geometry_msgs/PoseStamped` to `/goal_pose` either in:
  1) Robot-relative body coordinates (`--rel_x 1.2 --rel_y 0.0 --rel_yaw_deg 0.0`),
     automatically subscribing to `/nav/base_odom` for 1 live robot pose first; OR
  2) Absolute `odom` coordinates (`--x 1.5 --y 0.0 --yaw_deg 0.0`); OR
  3) `--cancel` (sets target equal to current `/nav/base_odom` so MPPI stops immediately).

Usage:
  /usr/bin/python3 deploy/nav/send_goal.py --self_test
  GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh send_goal --rel_x 1.2 --rel_y 0.0
  GO2_IFACE=eth10 bash deploy/slam/run_native_foxy.sh send_goal --cancel
"""

from __future__ import annotations

import argparse
import math
import sys
import time


def compute_relative_goal(
    base_x: float,
    base_y: float,
    base_yaw: float,
    rel_x: float,
    rel_y: float,
    rel_yaw_deg: float = 0.0,
) -> tuple[float, float, float]:
    """Transform body-relative goal (rel_x forward, rel_y left) into world `odom` (gx, gy, gyaw)."""
    c = math.cos(base_yaw)
    s = math.sin(base_yaw)
    gx = float(base_x) + c * float(rel_x) - s * float(rel_y)
    gy = float(base_y) + s * float(rel_x) + c * float(rel_y)
    gyaw = math.atan2(math.sin(base_yaw + math.radians(rel_yaw_deg)), math.cos(base_yaw + math.radians(rel_yaw_deg)))
    return gx, gy, gyaw


def yaw_to_quat_zw(yaw_rad: float) -> tuple[float, float]:
    return math.sin(0.5 * yaw_rad), math.cos(0.5 * yaw_rad)


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def run_self_test() -> int:
    # 1. Facing +X (yaw=0): +1.5 m forward, +0.2 m left -> (1.5, 0.2, 0)
    gx, gy, gyaw = compute_relative_goal(0.0, 0.0, 0.0, 1.5, 0.2, 0.0)
    assert abs(gx - 1.5) < 1e-6 and abs(gy - 0.2) < 1e-6 and abs(gyaw) < 1e-6

    # 2. Facing -90 deg (-Y): +1.0 m forward -> (0.0, -1.0), +0.5 m left -> (+0.5, 0.0)
    gx2, gy2, gyaw2 = compute_relative_goal(1.0, 2.0, -math.pi / 2.0, 1.0, 0.5, 90.0)
    assert abs(gx2 - 1.5) < 1e-6 and abs(gy2 - 1.0) < 1e-6 and abs(gyaw2) < 1e-6

    # 3. Quaternion round-trip
    for deg in (-170.0, -90.0, 0.0, 45.0, 135.0):
        rad = math.radians(deg)
        qz, qw = yaw_to_quat_zw(rad)
        assert abs(quat_to_yaw(0.0, 0.0, qz, qw) - rad) < 1e-6

    # 4. Cancel relative (0, 0, 0) returns exact current pose
    gx4, gy4, gyaw4 = compute_relative_goal(-0.3, 0.8, 0.4, 0.0, 0.0, 0.0)
    assert abs(gx4 - (-0.3)) < 1e-6 and abs(gy4 - 0.8) < 1e-6 and abs(gyaw4 - 0.4) < 1e-6

    print("SEND_GOAL SELF-TEST (4/4): PASS")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Publish `/goal_pose` to PROOF ParkourNavNode (relative or absolute).")
    ap.add_argument("--self_test", action="store_true", help="Run offline unit self-test and exit.")
    ap.add_argument("--rel_x", type=float, default=None, help="Forward distance (m) relative to current /nav/base_odom.")
    ap.add_argument("--rel_y", type=float, default=0.0, help="Left lateral distance (m) relative to /nav/base_odom.")
    ap.add_argument("--rel_yaw_deg", type=float, default=0.0, help="Relative target yaw change (deg).")
    ap.add_argument("--x", type=float, default=None, help="Absolute odom target X (m).")
    ap.add_argument("--y", type=float, default=0.0, help="Absolute odom target Y (m).")
    ap.add_argument("--yaw_deg", type=float, default=0.0, help="Absolute odom target yaw (deg).")
    ap.add_argument("--cancel", action="store_true", help="Publish current pose as goal so nav stops immediately.")
    ap.add_argument("--odom_topic", type=str, default="/nav/base_odom")
    ap.add_argument("--goal_topic", type=str, default="/goal_pose")
    ap.add_argument("--timeout", type=float, default=5.0, help="Seconds to wait for /nav/base_odom.")
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()

    need_odom = args.cancel or (args.rel_x is not None)
    if (not need_odom) and (args.x is None):
        ap.error("Specify --rel_x <m> (relative), --x <m> --y <m> (absolute), or --cancel.")

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node

    rclpy.init()
    node = Node("proof_send_goal")
    pub = node.create_publisher(PoseStamped, args.goal_topic, 10)

    try:
        if need_odom:
            got = {"odom": None}

            def _cb(msg: Odometry) -> None:
                if got["odom"] is None:
                    got["odom"] = msg

            node.create_subscription(Odometry, args.odom_topic, _cb, 10)
            t0 = time.monotonic()
            while rclpy.ok() and got["odom"] is None and (time.monotonic() - t0) < float(args.timeout):
                rclpy.spin_once(node, timeout_sec=0.05)
            if got["odom"] is None:
                print(f"[ERR] Timed out ({args.timeout:.1f}s) waiting for {args.odom_topic}", file=sys.stderr)
                return 2
            p = got["odom"].pose.pose.position
            q = got["odom"].pose.pose.orientation
            bx, by = float(p.x), float(p.y)
            byaw = quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))
            if args.cancel:
                gx, gy, gyaw = bx, by, byaw
                mode_str = "CANCEL (current pose)"
            else:
                gx, gy, gyaw = compute_relative_goal(bx, by, byaw, float(args.rel_x), float(args.rel_y), float(args.rel_yaw_deg))
                mode_str = f"REL({args.rel_x:+.2f},{args.rel_y:+.2f}m, dyaw={args.rel_yaw_deg:+.1f}deg) from ({bx:+.2f},{by:+.2f}, yaw={math.degrees(byaw):+.1f}deg)"
        else:
            gx = float(args.x)
            gy = float(args.y)
            gyaw = math.radians(float(args.yaw_deg))
            mode_str = "ABS(odom)"

        # Give DDS discovery a brief moment before burst-publishing 3x for reliable receipt
        time.sleep(0.25)
        qz, qw = yaw_to_quat_zw(gyaw)
        msg = PoseStamped()
        msg.header.frame_id = "odom"
        msg.pose.position.x = float(gx)
        msg.pose.position.y = float(gy)
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = float(qz)
        msg.pose.orientation.w = float(qw)
        for _ in range(3):
            msg.header.stamp = node.get_clock().now().to_msg()
            pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
            time.sleep(0.08)

        print(
            f"[GOAL_SENT] {mode_str} -> {args.goal_topic}: "
            f"odom=({gx:+.2f}, {gy:+.2f}) m, yaw={math.degrees(gyaw):+.1f} deg"
        )
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
