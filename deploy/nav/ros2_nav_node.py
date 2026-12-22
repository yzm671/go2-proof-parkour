#!/usr/bin/env python3
"""ROS 2 High-Level Parkour-Aware & Gate-Aware Autonomy Node (Python 3.8 / Foxy & Humble).

Bridges 3D SLAM (Point-LIO) + RViz2/Foxglove Goal Pose -> `deploy/nav/` ->
Loopback UDP (`127.0.0.1:15001/15002`) -> Real-Time 50 Hz `deploy/go2_proof_deploy.py --nav_udp`.

Topics Subscribed:
  - `/Odometry`          (nav_msgs/Odometry, from Point-LIO)
  - `/cloud_registered`  (sensor_msgs/PointCloud2, odom-frame registered 3D cloud)
  - `/goal_pose`         (geometry_msgs/PoseStamped, clicked in RViz2 / Foxglove)

Topics Published (RViz2 / Foxglove visualization):
  - `/nav/traversability_grid` (nav_msgs/OccupancyGrid: 0=flat, 25/50/75=Tier1/2/3, 100=lethal, -1=unknown)
  - `/nav/global_path`         (nav_msgs/Path)
  - `/nav/mppi_path`           (nav_msgs/Path)
"""

from __future__ import annotations

import argparse
import json
import math
import pathlib
import socket
import sys
import time

import numpy as np

_REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
if str(_REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(_REPO_ROOT))

from deploy.nav.elevation_map import RollingElevationMap
from deploy.nav.global_astar import GlobalAStarPlanner
from deploy.nav.mppi_planner import ParkourMPPIPlanner
from deploy.nav.traversability import (
    TIER_FLAT,
    TIER_HIGH_PARKOUR,
    TIER_LETHAL,
    TIER_LOW_STEP,
    TIER_MED_PARKOUR,
    TIER_UNKNOWN,
    ParkourTraversabilityAnalyzer,
)


def unpack_pointcloud2_xyz(msg) -> np.ndarray:
    """Fast vectorized PointCloud2 -> (N, 3) float32 XYZ extraction (Python 3.8 safe)."""
    n_pts = int(msg.width) * int(msg.height)
    if n_pts == 0 or not msg.data:
        return np.zeros((0, 3), dtype=np.float32)

    offsets = {}
    for f in msg.fields:
        if f.name in ("x", "y", "z"):
            offsets[f.name] = int(f.offset)
    if len(offsets) < 3:
        return np.zeros((0, 3), dtype=np.float32)

    step = int(msg.point_step)
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4", "<f4", "<f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": step,
        }
    )
    arr = np.frombuffer(msg.data, dtype=dtype, count=n_pts)
    return np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32)


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def main():
    p = argparse.ArgumentParser(description="ROS 2 Parkour-Aware & Gate-Aware Navigation Node for Go2 EDU.")
    p.add_argument("--profile", type=str, default="conservative", choices=["conservative", "standard", "aggressive"])
    p.add_argument("--odom_topic", type=str, default="/Odometry")
    p.add_argument("--cloud_topic", type=str, default="/cloud_registered")
    p.add_argument("--goal_topic", type=str, default="/goal_pose")
    p.add_argument("--nav_tx_port", type=int, default=15001, help="UDP port to send cmd_vel to go2_proof_deploy.py.")
    p.add_argument("--nav_rx_port", type=int, default=15002, help="UDP port to receive PROOF status (gate_open).")
    p.add_argument("--rate_hz", type=float, default=15.0)
    args, ros_args = p.parse_known_args()

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2

    class ParkourNavNode(Node):
        def __init__(self) -> None:
            super().__init__("proof_parkour_nav")
            self.mapper = RollingElevationMap(local_size_m=6.0, local_res_m=0.05, global_size_m=16.0, global_res_m=0.10)
            self.analyzer = ParkourTraversabilityAnalyzer(profile=args.profile, robot_inflation_radius_m=0.24)
            self.astar = GlobalAStarPlanner(cost_multiplier=2.8)
            self.mppi = ParkourMPPIPlanner(profile=args.profile, num_samples=256, horizon_steps=20, dt=0.10)

            self.robot_pos = np.array([0.0, 0.0, 0.34], dtype=np.float32)
            self.robot_yaw = 0.0
            self.has_odom = False
            self.goal_xy = None
            self.goal_yaw = None
            self.latest_cloud = np.zeros((0, 3), dtype=np.float32)
            self.global_path = None
            self.gate_open = True
            self.seq = 0
            self.tick_cnt = 0

            # Loopback UDP sockets to/from go2_proof_deploy.py
            self.tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.tx_sock.setblocking(False)
            self.rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.rx_sock.bind(("127.0.0.1", int(args.nav_rx_port)))
            self.rx_sock.setblocking(False)

            sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Odometry, args.odom_topic, self._on_odom, sensor_qos)
            self.create_subscription(PointCloud2, args.cloud_topic, self._on_cloud, sensor_qos)
            self.create_subscription(PoseStamped, args.goal_topic, self._on_goal, 10)

            self.pub_grid = self.create_publisher(OccupancyGrid, "/nav/traversability_grid", 5)
            self.pub_gpath = self.create_publisher(Path, "/nav/global_path", 5)
            self.pub_mpath = self.create_publisher(Path, "/nav/mppi_path", 5)
            self.create_timer(1.0 / max(args.rate_hz, 1.0), self._on_timer)
            self.get_logger().info(
                f"PROOF ParkourNavNode ready (profile={args.profile}, TX=127.0.0.1:{args.nav_tx_port}, RX=127.0.0.1:{args.nav_rx_port})"
            )

        def _on_odom(self, msg: Odometry) -> None:
            p_ = msg.pose.pose.position
            q_ = msg.pose.pose.orientation
            self.robot_pos = np.array([float(p_.x), float(p_.y), float(p_.z)], dtype=np.float32)
            self.robot_yaw = quat_to_yaw(float(q_.x), float(q_.y), float(q_.z), float(q_.w))
            if not self.has_odom:
                self.mapper.reset((float(p_.x), float(p_.y)))
                self.has_odom = True

        def _on_cloud(self, msg: PointCloud2) -> None:
            self.latest_cloud = unpack_pointcloud2_xyz(msg)

        def _on_goal(self, msg: PoseStamped) -> None:
            p_ = msg.pose.position
            q_ = msg.pose.orientation
            self.goal_xy = np.array([float(p_.x), float(p_.y)], dtype=np.float32)
            self.goal_yaw = quat_to_yaw(float(q_.x), float(q_.y), float(q_.z), float(q_.w))
            self.global_path = None
            self.mppi.reset()
            self.get_logger().info(f"New goal received: ({p_.x:.2f}, {p_.y:.2f}), yaw={math.degrees(self.goal_yaw):.1f} deg")

        def _poll_lowlevel_status(self) -> None:
            while True:
                try:
                    raw, _ = self.rx_sock.recvfrom(2048)
                except BlockingIOError:
                    break
                except OSError:
                    break
                try:
                    st = json.loads(raw.decode("utf-8"))
                    prev_gate = self.gate_open
                    self.gate_open = bool(st.get("gate_open", True))
                    if self.gate_open != prev_gate:
                        self.global_path = None  # Force instant A* reroute on PROOF gate transition!
                        self.get_logger().warn(f"PROOF gate changed -> gate_open={self.gate_open}; triggering instant reroute!")
                except Exception:
                    continue

        def _send_cmd(self, nav_active: bool, cmd_vel: np.ndarray) -> None:
            self.seq += 1
            payload = {
                "seq": self.seq,
                "ts": time.monotonic(),
                "nav_active": bool(nav_active),
                "vx": round(float(cmd_vel[0]), 4),
                "vy": round(float(cmd_vel[1]), 4),
                "wz": round(float(cmd_vel[2]), 4),
            }
            try:
                self.tx_sock.sendto(json.dumps(payload, separators=(",", ":")).encode("utf-8"), ("127.0.0.1", int(args.nav_tx_port)))
            except OSError:
                pass

        def _publish_viz(self, tmap, global_path, mppi_out) -> None:
            now_msg = self.get_clock().now().to_msg()
            og = OccupancyGrid()
            og.header.stamp = now_msg
            og.header.frame_id = "odom"
            nx, ny = tmap.tier.shape
            og.info.resolution = float(tmap.resolution)
            og.info.width = nx
            og.info.height = ny
            og.info.origin.position.x = float(tmap.origin_x)
            og.info.origin.position.y = float(tmap.origin_y)
            og.info.origin.orientation.w = 1.0

            grid_val = np.full((nx, ny), -1, dtype=np.int8)
            grid_val[tmap.tier == TIER_FLAT] = 0
            grid_val[tmap.tier == TIER_LOW_STEP] = 25
            grid_val[tmap.tier == TIER_MED_PARKOUR] = 50
            grid_val[tmap.tier == TIER_HIGH_PARKOUR] = 75
            grid_val[tmap.lethal] = 100
            # ROS OccupancyGrid is row-major (y, x)
            og.data = grid_val.T.ravel().tolist()
            self.pub_grid.publish(og)

            def _make_path(pts_xy: np.ndarray) -> Path:
                pm = Path()
                pm.header.stamp = now_msg
                pm.header.frame_id = "odom"
                for pt in pts_xy:
                    ps = PoseStamped()
                    ps.header = pm.header
                    ps.pose.position.x = float(pt[0])
                    ps.pose.position.y = float(pt[1])
                    ps.pose.orientation.w = 1.0
                    pm.poses.append(ps)
                return pm

            if global_path is not None and global_path.shape[0] >= 2:
                self.pub_gpath.publish(_make_path(global_path))
            if mppi_out is not None:
                self.pub_mpath.publish(_make_path(mppi_out.best_traj[:, :2]))

        def _on_timer(self) -> None:
            self._poll_lowlevel_status()
            if not self.has_odom:
                self._send_cmd(False, np.zeros(3, dtype=np.float32))
                return

            l_grid, g_grid = self.mapper.update(self.latest_cloud, self.robot_pos, self.robot_yaw)
            local_tmap = self.analyzer.analyze(l_grid, gate_open=self.gate_open)

            if self.goal_xy is None:
                self._send_cmd(False, np.zeros(3, dtype=np.float32))
                if self.tick_cnt % 5 == 0:
                    self._publish_viz(local_tmap, None, None)
                self.tick_cnt += 1
                return

            if self.tick_cnt % 5 == 0 or self.global_path is None:
                g_tmap = self.analyzer.analyze(g_grid, gate_open=self.gate_open)
                self.global_path = self.astar.plan(
                    g_tmap,
                    (float(self.robot_pos[0]), float(self.robot_pos[1])),
                    (float(self.goal_xy[0]), float(self.goal_xy[1])),
                )

            mppi_out = self.mppi.solve(
                robot_xy=self.robot_pos[:2],
                robot_yaw=self.robot_yaw,
                goal_xy=self.goal_xy,
                tmap=local_tmap,
                global_path=self.global_path,
                goal_yaw=self.goal_yaw,
            )
            self._send_cmd(not mppi_out.goal_reached, mppi_out.cmd_vel)

            if self.tick_cnt % 3 == 0:
                self._publish_viz(local_tmap, self.global_path, mppi_out)
            self.tick_cnt += 1

    rclpy.init(args=ros_args)
    node = ParkourNavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._send_cmd(False, np.zeros(3, dtype=np.float32))
        node.tx_sock.close()
        node.rx_sock.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
