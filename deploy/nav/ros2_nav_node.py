#!/usr/bin/env python3
"""ROS 2 High-Level Parkour-Aware & Gate-Aware Autonomy Node (Python 3.8+ / Foxy & Humble).

Bridges 3D SLAM (`Point-LIO` / `dfloreaa/point_lio_ros2`) + RViz2/Foxglove Goal Pose
-> `deploy/nav/` -> Loopback UDP (`127.0.0.1:15001/15002`) -> Real-Time 50 Hz
`deploy/go2_proof_deploy.py --nav_udp`.

CRITICAL GO2 EXTRINSIC CORRECTION:
  On Unitree Go2, the built-in L1 LiDAR (`radar_joint`) is mounted UPSIDE-DOWN
  and pitched 15.09 deg forward/downward at:
    xyz = (0.28945, 0.0, -0.046825) m, rpy = (0.0, 2.8782, 0.0) rad.
  Point-LIO tracks the L1 sensor pose `T_odom_radar` in gravity-aligned `odom`
  (+Z up). This node converts `T_odom_radar` into Go2's exact upright center-of-body
  pose `T_odom_base = T_odom_radar @ inv(T_base_radar)` so `base_yaw = 0` points
  FORWARD (+X) instead of 180 deg backward!

Topics Subscribed:
  - `/aft_mapped_to_init` (nav_msgs/Odometry, from Point-LIO)
  - `/cloud_registered`   (sensor_msgs/PointCloud2, gravity-aligned odom 3D cloud)
  - `/goal_pose`          (geometry_msgs/PoseStamped, clicked in RViz2 / Foxglove)

Topics Published (RViz2 / Foxglove visualization):
  - `/nav/base_odom`           (nav_msgs/Odometry, upright Go2 base pose in odom)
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
    ParkourTraversabilityAnalyzer,
)

# Exact Go2 URDF `radar_joint` (base -> radar): xyz=(0.28945, 0, -0.046825), rpy=(0, 2.8782, 0)
GO2_RADAR_POS_BASE = np.array([0.28945, 0.0, -0.046825], dtype=np.float64)
GO2_RADAR_PITCH_RAD = 2.8782


def _quat_xyzw_to_rot(x: float, y: float, z: float, w: float) -> np.ndarray:
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return np.eye(3, dtype=np.float64)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _rot_to_quat_xyzw(r: np.ndarray) -> tuple[float, float, float, float]:
    tr = float(r[0, 0] + r[1, 1] + r[2, 2])
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    return float(x), float(y), float(z), float(w)


def _make_go2_base_to_radar() -> tuple[np.ndarray, np.ndarray]:
    """Return (R_base_radar, t_base_radar) from Go2 URDF `radar_joint`."""
    c = math.cos(GO2_RADAR_PITCH_RAD)
    s = math.sin(GO2_RADAR_PITCH_RAD)
    r_br = np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)
    return r_br, GO2_RADAR_POS_BASE.copy()


_R_BASE_RADAR, _T_BASE_RADAR = _make_go2_base_to_radar()


def radar_pose_to_base_pose(
    pos_w_radar: np.ndarray,
    quat_xyzw_radar: tuple[float, float, float, float],
    *,
    apply_go2_extrinsic: bool = True,
) -> tuple[np.ndarray, tuple[float, float, float, float], float]:
    """Convert Point-LIO sensor pose T_odom_radar -> upright Go2 T_odom_base.

    Since T_odom_radar = T_odom_base @ T_base_radar:
      R_odom_base = R_odom_radar @ R_base_radar.T
      t_odom_base = t_odom_radar - R_odom_base @ t_base_radar
    """
    p_r = np.asarray(pos_w_radar, dtype=np.float64).reshape(3)
    r_wr = _quat_xyzw_to_rot(*quat_xyzw_radar)
    if not apply_go2_extrinsic:
        yaw = math.atan2(float(r_wr[1, 0]), float(r_wr[0, 0]))
        return p_r.astype(np.float32), quat_xyzw_radar, float(yaw)

    r_wb = r_wr @ _R_BASE_RADAR.T
    p_b = p_r - r_wb @ _T_BASE_RADAR
    yaw = math.atan2(float(r_wb[1, 0]), float(r_wb[0, 0]))
    q_wb = _rot_to_quat_xyzw(r_wb)
    return p_b.astype(np.float32), q_wb, float(yaw)


def unpack_pointcloud2_xyz(msg) -> np.ndarray:
    """Fast vectorized PointCloud2 -> (N, 3) float32 XYZ extraction (Foxy & Humble safe)."""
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
    raw = bytes(msg.data)
    dtype = np.dtype(
        {
            "names": ["x", "y", "z"],
            "formats": ["<f4", "<f4", "<f4"],
            "offsets": [offsets["x"], offsets["y"], offsets["z"]],
            "itemsize": step,
        }
    )
    arr = np.frombuffer(raw, dtype=dtype, count=n_pts)
    return np.column_stack((arr["x"], arr["y"], arr["z"])).astype(np.float32)


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def run_offline_self_test() -> None:
    """Verify exact upside-down Go2 L1 -> upright base extrinsic inversion."""
    q_br = _rot_to_quat_xyzw(_R_BASE_RADAR)
    # Case 1: Go2 sits upright at origin facing +X -> radar pose equals T_base_radar
    pb, qb, yaw = radar_pose_to_base_pose(_T_BASE_RADAR, q_br, apply_go2_extrinsic=True)
    assert np.allclose(pb, [0.0, 0.0, 0.0], atol=1e-5), f"Expected origin, got {pb}"
    assert abs(yaw) < 1e-5, f"Expected yaw=0, got {yaw}"
    r_chk = _quat_xyzw_to_rot(*qb)
    assert np.allclose(r_chk, np.eye(3), atol=1e-5), f"Expected identity base rotation, got {r_chk}"

    # Case 2: Go2 at (2.0, -1.0, 0.34) rotated +90 deg left (+Y)
    r_wb_true = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    p_wb_true = np.array([2.0, -1.0, 0.34], dtype=np.float64)
    p_wr = p_wb_true + r_wb_true @ _T_BASE_RADAR
    q_wr = _rot_to_quat_xyzw(r_wb_true @ _R_BASE_RADAR)
    pb2, _, yaw2 = radar_pose_to_base_pose(p_wr, q_wr, apply_go2_extrinsic=True)
    assert np.allclose(pb2, p_wb_true, atol=1e-5), f"Got {pb2} vs {p_wb_true}"
    assert abs(yaw2 - math.pi / 2.0) < 1e-5, f"Got yaw={yaw2}"
    print("ROS2_NAV_NODE EXTRINSIC SELF-TEST (2/2): PASS")


def main():
    p = argparse.ArgumentParser(description="ROS 2 Parkour-Aware & Gate-Aware Navigation Node for Go2 EDU.")
    p.add_argument("--self_test", action="store_true", help="Run offline extrinsic inversion unit test and exit.")
    p.add_argument("--profile", type=str, default="conservative", choices=["conservative", "standard", "aggressive"])
    p.add_argument("--odom_topic", type=str, default="/aft_mapped_to_init", help="Point-LIO odometry topic.")
    p.add_argument("--cloud_topic", type=str, default="/cloud_registered", help="Point-LIO registered 3D cloud topic.")
    p.add_argument("--goal_topic", type=str, default="/goal_pose", help="Target goal PoseStamped topic.")
    p.add_argument("--no_go2_radar_extrinsic", action="store_true", help="Disable Go2 upside-down L1->base transform (if odom is already upright base).")
    p.add_argument("--slam_only", action="store_true", help="Read-only SLAM monitor mode: log upright base pose & map, NEVER send non-zero cmd_vel.")
    p.add_argument("--nav_tx_port", type=int, default=15001, help="UDP port to send cmd_vel to go2_proof_deploy.py.")
    p.add_argument("--nav_rx_port", type=int, default=15002, help="UDP port to receive PROOF status (gate_open).")
    p.add_argument("--rate_hz", type=float, default=15.0)
    args, ros_args = p.parse_known_args()

    if args.self_test:
        run_offline_self_test()
        return

    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import PointCloud2
    from tf2_ros import TransformBroadcaster

    class ParkourNavNode(Node):
        def __init__(self) -> None:
            super().__init__("proof_parkour_nav")
            self.mapper = RollingElevationMap(local_size_m=6.0, local_res_m=0.05, global_size_m=16.0, global_res_m=0.10)
            self.analyzer = ParkourTraversabilityAnalyzer(profile=args.profile, robot_inflation_radius_m=0.24)
            self.astar = GlobalAStarPlanner(cost_multiplier=2.8)
            self.mppi = ParkourMPPIPlanner(profile=args.profile, num_samples=256, horizon_steps=20, dt=0.10)

            self.apply_extrinsic = not bool(args.no_go2_radar_extrinsic)
            self.slam_only = bool(args.slam_only)
            self.robot_pos = np.array([0.0, 0.0, 0.34], dtype=np.float32)
            self.robot_quat = (0.0, 0.0, 0.0, 1.0)
            self.robot_yaw = 0.0
            self.init_pos = None
            self.has_odom = False
            self.odom_msgs = 0
            self.cloud_msgs = 0
            self.t_start = time.monotonic()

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

            # Use BEST_EFFORT so we seamlessly receive both RELIABLE (Point-LIO) & BEST_EFFORT publishers
            sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(Odometry, args.odom_topic, self._on_odom, sensor_qos)
            self.create_subscription(PointCloud2, args.cloud_topic, self._on_cloud, sensor_qos)
            self.create_subscription(PoseStamped, args.goal_topic, self._on_goal, 10)

            self.pub_base_odom = self.create_publisher(Odometry, "/nav/base_odom", 10)
            self.pub_grid = self.create_publisher(OccupancyGrid, "/nav/traversability_grid", 5)
            self.pub_gpath = self.create_publisher(Path, "/nav/global_path", 5)
            self.pub_mpath = self.create_publisher(Path, "/nav/mppi_path", 5)
            self.tf_br = TransformBroadcaster(self)

            self.create_timer(1.0 / max(args.rate_hz, 1.0), self._on_timer)
            self.get_logger().info(
                f"PROOF ParkourNavNode ready (profile={args.profile}, slam_only={self.slam_only}, "
                f"go2_radar_extrinsic={self.apply_extrinsic}, odom={args.odom_topic}, cloud={args.cloud_topic})"
            )

        def _on_odom(self, msg: Odometry) -> None:
            self.odom_msgs += 1
            p_ = msg.pose.pose.position
            q_ = msg.pose.pose.orientation
            pb, qb, yaw = radar_pose_to_base_pose(
                np.array([float(p_.x), float(p_.y), float(p_.z)], dtype=np.float64),
                (float(q_.x), float(q_.y), float(q_.z), float(q_.w)),
                apply_go2_extrinsic=self.apply_extrinsic,
            )
            self.robot_pos = pb
            self.robot_quat = qb
            self.robot_yaw = yaw
            if not self.has_odom:
                self.init_pos = pb.copy()
                self.mapper.reset((float(pb[0]), float(pb[1])))
                self.has_odom = True

            # Publish upright Go2 base odometry & TF for RViz2/Foxglove
            bo = Odometry()
            bo.header.stamp = msg.header.stamp
            bo.header.frame_id = "odom"
            bo.child_frame_id = "base_link"
            bo.pose.pose.position.x = float(pb[0])
            bo.pose.pose.position.y = float(pb[1])
            bo.pose.pose.position.z = float(pb[2])
            bo.pose.pose.orientation.x = qb[0]
            bo.pose.pose.orientation.y = qb[1]
            bo.pose.pose.orientation.z = qb[2]
            bo.pose.pose.orientation.w = qb[3]
            self.pub_base_odom.publish(bo)

            tf = TransformStamped()
            tf.header.stamp = msg.header.stamp
            tf.header.frame_id = "odom"
            tf.child_frame_id = "base_link"
            tf.transform.translation.x = float(pb[0])
            tf.transform.translation.y = float(pb[1])
            tf.transform.translation.z = float(pb[2])
            tf.transform.rotation.x = qb[0]
            tf.transform.rotation.y = qb[1]
            tf.transform.rotation.z = qb[2]
            tf.transform.rotation.w = qb[3]
            self.tf_br.sendTransform(tf)

        def _on_cloud(self, msg: PointCloud2) -> None:
            self.cloud_msgs += 1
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
                        self.global_path = None
                        self.get_logger().warn(f"PROOF gate changed -> gate_open={self.gate_open}; triggering instant reroute!")
                except Exception:
                    continue

        def _send_cmd(self, nav_active: bool, cmd_vel: np.ndarray) -> None:
            if self.slam_only:
                nav_active = False
                cmd_vel = np.zeros(3, dtype=np.float32)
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

            if self.slam_only or self.goal_xy is None:
                self._send_cmd(False, np.zeros(3, dtype=np.float32))
                if self.tick_cnt % 5 == 0:
                    self._publish_viz(local_tmap, None, None)
                if self.slam_only and self.tick_cnt % 15 == 0:
                    dur = max(time.monotonic() - self.t_start, 1e-3)
                    d0 = float(np.linalg.norm(self.robot_pos - self.init_pos)) if self.init_pos is not None else 0.0
                    valid_h = l_grid.height[l_grid.hits > 0]
                    h_str = f"z_map=[{np.percentile(valid_h, 5):.2f},{np.percentile(valid_h, 95):.2f}]m" if valid_h.size > 10 else "z_map=empty"
                    self.get_logger().info(
                        f"[SLAM] odom={self.odom_msgs/dur:4.1f}Hz cloud={self.cloud_msgs/dur:4.1f}Hz | "
                        f"base=({self.robot_pos[0]:+.2f},{self.robot_pos[1]:+.2f},{self.robot_pos[2]:+.2f})m "
                        f"yaw={math.degrees(self.robot_yaw):+5.1f}deg | dist_origin={d0:.2f}m | {h_str}"
                    )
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
