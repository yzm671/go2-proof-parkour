#!/usr/bin/env python3
"""Zero-lag 250 Hz ROS 2 IMU relay for Unitree Go2 L1 -> Point-LIO (Python 3.8+ / Foxy & Humble).

Why this relay exists (proven in Sections 11-13 live Go2 hardware diagnostics):
  1) Go2's built-in `/utlidar/imu` 250 Hz gyroscope is clean, zero-lag, and co-aligned with
     `/utlidar/cloud`, whereas its `linear_acceleration` is firmware-filtered with 2-4 s lag
     and a 167.6 deg conflict with the physical upside-down chin-mounted L1 frame.
  2) Disabling accel updates via `satu_acc: 0.0` in Point-LIO's 30-state output model left
     `state_out.acc` completely unmeasured while still receiving `acc_cov_output` process noise,
     producing a 3rd-order (pos <- vel <- acc) `~0.2 Hz` growing sinusoidal resonance!
  3) Republishing `/utlidar/imu` -> `/utlidar/imu_gyro_only` with bit-identical `header.stamp`
     and `angular_velocity` while zeroing `linear_acceleration = (0, 0, 0)` enables Point-LIO's
     24-state input model (`use_imu_as_input: true`, `gravity_align: false`, `gravity_init: [0,0,0]`,
     `b_acc_cov: 1e-9`, `acc_cov_input: 50.0`):
       - `s.acc` state does NOT exist (`Ka = 0` identically -> 3rd-order resonance impossible!)
       - Full 250 Hz clean L1 gyroscope drives `rot_dot = gyro - bg` directly (zero `omg` lag!)
       - Pure 2nd-order `(pos, vel)` LiDAR-updated translational model (`0.00 Hz` damped poles).

Usage:
  /usr/bin/python3 deploy/slam/go2_imu_relay.py --self_test
  /usr/bin/python3 deploy/slam/go2_imu_relay.py --in_topic /utlidar/imu --out_topic /utlidar/imu_gyro_only
"""

from __future__ import annotations

import argparse
import math
import signal
import sys
import time
from dataclasses import dataclass


@dataclass
class RelayStats:
    forwarded: int = 0
    dropped_nonfinite: int = 0
    dropped_nonmonotonic: int = 0
    last_stamp_ns: int = -1


def sanitize_imu_sample(
    stamp_ns: int,
    wx: float,
    wy: float,
    wz: float,
    stats: RelayStats,
) -> tuple[bool, tuple[float, float, float], tuple[float, float, float]]:
    """Validate gyro finiteness & monotonic timestamp; return (ok, gyro_xyz, zero_acc_xyz)."""
    if not (math.isfinite(wx) and math.isfinite(wy) and math.isfinite(wz)):
        stats.dropped_nonfinite += 1
        return False, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    if stamp_ns <= stats.last_stamp_ns:
        stats.dropped_nonmonotonic += 1
        return False, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    stats.last_stamp_ns = stamp_ns
    stats.forwarded += 1
    return True, (float(wx), float(wy), float(wz)), (0.0, 0.0, 0.0)


def run_self_test() -> int:
    stats = RelayStats()
    ok1, g1, a1 = sanitize_imu_sample(1_000_000_000, 0.1, -0.2, 0.3, stats)
    assert ok1 and g1 == (0.1, -0.2, 0.3) and a1 == (0.0, 0.0, 0.0), "valid sample failed"

    # Duplicate / out-of-order timestamp must be dropped to prevent Point-LIO `imu loop back`
    ok2, _, _ = sanitize_imu_sample(1_000_000_000, 0.1, 0.0, 0.0, stats)
    ok3, _, _ = sanitize_imu_sample(999_000_000, 0.1, 0.0, 0.0, stats)
    assert (not ok2) and (not ok3) and stats.dropped_nonmonotonic == 2, "monotonic guard failed"

    # Non-finite gyro must be dropped without advancing last_stamp_ns
    ok4, _, _ = sanitize_imu_sample(1_004_000_000, float("nan"), 0.0, 0.0, stats)
    ok5, _, _ = sanitize_imu_sample(1_004_000_000, 0.0, float("inf"), 0.0, stats)
    assert (not ok4) and (not ok5) and stats.dropped_nonfinite == 2, "finite guard failed"

    # Next valid sample at 1_004_000_000 still passes because NaN did not corrupt last_stamp_ns
    ok6, g6, a6 = sanitize_imu_sample(1_004_000_000, -0.5, 0.4, 1.2, stats)
    assert ok6 and g6 == (-0.5, 0.4, 1.2) and a6 == (0.0, 0.0, 0.0), "recovery after NaN failed"
    assert stats.forwarded == 2, f"unexpected forwarded count: {stats.forwarded}"

    print("GO2_IMU_RELAY SELF-TEST (4/4): PASS")
    return 0


def run_relay(in_topic: str, out_topic: str) -> int:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu

    class Go2GyroOnlyImuRelay(Node):
        def __init__(self) -> None:
            super().__init__("go2_imu_gyro_relay")
            # Match Point-LIO's patched SensorDataQoS() (BEST_EFFORT) with generous 50-sample depth (~200 ms)
            qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=50,
                reliability=ReliabilityPolicy.BEST_EFFORT,
            )
            self._stats = RelayStats()
            self._t0 = time.monotonic()
            self._last_rx_mono = 0.0
            self._max_gap_ms = 0.0
            self._announced_stream = False
            self._pub = self.create_publisher(Imu, out_topic, qos)
            self._sub = self.create_subscription(Imu, in_topic, self._on_imu, qos)
            self.get_logger().info(
                f"[IMU_RELAY] Ready: {in_topic} -> {out_topic} (gyro=PASS_VERBATIM, acc=ZERO, qos=BEST_EFFORT/50)"
            )

        def _on_imu(self, msg: Imu) -> None:
            now_m = time.monotonic()
            if self._last_rx_mono > 0.0:
                gap_ms = (now_m - self._last_rx_mono) * 1000.0
                if gap_ms > self._max_gap_ms:
                    self._max_gap_ms = gap_ms
                if gap_ms > 80.0:
                    self.get_logger().warn(
                        f"[IMU_RELAY][GAP] raw {in_topic} wall-clock gap={gap_ms:.1f}ms (fwd={self._stats.forwarded})"
                    )
            self._last_rx_mono = now_m

            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            ok, gyr, acc = sanitize_imu_sample(
                stamp_ns,
                msg.angular_velocity.x,
                msg.angular_velocity.y,
                msg.angular_velocity.z,
                self._stats,
            )
            if not ok:
                return

            out = Imu()
            out.header = msg.header
            out.orientation.x = 0.0
            out.orientation.y = 0.0
            out.orientation.z = 0.0
            out.orientation.w = 1.0
            out.orientation_covariance[0] = -1.0
            out.angular_velocity.x = gyr[0]
            out.angular_velocity.y = gyr[1]
            out.angular_velocity.z = gyr[2]
            out.angular_velocity_covariance = msg.angular_velocity_covariance
            out.linear_acceleration.x = acc[0]
            out.linear_acceleration.y = acc[1]
            out.linear_acceleration.z = acc[2]
            out.linear_acceleration_covariance = [0.0] * 9
            self._pub.publish(out)

            if (not self._announced_stream) and self._stats.forwarded >= 250:
                self._announced_stream = True
                dt = max(time.monotonic() - self._t0, 1e-3)
                hz = self._stats.forwarded / dt
                self.get_logger().info(
                    f"[IMU_RELAY] Streaming {hz:.1f} Hz on {out_topic} "
                    f"(fwd={self._stats.forwarded}, drop_mono={self._stats.dropped_nonmonotonic}, "
                    f"drop_nan={self._stats.dropped_nonfinite})"
                )

    stop_requested = [False]

    def _handle_sig(_signum, _frame) -> None:
        stop_requested[0] = True

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    rclpy.init()
    node = Go2GyroOnlyImuRelay()
    try:
        while rclpy.ok() and not stop_requested[0]:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description="Zero-lag 250 Hz gyro-only IMU relay for Go2 L1 -> Point-LIO")
    ap.add_argument("--in_topic", type=str, default="/utlidar/imu")
    ap.add_argument("--out_topic", type=str, default="/utlidar/imu_gyro_only")
    ap.add_argument("--self_test", action="store_true", help="Run offline unit self-test (no ROS 2 needed)")
    args = ap.parse_args()

    if args.self_test:
        return run_self_test()
    return run_relay(args.in_topic, args.out_topic)


if __name__ == "__main__":
    sys.exit(main())
