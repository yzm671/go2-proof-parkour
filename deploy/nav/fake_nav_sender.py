#!/usr/bin/env python3
"""Minimal Phase 0 bench-test sender for verifying `go2_proof_deploy.py --nav_udp`.

Publishes gentle, low-speed cmd_vel packets to `127.0.0.1:15001` at 20 Hz and
prints live low-level status (auto_mode, gate_open, tilt_deg) received on
`127.0.0.1:15002`.

Safe Phase 0 hardware test procedure (flat ground, tethered/spotted):
  1. Terminal 1: python3 deploy/go2_proof_deploy.py --iface <IFACE> --release_sport --nav_udp --max_vx 0.60
  2. Press Remote [Start] to stand up smoothly into WALK (MANUAL mode).
  3. Terminal 2: python3 deploy/nav/fake_nav_sender.py --vx 0.30 --wz 0.0
  4. Hold Remote [A] for 0.2 s -> Go2 enters AUTO and walks forward gently at 0.30 m/s!
  5. Test instant human takeover: nudge any joystick stick or press [Y] -> instant MANUAL!
  6. Test watchdog safety: press Ctrl+C in Terminal 2 while in AUTO -> Go2 smoothly stops within 0.30 s!
"""

from __future__ import annotations

import argparse
import json
import socket
import time


def main() -> None:
    p = argparse.ArgumentParser(description="Safe low-speed UDP sender to bench-test go2_proof_deploy.py --nav_udp.")
    p.add_argument("--vx", type=float, default=0.30, help="Gentle test forward speed (m/s).")
    p.add_argument("--vy", type=float, default=0.0, help="Gentle test lateral speed (m/s).")
    p.add_argument("--wz", type=float, default=0.0, help="Gentle test yaw rate (rad/s).")
    p.add_argument("--tx_port", type=int, default=15001)
    p.add_argument("--rx_port", type=int, default=15002)
    p.add_argument("--rate_hz", type=float, default=20.0)
    args = p.parse_args()

    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    rx.bind(("127.0.0.1", int(args.rx_port)))
    rx.setblocking(False)

    seq = 0
    dt = 1.0 / max(args.rate_hz, 1.0)
    last_status = {}
    print(f"[FAKE_NAV] Sending ({args.vx:+.2f}, {args.vy:+.2f}, {args.wz:+.2f}) @ {args.rate_hz:.0f} Hz -> 127.0.0.1:{args.tx_port} (Ctrl+C to test 0.30s watchdog)")
    try:
        while True:
            seq += 1
            pkt = {
                "seq": seq,
                "ts": time.monotonic(),
                "nav_active": True,
                "vx": float(args.vx),
                "vy": float(args.vy),
                "wz": float(args.wz),
            }
            tx.sendto(json.dumps(pkt).encode("utf-8"), ("127.0.0.1", int(args.tx_port)))

            while True:
                try:
                    raw, _ = rx.recvfrom(2048)
                    last_status = json.loads(raw.decode("utf-8"))
                except BlockingIOError:
                    break
                except Exception:
                    break

            if seq % 10 == 0:
                print(
                    f"\r[STATUS] state={last_status.get('state', '?')} auto={last_status.get('auto_mode', '?')} "
                    f"gate_open={last_status.get('gate_open', '?')} tilt={last_status.get('tilt_deg', '?')}deg "
                    f"cmd={last_status.get('cmd_vel', '?')}   ",
                    end="",
                    flush=True,
                )
            time.sleep(dt)
    except KeyboardInterrupt:
        print("\n[FAKE_NAV] Stopped! Low-level watchdog should smoothly brake Go2 to 0 within 0.30 s.")
    finally:
        tx.close()
        rx.close()


if __name__ == "__main__":
    main()
