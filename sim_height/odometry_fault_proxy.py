#!/usr/bin/env python3
"""Transparent MAVLink UDP proxy between bin/main (via socat) and PX4 (14580).

Features:
  - Bit-exact pass-through by default (drift=0, blackout=0)
  - Logs real OpenVINS ODOMETRY packets (x, y, z, vx, vy, vz, quality) to CSV
  - Optional controlled Z-axis drift injection (--z-drift-mps) into ODOMETRY.z
    (re-encodes MAVLink v2 frame cleanly with valid CRC) for reproducible A/B/C/D
    stress testing on top of live OpenVINS
  - Optional VIO blackout window (--blackout-after-s / --blackout-dur-s) to test
    optical-flow fallback during VIO dropout
"""

from __future__ import annotations

import argparse
import csv
import os
import select
import signal
import socket
import sys
import time

from pymavlink.dialects.v20 import common as mavlink2


running = True


def on_sig(_sig, _frame):
    global running
    running = False


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--px4-host", default="127.0.0.1")
    parser.add_argument("--px4-remote-port", type=int, default=14580)
    parser.add_argument("--px4-local-port", type=int, default=14540)
    parser.add_argument("--client-bind-port", type=int, default=14640)
    parser.add_argument("--z-drift-mps", type=float, default=0.0,
                        help="Synthetic NED Z drift rate (m/s, negative = drifts upward) added after motion starts")
    parser.add_argument("--blackout-after-s", type=float, default=-1.0,
                        help="Drop ODOMETRY packets starting N seconds after first ODOMETRY")
    parser.add_argument("--blackout-dur-s", type=float, default=0.0)
    parser.add_argument("--log-csv", default="")
    args = parser.parse_args()

    signal.signal(signal.SIGINT, on_sig)
    signal.signal(signal.SIGTERM, on_sig)

    # Socket facing PX4 (binds 14540, sends to 14580)
    sock_px4 = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_px4.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock_px4.bind(("0.0.0.0", args.px4_local_port))
    sock_px4.setblocking(False)
    px4_addr = (args.px4_host, args.px4_remote_port)

    # Socket facing socat / bin/main (binds 14640, learns peer addr dynamically)
    sock_cli = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_cli.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock_cli.bind(("0.0.0.0", args.client_bind_port))
    sock_cli.setblocking(False)
    cli_addr = None

    mav_parse = mavlink2.MAVLink(None)
    mav_parse.robust_parsing = True
    mav_tx = mavlink2.MAVLink(None, srcSystem=1, srcComponent=197)

    csv_file = None
    csv_writer = None
    if args.log_csv:
        os.makedirs(os.path.dirname(args.log_csv) or ".", exist_ok=True)
        csv_file = open(args.log_csv, "w", newline="", encoding="utf-8")
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow([
            "t_s", "vio_x", "vio_y", "vio_z_raw", "vio_z_sent",
            "vio_vx", "vio_vy", "vio_vz", "quality", "reset_counter", "dropped"
        ])

    t0 = None
    odo_start_t = None
    motion_start_t = None
    odo_count = 0
    dropped_count = 0

    print(
        f"[odo_proxy] PX4 {args.px4_local_port}<->{args.px4_remote_port} | "
        f"client port {args.client_bind_port} | z_drift={args.z_drift_mps:+.4f}m/s | "
        f"blackout=({args.blackout_after_s}s, {args.blackout_dur_s}s)",
        flush=True,
    )

    try:
        while running:
            rlist, _, _ = select.select([sock_px4, sock_cli], [], [], 0.05)
            now = time.monotonic()
            if t0 is None:
                t0 = now

            if sock_px4 in rlist:
                while True:
                    try:
                        data, _ = sock_px4.recvfrom(4096)
                    except BlockingIOError:
                        break
                    if cli_addr is not None:
                        sock_cli.sendto(data, cli_addr)

            if sock_cli in rlist:
                while True:
                    try:
                        data, addr = sock_cli.recvfrom(4096)
                    except BlockingIOError:
                        break
                    cli_addr = addr

                    need_inspect = (
                        args.z_drift_mps != 0.0
                        or args.blackout_dur_s > 0.0
                        or csv_writer is not None
                    )
                    if not need_inspect:
                        sock_px4.sendto(data, px4_addr)
                        continue

                    msgs = mav_parse.parse_buffer(data)
                    if not msgs:
                        sock_px4.sendto(data, px4_addr)
                        continue

                    # Fast path if no ODOMETRY message is in this UDP datagram
                    has_odo = any(m.get_type() == "ODOMETRY" for m in msgs)
                    if not has_odo:
                        sock_px4.sendto(data, px4_addr)
                        continue

                    for m in msgs:
                        if m.get_type() != "ODOMETRY":
                            sock_px4.sendto(m.get_msgbuf(), px4_addr)
                            continue

                        odo_count += 1
                        if odo_start_t is None:
                            odo_start_t = now
                        if motion_start_t is None and (abs(m.z) > 0.15 or abs(m.x) > 0.15 or abs(m.y) > 0.15):
                            motion_start_t = now

                        elapsed_odo = now - odo_start_t
                        in_blackout = (
                            args.blackout_after_s >= 0.0
                            and args.blackout_dur_s > 0.0
                            and args.blackout_after_s <= elapsed_odo <= (args.blackout_after_s + args.blackout_dur_s)
                        )

                        z_raw = float(m.z)
                        z_sent = z_raw
                        if motion_start_t is not None and args.z_drift_mps != 0.0:
                            # Inject smooth linear Z drift (in FRD/NED Z) once airborne
                            z_sent = z_raw + args.z_drift_mps * (now - motion_start_t)

                        if csv_writer is not None:
                            csv_writer.writerow([
                                f"{now - t0:.3f}",
                                f"{m.x:.4f}", f"{m.y:.4f}", f"{z_raw:.4f}", f"{z_sent:.4f}",
                                f"{m.vx:.4f}", f"{m.vy:.4f}", f"{m.vz:.4f}",
                                int(m.quality), int(m.reset_counter), int(in_blackout),
                            ])

                        if in_blackout:
                            dropped_count += 1
                            continue

                        if args.z_drift_mps == 0.0:
                            sock_px4.sendto(m.get_msgbuf(), px4_addr)
                        else:
                            mav_tx.srcSystem = m.get_srcSystem()
                            mav_tx.srcComponent = m.get_srcComponent()
                            rebuilt = mav_tx.odometry_encode(
                                m.time_usec,
                                m.frame_id,
                                m.child_frame_id,
                                m.x, m.y, z_sent,
                                m.q,
                                m.vx, m.vy, m.vz,
                                m.rollspeed, m.pitchspeed, m.yawspeed,
                                m.pose_covariance,
                                m.velocity_covariance,
                                m.reset_counter,
                                m.estimator_type,
                                m.quality,
                            )
                            sock_px4.sendto(rebuilt.pack(mav_tx), px4_addr)
    finally:
        if csv_file is not None:
            csv_file.close()
        sock_px4.close()
        sock_cli.close()
        print(f"[odo_proxy] Stopped. odo_count={odo_count} dropped={dropped_count}", flush=True)

    return 0


if __name__ == "__main__":
    sys.exit(main())
