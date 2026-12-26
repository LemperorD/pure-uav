#!/usr/bin/env python3
"""Closed-loop PX4 SITL + Gazebo height-reference experiment runner.

Connects to:
  - PX4 Onboard MAVLink UDP (14540)
  - gz_lidar_bridge native pure-uav RMLD UDP (14542)
  - gz_lidar_bridge Ground-Truth JSON UDP (14543)

Modes:
  --mode multi_ref       (Recommended) PX4 EKF2_RNG_CTRL=0; onboard HeightEstimator
                         handles dock-relative takeoff -> world-height handover ->
                         clearance-guarded cruise over dock edge, obstacle box, and
                         ramp -> laser-guided landing on remote 1.20 m upper pad.
  --mode terrain_follow  PX4 EKF2_RNG_CTRL=0; onboard HeightEstimator runs
                         TERRAIN_FOLLOW mode along the same course.
  --mode px4_rng_fusion  (Negative control) Injects downward DISTANCE_SENSOR into
                         PX4 and sets EKF2_RNG_CTRL=2 + EKF2_HGT_REF=2 so PX4 uses
                         rangefinder as primary height, reproducing the classic
                         altitude-drop bug when flying off a 1.50 m dock platform.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import select
import socket
import struct
import sys
import time
from typing import Dict, List, Optional, Tuple

from pymavlink import mavutil

from height_estimator import HeightEstimator, HeightReferenceManager, true_terrain_height


MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
PX4_CUSTOM_MAIN_MODE_AUTO = 4
PX4_CUSTOM_SUB_MODE_AUTO_LAND = 6

# Ignore velocity, accel, yaw_rate -> pure position + yaw control.
TYPE_MASK_POS_YAW = 0b0000_1001_1111_1000
# Ignore position X/Y/Z? No: we also use pure position+yaw or XY-pos + Z-vel for landing.
TYPE_MASK_XY_POS_Z_VEL_YAW = 0b0000_1001_1101_1100


class UdpSensorHub:
    """Non-blocking receiver for RMLD rangefinder (14542) and GT JSON (14543)."""

    def __init__(self, range_port: int = 14542, state_port: int = 14543) -> None:
        self.range_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.range_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.range_sock.bind(("0.0.0.0", range_port))
        self.range_sock.setblocking(False)

        self.state_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.state_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.state_sock.bind(("0.0.0.0", state_port))
        self.state_sock.setblocking(False)

        self.range_m: Optional[float] = None
        self.range_t: Optional[float] = None
        self.range_count = 0

        self.truth: Dict[str, float] = {}
        self.truth_ok = False
        self.truth_t: Optional[float] = None

    def poll(self, now_s: float) -> None:
        while True:
            try:
                data, _ = self.range_sock.recvfrom(64)
            except BlockingIOError:
                break
            if len(data) >= 8 and data[:4] == b"RMLD":
                (val,) = struct.unpack("<f", data[4:8])
                if math.isfinite(val) and 0.02 <= val <= 15.0:
                    self.range_m = val
                    self.range_t = now_s
                    self.range_count += 1

        while True:
            try:
                data, _ = self.state_sock.recvfrom(1024)
            except BlockingIOError:
                break
            try:
                pkt = json.loads(data.decode("utf-8"))
                if pkt.get("truth_ok"):
                    self.truth = pkt
                    self.truth_ok = True
                    self.truth_t = now_s
            except (UnicodeDecodeError, json.JSONDecodeError):
                pass

    def close(self) -> None:
        self.range_sock.close()
        self.state_sock.close()


class Px4Client:
    """Thin pymavlink wrapper for PX4 SITL parameter setup, telemetry, and Offboard."""

    def __init__(self, uri: str = "udpin:0.0.0.0:14540") -> None:
        self.mav = mavutil.mavlink_connection(uri)
        self.boot_t0 = time.monotonic()

        self.ned_x = 0.0
        self.ned_y = 0.0
        self.ned_z = 0.0
        self.ned_vx = 0.0
        self.ned_vy = 0.0
        self.ned_vz = 0.0
        self.has_local_pos = False
        self.local_pos_t = 0.0

        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.has_att = False

        self.armed = False
        self.main_mode = 0
        self.sub_mode = 0
        self.landed_state = 0
        self.statustexts: List[str] = []

    def wait_connection(self, timeout_s: float = 20.0) -> None:
        print("[MAV] Waiting for PX4 heartbeat...", flush=True)
        hb = self.mav.wait_heartbeat(timeout=timeout_s)
        if hb is None:
            raise RuntimeError("Timed out waiting for PX4 heartbeat")
        print(
            f"[MAV] Connected: sys={self.mav.target_system} comp={self.mav.target_component}",
            flush=True,
        )

    def poll(self) -> None:
        now = time.monotonic()
        while True:
            msg = self.mav.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "LOCAL_POSITION_NED":
                self.ned_x = float(msg.x)
                self.ned_y = float(msg.y)
                self.ned_z = float(msg.z)
                self.ned_vx = float(msg.vx)
                self.ned_vy = float(msg.vy)
                self.ned_vz = float(msg.vz)
                self.has_local_pos = True
                self.local_pos_t = now
            elif mtype == "ATTITUDE":
                self.roll = float(msg.roll)
                self.pitch = float(msg.pitch)
                self.yaw = float(msg.yaw)
                self.has_att = True
            elif mtype == "HEARTBEAT" and msg.get_srcSystem() == self.mav.target_system:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.main_mode = (msg.custom_mode >> 16) & 0xFF
                self.sub_mode = (msg.custom_mode >> 24) & 0xFF
            elif mtype == "EXTENDED_SYS_STATE":
                self.landed_state = int(msg.landed_state)
            elif mtype == "STATUSTEXT":
                text = str(msg.text).strip()
                if text:
                    self.statustexts.append(text)
                    print(f"[PX4] {text}", flush=True)

    def set_param_int(self, name: str, value: int, timeout_s: float = 2.0) -> bool:
        # PX4 MAVLink PARAM_SET expects int32 reinterpreted as IEEE754 float when type=INT32.
        as_float = struct.unpack("<f", struct.pack("<i", int(value)))[0]
        self.mav.mav.param_set_send(
            self.mav.target_system,
            self.mav.target_component,
            name.encode("ascii"),
            as_float,
            mavutil.mavlink.MAV_PARAM_TYPE_INT32,
        )
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            msg = self.mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
            if msg is not None and msg.param_id.strip("\x00") == name:
                return True
        return False

    def set_param_float(self, name: str, value: float, timeout_s: float = 2.0) -> bool:
        self.mav.mav.param_set_send(
            self.mav.target_system,
            self.mav.target_component,
            name.encode("ascii"),
            float(value),
            mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
        )
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            msg = self.mav.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
            if msg is not None and msg.param_id.strip("\x00") == name:
                return True
        return False

    def send_distance_sensor(self, range_m: float) -> None:
        """Inject downward DISTANCE_SENSOR into PX4 (only for px4_rng_fusion baseline)."""
        time_ms = int((time.monotonic() - self.boot_t0) * 1000.0) & 0xFFFFFFFF
        cm = int(max(5, min(1500, round(range_m * 100.0))))
        self.mav.mav.distance_sensor_send(
            time_ms,
            5,     # min_distance cm
            1500,  # max_distance cm
            cm,    # current_distance cm
            mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,
            0,     # id
            mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270,  # 8 = straight down
            2,     # covariance cm
        )

    def send_setpoint_ned(self, n: float, e: float, d: float, yaw: float = 0.0) -> None:
        time_ms = int((time.monotonic() - self.boot_t0) * 1000.0) & 0xFFFFFFFF
        self.mav.mav.set_position_target_local_ned_send(
            time_ms,
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            TYPE_MASK_POS_YAW,
            float(n),
            float(e),
            float(d),
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            float(yaw),
            0.0,
        )

    def set_offboard(self) -> None:
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            PX4_CUSTOM_MAIN_MODE_OFFBOARD,
            0, 0, 0, 0, 0,
        )

    def set_auto_land(self) -> None:
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE,
            0,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            PX4_CUSTOM_MAIN_MODE_AUTO,
            PX4_CUSTOM_SUB_MODE_AUTO_LAND,
            0, 0, 0, 0,
        )

    def arm(self, arm_flag: bool = True, force: bool = False) -> None:
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1.0 if arm_flag else 0.0,
            21196.0 if force else 0.0,
            0, 0, 0, 0, 0,
        )


def run_experiment(args: argparse.Namespace) -> str:
    os.makedirs(args.log_dir, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(args.log_dir, f"{args.mode}_{ts}.csv")

    hub = UdpSensorHub(args.range_port, args.state_port)
    px4 = Px4Client(args.mavlink_uri)
    px4.wait_connection(timeout_s=25.0)

    # Configure PX4 SITL parameters for clean offboard flight and selected EKF height strategy.
    print(f"[EXP] Configuring PX4 parameters for mode={args.mode} ...", flush=True)
    px4.set_param_int("COM_RCL_EXCEPT", 4)      # Allow Offboard without RC
    px4.set_param_int("NAV_RCL_ACT", 0)
    px4.set_param_int("NAV_DLL_ACT", 0)
    px4.set_param_int("COM_ARM_WO_GPS", 1)
    px4.set_param_float("MPC_XY_VEL_MAX", 2.0)
    px4.set_param_float("MPC_Z_VEL_MAX_UP", 1.2)
    px4.set_param_float("MPC_Z_VEL_MAX_DN", 0.8)

    if args.mode == "px4_rng_fusion":
        # Anti-pattern: tell PX4 EKF2 to unconditionally fuse rangefinder as primary height!
        px4.set_param_int("EKF2_RNG_CTRL", 2)   # Enabled (always fuse)
        px4.set_param_int("EKF2_HGT_REF", 2)    # Range sensor as primary height reference
        px4.set_param_float("EKF2_RNG_A_HMAX", 10.0)
        px4.set_param_float("EKF2_RNG_GATE", 20.0)  # Large gate to demonstrate unguarded fusion
        px4.set_param_float("EKF2_RNG_NOISE", 0.05)
        px4.set_param_float("EKF2_MIN_RNG", 0.197)
        print("[EXP] PX4 set to EKF2_RNG_CTRL=2, EKF2_HGT_REF=2 (naive range-as-primary-height baseline)", flush=True)
    else:
        # Recommended: PX4 does NOT use rangefinder as primary global altitude.
        px4.set_param_int("EKF2_RNG_CTRL", 0)
        px4.set_param_int("EKF2_HGT_REF", 0)    # Baro (clean in SITL without terrain coupling)
        print("[EXP] PX4 set to EKF2_RNG_CTRL=0, EKF2_HGT_REF=0 (decoupled multi-reference architecture)", flush=True)

    # Wait for fresh LOCAL_POSITION_NED + lidar + ground truth, and let EKF baro settle on dock.
    print("[EXP] Waiting for EKF local position and downward lidar to settle on dock...", flush=True)
    t_wait = time.monotonic()
    cal_ranges: List[float] = []
    cal_ned_z: List[float] = []
    cal_truth_z: List[float] = []
    while time.monotonic() - t_wait < 25.0:
        now = time.monotonic()
        px4.poll()
        hub.poll(now)
        if args.mode == "px4_rng_fusion" and hub.range_m is not None:
            px4.send_distance_sensor(hub.range_m)
        if px4.has_local_pos and hub.range_m is not None and hub.truth_ok:
            cal_ranges.append(hub.range_m)
            cal_ned_z.append(px4.ned_z)
            cal_truth_z.append(float(hub.truth["z"]))
            if len(cal_ned_z) > 25:
                cal_ranges.pop(0)
                cal_ned_z.pop(0)
                cal_truth_z.pop(0)
            if len(cal_ned_z) >= 25:
                mean_z = sum(cal_ned_z) / len(cal_ned_z)
                std_z = math.sqrt(sum((v - mean_z) ** 2 for v in cal_ned_z) / len(cal_ned_z))
                if std_z < 0.03 and abs(px4.ned_vz) < 0.08:
                    break
        time.sleep(0.04)

    if len(cal_ranges) < 10:
        raise RuntimeError(
            f"Incomplete sensor streams: local_pos={px4.has_local_pos}, "
            f"range_cnt={hub.range_count}, truth_ok={hub.truth_ok}"
        )

    dock_world_z = 1.50
    sensor_to_skids_m = sum(cal_ranges) / len(cal_ranges)
    ekf_dock_ned_z = sum(cal_ned_z) / len(cal_ned_z)
    truth_dock_model_z = sum(cal_truth_z) / len(cal_truth_z)
    # Offset from Gazebo x500_0 model origin to landing skids bottom (~+0.013 m).
    model_to_skids_z = dock_world_z - truth_dock_model_z
    # World ENU Z corresponding to PX4 local NED z = 0:
    # on dock, world_z_skids = dock_world_z = ekf_origin_world_z - ekf_dock_ned_z
    ekf_origin_world_z = dock_world_z + ekf_dock_ned_z

    print(
        f"[CAL] Dock Z={dock_world_z:.2f}m | lidar_on_dock={sensor_to_skids_m:.3f}m | "
        f"ekf_dock_ned_z={ekf_dock_ned_z:.3f}m | model_to_skids={model_to_skids_z:+.3f}m",
        flush=True,
    )

    # Extra wait if px4_rng_fusion needs EKF2 to latch onto DISTANCE_SENSOR.
    if args.mode == "px4_rng_fusion":
        t_fuse = time.monotonic()
        while time.monotonic() - t_fuse < 2.5:
            now = time.monotonic()
            px4.poll()
            hub.poll(now)
            if hub.range_m is not None:
                px4.send_distance_sensor(hub.range_m)
            time.sleep(0.02)
        ekf_dock_ned_z = px4.ned_z
        ekf_origin_world_z = dock_world_z + ekf_dock_ned_z

    estimator = HeightEstimator(
        sensor_to_skids_m=sensor_to_skids_m,
        step_threshold_m=0.28,
        step_confirm_frames=2,
    )
    ref_mgr = HeightReferenceManager(max_climb_rate_mps=0.70, max_descent_rate_mps=0.45)

    # Mission parameters
    takeoff_agl_m = args.takeoff_agl          # default 1.00 m above 1.50 m dock -> Z_w = 2.50 m
    mission_world_z = dock_world_z + takeoff_agl_m
    min_clearance_m = args.min_clearance      # default 1.45 m
    desired_agl_m = args.desired_agl          # default 1.20 m (for terrain_follow)
    cruise_speed_mps = args.cruise_speed      # default 1.00 m/s
    end_east_m = args.end_x                   # default 14.70 m (center of 1.20 m upper pad)

    phase = "PRESTREAM"
    phase_t0 = time.monotonic()
    exp_t0 = phase_t0
    cmd_east = 0.0
    cmd_north = 0.0
    cmd_world_z = dock_world_z
    ctrl_mode = "DECK_RELATIVE"
    last_req_t = 0.0
    last_log_print_t = 0.0
    last_loop_t = time.monotonic()
    touchdown_since: Optional[float] = None
    hover_settled_since: Optional[float] = None

    # Metrics tracking
    exit_dock_truth_zs: List[float] = []
    obstacle_truth_zs: List[float] = []
    ground_errors_flat_and_ramp: List[float] = []
    jump_events: List[Tuple[float, float, str, float]] = []
    prev_jump_count = 0

    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "t_s", "phase", "ctrl_mode",
            "truth_x", "truth_y", "truth_z_skids", "true_terrain_z",
            "ekf_e", "ekf_n", "ekf_z_world",
            "cmd_e", "cmd_z_world",
            "raw_range_m", "est_agl_m", "est_ground_z",
            "terrain_state", "range_valid",
            "roll_deg", "pitch_deg", "armed",
        ])

        print(f"[EXP] Starting closed-loop flight -> logging to {csv_path}", flush=True)

        while True:
            now = time.monotonic()
            dt = max(0.01, min(0.15, now - last_loop_t))
            last_loop_t = now
            t_exp = now - exp_t0

            px4.poll()
            hub.poll(now)

            if args.mode == "px4_rng_fusion" and hub.range_m is not None:
                px4.send_distance_sensor(hub.range_m)

            # Current EKF world skids Z (ENU, +Z up)
            ekf_world_z = ekf_origin_world_z - px4.ned_z
            ekf_world_vz = -px4.ned_vz
            v_xy = math.hypot(px4.ned_vx, px4.ned_vy)

            est = estimator.update(
                now_s=now,
                world_z=ekf_world_z,
                world_vz=ekf_world_vz,
                v_xy=v_xy,
                roll_rad=px4.roll,
                pitch_rad=px4.pitch,
                raw_range_m=hub.range_m,
                range_stamp_s=hub.range_t,
            )

            truth_x = float(hub.truth.get("x", 0.0))
            truth_y = float(hub.truth.get("y", 0.0))
            truth_z_skids = float(hub.truth.get("z", 0.0)) + model_to_skids_z
            true_zg = true_terrain_height(truth_x, truth_y)

            if est.surface_jump_count > prev_jump_count:
                prev_jump_count = est.surface_jump_count
                jump_events.append((t_exp, truth_x, est.terrain_state, est.delta_ground_m))
                print(
                    f"[JUMP] t={t_exp:5.2f}s x={truth_x:5.2f}m state={est.terrain_state:9s} "
                    f"dZg={est.delta_ground_m:+.2f}m -> est_Zg={est.ground_z:.2f}m (true={true_zg:.2f}m)",
                    flush=True,
                )

            # ---------------- State Machine ----------------
            phase_elapsed = now - phase_t0

            if phase == "PRESTREAM":
                ctrl_mode = "DECK_RELATIVE"
                cmd_east = 0.0
                cmd_north = 0.0
                cmd_world_z = dock_world_z + takeoff_agl_m
                ref_mgr.reset(dock_world_z)
                if phase_elapsed >= 1.5:
                    phase = "ARM_AND_OFFBOARD"
                    phase_t0 = now
                    print("[FSM] PRESTREAM -> ARM_AND_OFFBOARD", flush=True)

            elif phase == "ARM_AND_OFFBOARD":
                ctrl_mode = "DECK_RELATIVE"
                cmd_east = 0.0
                cmd_north = 0.0
                cmd_world_z = dock_world_z + takeoff_agl_m
                if now - last_req_t >= 0.8:
                    last_req_t = now
                    if px4.main_mode != PX4_CUSTOM_MAIN_MODE_OFFBOARD:
                        px4.set_offboard()
                    elif not px4.armed:
                        px4.arm(True)
                if px4.armed and px4.main_mode == PX4_CUSTOM_MAIN_MODE_OFFBOARD:
                    phase = "DOCK_TAKEOFF"
                    phase_t0 = now
                    ref_mgr.reset(ekf_world_z)
                    hover_settled_since = None
                    print("[FSM] ARM_AND_OFFBOARD -> DOCK_TAKEOFF (DECK_RELATIVE)", flush=True)
                elif phase_elapsed > 15.0:
                    raise RuntimeError("Failed to arm / enter OFFBOARD within 15 s")

            elif phase == "DOCK_TAKEOFF":
                ctrl_mode = "DECK_RELATIVE"
                cmd_east = 0.0
                cmd_north = 0.0
                if args.mode == "px4_rng_fusion":
                    # Baseline commands fixed PX4 local altitude = dock + takeoff_agl
                    cmd_world_z = dock_world_z + takeoff_agl_m
                    err_z = abs(ekf_world_z - cmd_world_z)
                else:
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="DECK_RELATIVE",
                        est=est,
                        dt=dt,
                        deck_target_agl_m=takeoff_agl_m,
                        deck_world_z=dock_world_z,
                    )
                    err_z = abs(est.agl_m - takeoff_agl_m)

                if err_z < 0.12 and abs(ekf_world_vz) < 0.20:
                    if hover_settled_since is None:
                        hover_settled_since = now
                    elif now - hover_settled_since >= 1.2:
                        # Smooth handover BEFORE leaving the dock edge!
                        mission_world_z = ekf_world_z
                        ref_mgr.reset(mission_world_z)
                        phase = "HANDOVER_HOLD"
                        phase_t0 = now
                        print(
                            f"[FSM] DOCK_TAKEOFF -> HANDOVER_HOLD | locked Z_world={mission_world_z:.2f}m "
                            f"(truth={truth_z_skids:.2f}m, agl={est.agl_m:.2f}m)",
                            flush=True,
                        )
                else:
                    hover_settled_since = None

            elif phase == "HANDOVER_HOLD":
                ctrl_mode = "WORLD_HEIGHT"
                cmd_east = 0.0
                cmd_north = 0.0
                cmd_world_z = ref_mgr.compute_target_z(
                    mode="WORLD_HEIGHT", est=est, dt=dt, mission_world_z=mission_world_z
                )
                if phase_elapsed >= 1.2:
                    phase = "EXIT_DOCK"
                    phase_t0 = now
                    print(
                        f"[FSM] HANDOVER_HOLD -> EXIT_DOCK (WORLD_HEIGHT locked at {mission_world_z:.2f}m)",
                        flush=True,
                    )

            elif phase == "EXIT_DOCK":
                # Keep pure WORLD_HEIGHT while flying clear of the 1.50 m dock edge (X = 1.5 m).
                cmd_east = min(end_east_m, cmd_east + cruise_speed_mps * dt)
                cmd_north = 0.0
                if args.mode == "px4_rng_fusion":
                    ctrl_mode = "PX4_RNG_FUSION"
                    cmd_world_z = mission_world_z
                else:
                    ctrl_mode = "WORLD_HEIGHT"
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="WORLD_HEIGHT", est=est, dt=dt, mission_world_z=mission_world_z
                    )
                if 1.8 <= truth_x <= 4.5:
                    exit_dock_truth_zs.append(truth_z_skids)
                if px4.ned_y >= 2.2:
                    phase = "CRUISE_COURSE"
                    phase_t0 = now
                    print(
                        f"[FSM] EXIT_DOCK -> CRUISE_COURSE (clear of dock at E={px4.ned_y:.2f}m, "
                        f"truth_z={truth_z_skids:.2f}m, agl={est.agl_m:.2f}m)",
                        flush=True,
                    )

            elif phase == "CRUISE_COURSE":
                # Move smoothly along +East (+X in Gazebo ENU)
                cmd_east = min(end_east_m, cmd_east + cruise_speed_mps * dt)
                cmd_north = 0.0

                if args.mode == "px4_rng_fusion":
                    ctrl_mode = "PX4_RNG_FUSION"
                    cmd_world_z = mission_world_z
                elif args.mode == "terrain_follow":
                    ctrl_mode = "TERRAIN_FOLLOW"
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="TERRAIN_FOLLOW",
                        est=est,
                        dt=dt,
                        desired_agl_m=desired_agl_m,
                    )
                else:
                    ctrl_mode = "CLEARANCE_GUARD"
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="CLEARANCE_GUARD",
                        est=est,
                        dt=dt,
                        mission_world_z=mission_world_z,
                        min_clearance_m=min_clearance_m,
                    )

                # Collect segment metrics using true X
                if 1.8 <= truth_x <= 4.5:
                    exit_dock_truth_zs.append(truth_z_skids)
                if 5.0 <= truth_x <= 7.0:
                    obstacle_truth_zs.append(truth_z_skids)
                if est.range_valid and not (
                    abs(truth_x - 1.5) < 0.35
                    or abs(truth_x - 4.8) < 0.35
                    or abs(truth_x - 7.2) < 0.35
                ):
                    ground_errors_flat_and_ramp.append(est.ground_z - true_zg)

                if abs(px4.ned_y - end_east_m) < 0.30 and cmd_east >= end_east_m - 0.01 and v_xy < 0.30:
                    phase = "APPROACH_PAD_HOLD"
                    phase_t0 = now
                    print(
                        f"[FSM] CRUISE_COURSE -> APPROACH_PAD_HOLD above 1.20m upper pad "
                        f"(truth_x={truth_x:.2f}m, truth_z={truth_z_skids:.2f}m, agl={est.agl_m:.2f}m)",
                        flush=True,
                    )

            elif phase == "APPROACH_PAD_HOLD":
                cmd_east = end_east_m
                cmd_north = 0.0
                if args.mode == "px4_rng_fusion":
                    ctrl_mode = "PX4_RNG_FUSION"
                    cmd_world_z = mission_world_z
                else:
                    ctrl_mode = "WORLD_HEIGHT"
                if phase_elapsed >= 1.5:
                    phase = "LAND_REMOTE_PAD"
                    phase_t0 = now
                    touchdown_since = None
                    print("[FSM] APPROACH_PAD_HOLD -> LAND_REMOTE_PAD (DECK_RELATIVE descent)", flush=True)

            elif phase == "LAND_REMOTE_PAD":
                cmd_east = end_east_m
                cmd_north = 0.0
                ctrl_mode = "DECK_RELATIVE"
                if args.mode == "px4_rng_fusion":
                    # Just command PX4 AUTO_LAND directly on baseline.
                    if now - last_req_t >= 0.8:
                        last_req_t = now
                        px4.set_auto_land()
                    if not px4.armed or phase_elapsed > 15.0:
                        phase = "DONE"
                else:
                    # Descend smoothly using live downward laser until skids touch the 1.20 m pad.
                    if est.range_valid:
                        target_agl = max(0.0, est.agl_m - 0.35 * dt)
                        cmd_world_z = ref_mgr.compute_target_z(
                            mode="DECK_RELATIVE",
                            est=est,
                            dt=dt,
                            deck_target_agl_m=max(0.0, target_agl - 0.15),
                            deck_world_z=est.ground_z,
                        )
                    else:
                        cmd_world_z -= 0.30 * dt

                    if est.agl_m <= 0.10 and abs(ekf_world_vz) <= 0.20:
                        if touchdown_since is None:
                            touchdown_since = now
                        elif now - touchdown_since >= 0.6:
                            print(
                                f"[FSM] Touchdown detected on upper pad! "
                                f"truth_z_skids={truth_z_skids:.3f}m (pad=1.200m), agl={est.agl_m:.3f}m -> AUTO_LAND",
                                flush=True,
                            )
                            px4.set_auto_land()
                            phase = "WAIT_DISARM"
                            phase_t0 = now
                    else:
                        touchdown_since = None

                    if phase_elapsed > 18.0:
                        px4.set_auto_land()
                        phase = "WAIT_DISARM"
                        phase_t0 = now

            elif phase == "WAIT_DISARM":
                ctrl_mode = "AUTO_LAND"
                if now - last_req_t >= 1.0:
                    last_req_t = now
                    px4.set_auto_land()
                if not px4.armed or phase_elapsed > 12.0:
                    phase = "DONE"

            if phase == "DONE" or t_exp > args.max_duration:
                if px4.armed:
                    px4.set_auto_land()
                print(f"[FSM] Finished at t={t_exp:.2f}s (phase={phase})", flush=True)
                break

            # Send 20 Hz OFFBOARD setpoint whenever not in AUTO_LAND
            if phase not in ("WAIT_DISARM", "DONE") and not (
                args.mode == "px4_rng_fusion" and phase == "LAND_REMOTE_PAD"
            ):
                cmd_ned_d = ekf_origin_world_z - cmd_world_z
                # In PX4 NED: N = Y_enu, E = X_enu
                px4.send_setpoint_ned(cmd_north, cmd_east, cmd_ned_d, yaw=0.0)

            writer.writerow([
                f"{t_exp:.3f}", phase, ctrl_mode,
                f"{truth_x:.4f}", f"{truth_y:.4f}", f"{truth_z_skids:.4f}", f"{true_zg:.4f}",
                f"{px4.ned_y:.4f}", f"{px4.ned_x:.4f}", f"{ekf_world_z:.4f}",
                f"{cmd_east:.4f}", f"{cmd_world_z:.4f}",
                f"{est.raw_range_m:.4f}", f"{est.agl_m:.4f}", f"{est.ground_z:.4f}",
                est.terrain_state, int(est.range_valid),
                f"{math.degrees(px4.roll):.2f}", f"{math.degrees(px4.pitch):.2f}", int(px4.armed),
            ])

            if now - last_log_print_t >= 1.0:
                last_log_print_t = now
                print(
                    f"[t={t_exp:5.1f}s] {phase:17s} x={truth_x:5.2f}m "
                    f"Z_true={truth_z_skids:4.2f}m Z_ekf={ekf_world_z:4.2f}m Z_cmd={cmd_world_z:4.2f}m | "
                    f"AGL={est.agl_m:4.2f}m Zg_est={est.ground_z:4.2f}m (true={true_zg:4.2f}m) [{est.terrain_state}]",
                    flush=True,
                )

            # Maintain 20 Hz loop
            sleep_s = 0.05 - (time.monotonic() - now)
            if sleep_s > 0.0:
                time.sleep(sleep_s)

    hub.close()

    # ---------------- Quantitative Summary ----------------
    print("\n" + "=" * 72)
    print(f"EXPERIMENT SUMMARY: mode={args.mode}")
    print(f"CSV log: {csv_path}")
    if exit_dock_truth_zs:
        min_z = min(exit_dock_truth_zs)
        max_z = max(exit_dock_truth_zs)
        drop_m = mission_world_z - min_z
        print(
            f"  [After exiting 1.50m dock, X in 1.8..4.5m] "
            f"Z_true range = [{min_z:.2f}, {max_z:.2f}] m | max drop vs locked {mission_world_z:.2f}m = {drop_m:+.2f} m"
        )
    if obstacle_truth_zs:
        print(
            f"  [Over 0.80m obstacle box, X in 5.0..7.0m]  "
            f"Z_true range = [{min(obstacle_truth_zs):.2f}, {max(obstacle_truth_zs):.2f}] m"
        )
    if ground_errors_flat_and_ramp:
        rmse = math.sqrt(sum(e * e for e in ground_errors_flat_and_ramp) / len(ground_errors_flat_and_ramp))
        print(f"  [Ground elevation estimation Zg RMSE]      {rmse:.3f} m ({len(ground_errors_flat_and_ramp)} samples)")
    print(f"  [Detected surface jumps]                   {len(jump_events)} events")
    for jt, jx, jst, jdg in jump_events:
        print(f"     - t={jt:5.2f}s x={jx:5.2f}m {jst:9s} dZg={jdg:+.2f}m")
    print("=" * 72 + "\n", flush=True)
    return csv_path


def main() -> int:
    parser = argparse.ArgumentParser(description="PX4 SITL + Gazebo height fusion experiment")
    parser.add_argument(
        "--mode",
        choices=["multi_ref", "terrain_follow", "px4_rng_fusion"],
        default="multi_ref",
    )
    parser.add_argument("--mavlink-uri", default="udpin:0.0.0.0:14540")
    parser.add_argument("--range-port", type=int, default=14542)
    parser.add_argument("--state-port", type=int, default=14543)
    parser.add_argument("--takeoff-agl", type=float, default=1.00)
    parser.add_argument("--min-clearance", type=float, default=1.45)
    parser.add_argument("--desired-agl", type=float, default=1.20)
    parser.add_argument("--cruise-speed", type=float, default=1.00)
    parser.add_argument("--end-x", type=float, default=14.70)
    parser.add_argument("--max-duration", type=float, default=75.0)
    parser.add_argument("--log-dir", default="sim_height/logs")
    args = parser.parse_args()
    run_experiment(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
