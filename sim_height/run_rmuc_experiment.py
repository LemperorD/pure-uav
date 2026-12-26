#!/usr/bin/env python3
"""RMUC2025 NO-GPS closed-loop experiment runner (Stages 2, 3, and 4 A/B/C/D).

Runs a full RMUC2025 battlefield mission with ZERO GPS and LIVE OpenVINS VIO (bin/main):
  1. Takeoff from NW RMUC2025 landing pad (X=2.0, Y=13.3, Z=1.30 m) -> Z=2.30 m
  2. Exit landing pad across 1.30 -> 0.40 m drop-off (-0.90 m step)
  3. Outbound cruise across RMUC2025 highlands (0.40 -> 0.80 -> 1.00 -> 0.60 -> 0.50 m)
  4. Low-altitude target engagement hover at X=15.0 (ground=0.50 m, target AGL=0.70 m -> Z=1.20 m)
  5. Climb to cruise & return to NW landing pad (2.0, 13.3) facing +X (keeps stereo VIO locked)
  6. Land back on the 1.30 m NW landing pad and disarm

Modes:
  vio_baseline  : Stage 2 — Pure live OpenVINS VIO round-trip benchmark (no GPS, no baro, no laser)
  of_vio_test   : Stage 3 — Live OpenVINS + 50 Hz OPTICAL_FLOW_RAD + DISTANCE_SENSOR dual-source test
  group_a       : Stage 4 Group A — Pure VIO height (EKF2_HGT_REF=3, no laser height control)
  group_b       : Stage 4 Group B — PX4 hard rangefinder + optical flow fusion (EKF2_RNG_CTRL=2, HGT_REF=2, OF=1)
  group_c       : Stage 4 Group C — Robust Baseline (VIO horiz + Baro world Z + onboard HeightEstimator laser dock/guard/target)
  group_d       : Stage 4 Group D — Scheme 2 Joint Terrain-Gated VIO Bias Estimator (VIO world Z + online b_vio cancellation)
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import socket
import struct
import sys
import time
from typing import Dict, List, Optional, Tuple

from pymavlink import mavutil

from height_estimator import (
    HeightEstimator,
    HeightReferenceManager,
    JointBiasHeightEstimator,
)
from rm_sensors import OpticalFlowSimulator, RmucTerrainLookup


MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
PX4_CUSTOM_MAIN_MODE_AUTO = 4
PX4_CUSTOM_SUB_MODE_AUTO_LAND = 6
TYPE_MASK_POS_YAW = 0b0000_1001_1111_1000


class UdpSensorHub:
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
    def __init__(self, uri: str = "udpin:0.0.0.0:14550") -> None:
        self.mav = mavutil.mavlink_connection(uri)
        self.boot_t0 = time.monotonic()

        self.ned_x = 0.0
        self.ned_y = 0.0
        self.ned_z = 0.0
        self.ned_vx = 0.0
        self.ned_vy = 0.0
        self.ned_vz = 0.0
        self.has_local_pos = False

        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.has_att = False

        self.armed = False
        self.main_mode = 0
        self.sub_mode = 0
        self.est_flags = 0

    def wait_connection(self, timeout_s: float = 25.0) -> None:
        print("[MAV] Waiting for PX4 heartbeat on GCS/API link...", flush=True)
        hb = self.mav.wait_heartbeat(timeout=timeout_s)
        if hb is None:
            raise RuntimeError("Timed out waiting for PX4 heartbeat")
        print(f"[MAV] Connected: sys={self.mav.target_system} comp={self.mav.target_component}", flush=True)

    def poll(self) -> None:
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
            elif mtype == "ATTITUDE":
                self.roll = float(msg.roll)
                self.pitch = float(msg.pitch)
                self.yaw = float(msg.yaw)
                self.has_att = True
            elif mtype == "HEARTBEAT" and msg.get_srcSystem() == self.mav.target_system:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.main_mode = (msg.custom_mode >> 16) & 0xFF
                self.sub_mode = (msg.custom_mode >> 24) & 0xFF
            elif mtype == "ESTIMATOR_STATUS":
                self.est_flags = int(msg.flags)
            elif mtype == "STATUSTEXT":
                txt = str(msg.text).strip()
                if txt and ("EKF" in txt or "Arming" in txt or "Preflight" in txt or "Failsafe" in txt or "Offboard" in txt):
                    print(f"[PX4] {txt}", flush=True)

    def send_distance_sensor(self, range_m: float) -> None:
        time_ms = int((time.monotonic() - self.boot_t0) * 1000.0) & 0xFFFFFFFF
        cm = int(max(5, min(1500, round(range_m * 100.0))))
        self.mav.mav.distance_sensor_send(
            time_ms,
            5, 1500, cm,
            mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER,
            0,
            mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270,
            2,
        )

    def send_optical_flow_rad(self, sample) -> None:
        time_us = int((time.monotonic() - self.boot_t0) * 1e6)
        self.mav.mav.optical_flow_rad_send(
            time_us,
            0,  # sensor_id
            sample.integration_time_us,
            sample.integrated_x,
            sample.integrated_y,
            sample.integrated_xgyro,
            sample.integrated_ygyro,
            sample.integrated_zgyro,
            25,  # temperature (C)
            sample.quality,
            0,   # time_delta_distance_us
            sample.distance_m,
        )

    def send_setpoint_ned(self, n: float, e: float, d: float, yaw: float) -> None:
        time_ms = int((time.monotonic() - self.boot_t0) * 1000.0) & 0xFFFFFFFF
        self.mav.mav.set_position_target_local_ned_send(
            time_ms,
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED,
            TYPE_MASK_POS_YAW,
            float(n), float(e), float(d),
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            float(yaw), 0.0,
        )

    def set_offboard(self) -> None:
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_CUSTOM_MAIN_MODE_OFFBOARD,
            0, 0, 0, 0, 0,
        )

    def set_auto_land(self) -> None:
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, PX4_CUSTOM_MAIN_MODE_AUTO,
            PX4_CUSTOM_SUB_MODE_AUTO_LAND, 0, 0, 0, 0,
        )

    def arm(self, arm_flag: bool = True) -> None:
        self.mav.mav.command_long_send(
            self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            1.0 if arm_flag else 0.0, 0.0, 0, 0, 0, 0, 0,
        )


def run_rmuc_experiment(args: argparse.Namespace) -> str:
    os.makedirs(args.log_dir, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    tag = args.tag if args.tag else args.mode
    csv_path = os.path.join(args.log_dir, f"rmuc_{tag}_{ts}.csv")

    terrain = RmucTerrainLookup("sim_height/rmuc2025_terrain.json")
    hub = UdpSensorHub(args.range_port, args.state_port)
    px4 = Px4Client(args.mavlink_uri)
    px4.wait_connection(timeout_s=25.0)

    inject_range_to_px4 = args.mode in ("of_vio_test", "group_b", "group_c") and args.send_flow_and_range
    if args.mode in ("of_vio_test", "group_b"):
        inject_range_to_px4 = True
    inject_flow_to_px4 = args.mode in ("of_vio_test", "group_b") or args.send_flow_and_range
    of_sim = OpticalFlowSimulator(fov_lag_samples=6, flow_noise_rad_s=0.015, enable_edge_aliasing=True)

    # Wait until NO-GPS PX4 EKF2 locks onto live OpenVINS VIO (pos_h + pos_v valid)
    print(f"[RMUC] mode={args.mode} | Waiting for NO-GPS EKF2 lock (live OpenVINS) + lidar...", flush=True)
    t_wait = time.monotonic()
    cal_ranges: List[float] = []
    cal_ned_n: List[float] = []
    cal_ned_e: List[float] = []
    cal_ned_z: List[float] = []
    cal_yaws: List[float] = []
    cal_truth_z: List[float] = []
    last_of_t = time.monotonic()

    while time.monotonic() - t_wait < 35.0:
        now = time.monotonic()
        px4.poll()
        hub.poll(now)

        if (now - last_of_t) >= 0.02 and hub.range_m is not None and hub.truth_ok:
            dt_of = now - last_of_t
            last_of_t = now
            if inject_range_to_px4:
                px4.send_distance_sensor(hub.range_m)
            if inject_flow_to_px4:
                of_s = of_sim.synthesize(dt_of, hub.truth, hub.range_m)
                px4.send_optical_flow_rad(of_s)

        ekf_pos_ok = bool(px4.est_flags & (0x08 | 0x10)) and bool(px4.est_flags & 0x20)
        if px4.has_local_pos and px4.has_att and hub.range_m is not None and hub.truth_ok and ekf_pos_ok:
            cal_ranges.append(hub.range_m)
            cal_ned_n.append(px4.ned_x)
            cal_ned_e.append(px4.ned_y)
            cal_ned_z.append(px4.ned_z)
            cal_yaws.append(px4.yaw)
            cal_truth_z.append(float(hub.truth["z"]))
            if len(cal_ned_z) > 25:
                cal_ranges.pop(0); cal_ned_n.pop(0); cal_ned_e.pop(0)
                cal_ned_z.pop(0); cal_yaws.pop(0); cal_truth_z.pop(0)
            if len(cal_ned_z) >= 25:
                mean_z = sum(cal_ned_z) / len(cal_ned_z)
                std_z = math.sqrt(sum((v - mean_z) ** 2 for v in cal_ned_z) / len(cal_ned_z))
                if std_z < 0.03 and abs(px4.ned_vz) < 0.10:
                    break
        time.sleep(0.02)

    if len(cal_ned_z) < 15:
        raise RuntimeError(
            f"NO-GPS EKF2 did not converge with live VIO! est_flags=0x{px4.est_flags:x}, "
            f"local_pos={px4.has_local_pos}, range_cnt={hub.range_count}, truth_ok={hub.truth_ok}"
        )

    dock_world_z = 1.300
    sensor_to_skids_m = sum(cal_ranges) / len(cal_ranges)
    home_n = sum(cal_ned_n) / len(cal_ned_n)
    home_e = sum(cal_ned_e) / len(cal_ned_e)
    ekf_dock_ned_z = sum(cal_ned_z) / len(cal_ned_z)
    # Circular mean for yaw
    home_yaw = math.atan2(
        sum(math.sin(y) for y in cal_yaws),
        sum(math.cos(y) for y in cal_yaws),
    )
    truth_dock_model_z = sum(cal_truth_z) / len(cal_truth_z)
    model_to_skids_z = dock_world_z - truth_dock_model_z
    ekf_origin_world_z = dock_world_z + ekf_dock_ned_z

    fwd_n = math.cos(home_yaw)
    fwd_e = math.sin(home_yaw)
    right_n = -math.sin(home_yaw)
    right_e = math.cos(home_yaw)

    print(
        f"[CAL] RMUC2025 NW Dock Z={dock_world_z:.2f}m | lidar={sensor_to_skids_m:.3f}m | "
        f"home_ned=({home_n:.2f},{home_e:.2f},{ekf_dock_ned_z:.3f}) yaw={math.degrees(home_yaw):.1f}deg | "
        f"est_flags=0x{px4.est_flags:x}",
        flush=True,
    )

    # Estimators
    use_joint_bias = (args.mode == "group_d")
    use_onboard_laser_ctrl = args.mode in ("group_c", "group_d")

    est_basic = HeightEstimator(
        sensor_to_skids_m=sensor_to_skids_m,
        step_threshold_m=0.25,
        step_confirm_frames=2,
    )
    est_joint = JointBiasHeightEstimator(
        sensor_to_skids_m=sensor_to_skids_m,
        step_threshold_m=0.25,
        step_confirm_frames=2,
        bias_tau_s=1.8,
        flat_settle_s=0.35,
    )
    ref_mgr = HeightReferenceManager(max_climb_rate_mps=0.75, max_descent_rate_mps=0.50)

    # Flight plan along RMUC2025 Y≈13.0..13.3 corridor (forward distance s along +X, right offset l along -Y)
    takeoff_agl_m = 1.00         # 1.00 m above 1.30 m NW dock -> Z = 2.30 m
    cruise_world_z = dock_world_z + takeoff_agl_m
    min_clearance_m = 1.25       # clearance guard over 0.80/1.00 m highlands
    target_s_m = args.outbound_m # default 12.8 m -> X ≈ 14.8 m (ground = 0.50 m)
    target_right_m = 0.25        # slight shift Y: 13.3 -> 13.05 m (crosses 0.40 -> 0.80 -> 1.00 -> 0.60 -> 0.50 m!)
    low_target_agl_m = 0.70      # target engagement height above 0.50 m floor -> true Z = 1.20 m
    low_target_world_z = 0.50 + low_target_agl_m
    cruise_speed_mps = args.cruise_speed  # default 0.90 m/s

    phase = "PRESTREAM"
    phase_t0 = time.monotonic()
    exp_t0 = phase_t0
    last_loop_t = phase_t0
    last_of_t = phase_t0
    last_req_t = 0.0
    last_print_t = 0.0

    cmd_s = 0.0
    cmd_l = 0.0
    cmd_world_z = dock_world_z + takeoff_agl_m
    ctrl_mode = "DECK_RELATIVE" if use_onboard_laser_ctrl else "WORLD_HEIGHT"
    settled_since: Optional[float] = None
    touchdown_since: Optional[float] = None
    locked_cruise_z = cruise_world_z
    land_target_agl_m = 1.00

    # Metrics collectors
    exit_dock_zs: List[float] = []
    cruise_z_errs: List[float] = []
    low_target_z_errs: List[float] = []
    low_target_agl_errs: List[float] = []
    vio_xy_errs: List[float] = []
    vio_z_errs: List[float] = []
    flow_edge_vel_spikes: List[float] = []
    ekf_edge_vel_spikes: List[float] = []
    jump_events: List[Tuple[float, float, str, float]] = []
    prev_jumps = 0
    landing_truth_z: Optional[float] = None
    landing_truth_x: Optional[float] = None
    landing_truth_y: Optional[float] = None
    completed_ok = False

    with open(csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow([
            "t_s", "phase", "ctrl_mode",
            "truth_x", "truth_y", "truth_z_skids", "true_terrain_z",
            "ekf_fwd_s", "ekf_right_l", "ekf_z_world", "corr_z_world", "est_vio_bias_z",
            "cmd_s", "cmd_z_world",
            "raw_range_m", "est_agl_m", "est_ground_z", "terrain_state", "range_valid",
            "true_vx_body", "ekf_vx_body", "flow_vx_est", "flow_edge_aliased",
            "roll_deg", "pitch_deg", "est_flags", "armed",
        ])

        print(f"[RMUC] Starting flight (mode={args.mode}) -> {csv_path}", flush=True)

        while True:
            now = time.monotonic()
            dt = max(0.01, min(0.12, now - last_loop_t))
            last_loop_t = now
            t_exp = now - exp_t0

            px4.poll()
            hub.poll(now)

            # 50 Hz optical flow & rangefinder injection (when enabled)
            of_sample = None
            if hub.range_m is not None and hub.truth_ok:
                dt_of = now - last_of_t
                if dt_of >= 0.018:
                    last_of_t = now
                    of_sample = of_sim.synthesize(dt_of, hub.truth, hub.range_m)
                    if inject_range_to_px4:
                        px4.send_distance_sensor(hub.range_m)
                    if inject_flow_to_px4:
                        px4.send_optical_flow_rad(of_sample)

            # Synthetic low-altitude baro downdraft bias simulation (optional stress parameter)
            # Only affects baro-based height readings below 1.2 m AGL when --baro-downwash-m != 0.
            downwash_offset = 0.0
            truth_x = float(hub.truth.get("x", 2.0))
            truth_y = float(hub.truth.get("y", 13.3))
            truth_z_skids = float(hub.truth.get("z", 1.29)) + model_to_skids_z
            true_zg = terrain.height(truth_x, truth_y)
            true_agl = max(0.0, truth_z_skids - true_zg)

            if args.baro_downwash_m != 0.0 and args.mode == "group_c" and true_agl < 1.20:
                downwash_offset = args.baro_downwash_m * (1.0 - true_agl / 1.20)

            # Current EKF world skids Z
            ekf_world_z = ekf_origin_world_z - px4.ned_z + downwash_offset
            ekf_world_vz = -px4.ned_vz
            v_xy = math.hypot(px4.ned_vx, px4.ned_vy)

            # Project EKF NED offset onto corridor (s = forward, l = right)
            dn = px4.ned_x - home_n
            de = px4.ned_y - home_e
            ekf_s = dn * fwd_n + de * fwd_e
            ekf_l = dn * right_n + de * right_e

            # Body-frame forward velocities for Stage 3 optical flow comparison
            true_vx_body, _, _ = OpticalFlowSimulator.world_enu_vel_to_body_frd(
                float(hub.truth.get("vx", 0.0)),
                float(hub.truth.get("vy", 0.0)),
                float(hub.truth.get("vz", 0.0)),
                float(hub.truth.get("roll", 0.0)),
                float(hub.truth.get("pitch", 0.0)),
                float(hub.truth.get("yaw", 0.0)),
            )
            ekf_vx_body = px4.ned_vx * math.cos(px4.yaw) + px4.ned_vy * math.sin(px4.yaw)
            flow_vx_est = of_sample.flow_vx_body_est if of_sample is not None else true_vx_body
            flow_aliased = of_sample.edge_aliased if of_sample is not None else False

            if use_joint_bias:
                jest = est_joint.update(
                    now_s=now,
                    raw_vio_world_z=ekf_world_z,
                    world_vz=ekf_world_vz,
                    v_xy=v_xy,
                    roll_rad=px4.roll,
                    pitch_rad=px4.pitch,
                    raw_range_m=hub.range_m,
                    range_stamp_s=hub.range_t,
                )
                est = jest.base
                vio_bias_z = jest.vio_bias_z
                corr_world_z = jest.corrected_world_z
            else:
                est = est_basic.update(
                    now_s=now,
                    world_z=ekf_world_z,
                    world_vz=ekf_world_vz,
                    v_xy=v_xy,
                    roll_rad=px4.roll,
                    pitch_rad=px4.pitch,
                    raw_range_m=hub.range_m,
                    range_stamp_s=hub.range_t,
                )
                vio_bias_z = 0.0
                corr_world_z = ekf_world_z

            if est.surface_jump_count > prev_jumps:
                prev_jumps = est.surface_jump_count
                jump_events.append((t_exp, truth_x, est.terrain_state, est.delta_ground_m))
                print(
                    f"[JUMP] t={t_exp:5.2f}s x={truth_x:5.2f}m {est.terrain_state:9s} "
                    f"dZg={est.delta_ground_m:+.2f}m -> est_Zg={est.ground_z:.2f}m (true={true_zg:.2f}m)",
                    flush=True,
                )

            # Record tracking errors once airborne
            if phase not in ("PRESTREAM", "ARM_AND_OFFBOARD", "WAIT_DISARM", "DONE"):
                true_s = truth_x - 2.0
                true_l = 13.3 - truth_y
                vio_xy_errs.append(math.hypot(ekf_s - true_s, ekf_l - true_l))
                vio_z_errs.append(ekf_world_z - truth_z_skids)
                if flow_aliased:
                    flow_edge_vel_spikes.append(abs(flow_vx_est - true_vx_body))
                    ekf_edge_vel_spikes.append(abs(ekf_vx_body - true_vx_body))

            # ---------------- Mission State Machine ----------------
            phase_elapsed = now - phase_t0

            if phase == "PRESTREAM":
                cmd_s, cmd_l = 0.0, 0.0
                cmd_world_z = dock_world_z + takeoff_agl_m
                ref_mgr.reset(dock_world_z)
                if phase_elapsed >= 1.5:
                    phase = "ARM_AND_OFFBOARD"
                    phase_t0 = now
                    print("[FSM] PRESTREAM -> ARM_AND_OFFBOARD", flush=True)

            elif phase == "ARM_AND_OFFBOARD":
                cmd_s, cmd_l = 0.0, 0.0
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
                    ref_mgr.reset(corr_world_z)
                    settled_since = None
                    print("[FSM] ARM_AND_OFFBOARD -> DOCK_TAKEOFF", flush=True)
                elif phase_elapsed > 15.0:
                    raise RuntimeError("Failed to arm / enter OFFBOARD in NO-GPS VIO mode")

            elif phase == "DOCK_TAKEOFF":
                cmd_s, cmd_l = 0.0, 0.0
                if use_onboard_laser_ctrl:
                    ctrl_mode = "DECK_RELATIVE"
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="DECK_RELATIVE", est=est, dt=dt,
                        deck_target_agl_m=takeoff_agl_m, deck_world_z=dock_world_z,
                    )
                    err_z = abs(est.agl_m - takeoff_agl_m)
                else:
                    ctrl_mode = "WORLD_HEIGHT" if args.mode != "group_b" else "PX4_RNG_FUSION"
                    cmd_world_z = dock_world_z + takeoff_agl_m
                    err_z = abs(ekf_world_z - cmd_world_z)

                if err_z < 0.14 and abs(ekf_world_vz) < 0.25:
                    if settled_since is None:
                        settled_since = now
                    elif now - settled_since >= 1.0:
                        locked_cruise_z = corr_world_z if use_onboard_laser_ctrl else (dock_world_z + takeoff_agl_m)
                        ref_mgr.reset(locked_cruise_z)
                        phase = "HANDOVER_HOLD"
                        phase_t0 = now
                        print(
                            f"[FSM] DOCK_TAKEOFF -> HANDOVER_HOLD | locked Z={locked_cruise_z:.2f}m "
                            f"(truth={truth_z_skids:.2f}m, agl={est.agl_m:.2f}m)",
                            flush=True,
                        )
                else:
                    settled_since = None
                if phase_elapsed > 16.0:
                    locked_cruise_z = corr_world_z
                    ref_mgr.reset(locked_cruise_z)
                    phase = "HANDOVER_HOLD"
                    phase_t0 = now

            elif phase == "HANDOVER_HOLD":
                cmd_s, cmd_l = 0.0, 0.0
                ctrl_mode = "WORLD_HEIGHT" if args.mode != "group_b" else "PX4_RNG_FUSION"
                cmd_world_z = locked_cruise_z
                if phase_elapsed >= 1.0:
                    phase = "EXIT_DOCK"
                    phase_t0 = now
                    print(f"[FSM] HANDOVER_HOLD -> EXIT_DOCK (crossing 1.30->0.40m dock edge)", flush=True)

            elif phase == "EXIT_DOCK":
                cmd_s = min(target_s_m, cmd_s + cruise_speed_mps * dt)
                cmd_l = target_right_m * min(1.0, cmd_s / 3.0)
                ctrl_mode = "WORLD_HEIGHT" if args.mode != "group_b" else "PX4_RNG_FUSION"
                cmd_world_z = locked_cruise_z
                if 3.6 <= truth_x <= 6.0:
                    exit_dock_zs.append(truth_z_skids)
                if ekf_s >= 3.2 or phase_elapsed > 7.0:
                    phase = "CRUISE_OUTBOUND"
                    phase_t0 = now
                    print(
                        f"[FSM] EXIT_DOCK -> CRUISE_OUTBOUND (x={truth_x:.2f}m, truth_z={truth_z_skids:.2f}m, agl={est.agl_m:.2f}m)",
                        flush=True,
                    )

            elif phase == "CRUISE_OUTBOUND":
                cmd_s = min(target_s_m, cmd_s + cruise_speed_mps * dt)
                cmd_l = target_right_m
                if use_onboard_laser_ctrl:
                    ctrl_mode = "CLEARANCE_GUARD"
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="CLEARANCE_GUARD", est=est, dt=dt,
                        mission_world_z=locked_cruise_z, min_clearance_m=min_clearance_m,
                    )
                else:
                    ctrl_mode = "WORLD_HEIGHT" if args.mode != "group_b" else "PX4_RNG_FUSION"
                    cmd_world_z = locked_cruise_z

                if 3.6 <= truth_x <= 6.0:
                    exit_dock_zs.append(truth_z_skids)
                if 4.0 <= truth_x <= 14.0:
                    cruise_z_errs.append(truth_z_skids - cruise_world_z)

                if (cmd_s >= target_s_m - 0.05 and abs(ekf_s - target_s_m) < 0.45) or phase_elapsed > 22.0:
                    phase = "LOW_ALT_TARGET"
                    phase_t0 = now
                    settled_since = None
                    print(
                        f"[FSM] CRUISE_OUTBOUND -> LOW_ALT_TARGET at x={truth_x:.2f}m (ground={true_zg:.2f}m)",
                        flush=True,
                    )

            elif phase == "LOW_ALT_TARGET":
                cmd_s = target_s_m
                cmd_l = target_right_m
                if use_onboard_laser_ctrl:
                    ctrl_mode = "LASER_TARGET_AGL"
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="DECK_RELATIVE", est=est, dt=dt,
                        deck_target_agl_m=low_target_agl_m, deck_world_z=est.ground_z,
                    )
                    err_target = abs(est.agl_m - low_target_agl_m)
                else:
                    ctrl_mode = "WORLD_HEIGHT" if args.mode != "group_b" else "PX4_RNG_FUSION"
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="WORLD_HEIGHT", est=est, dt=dt, mission_world_z=low_target_world_z
                    )
                    err_target = abs(ekf_world_z - low_target_world_z)

                if phase_elapsed >= 3.0:
                    low_target_z_errs.append(truth_z_skids - (true_zg + low_target_agl_m))
                    low_target_agl_errs.append(true_agl - low_target_agl_m)

                if phase_elapsed >= 6.5:
                    phase = "CLIMB_FOR_RETURN"
                    phase_t0 = now
                    print(
                        f"[FSM] LOW_ALT_TARGET -> CLIMB_FOR_RETURN (truth_z={truth_z_skids:.2f}m, "
                        f"true_agl={true_agl:.2f}m vs target {low_target_agl_m:.2f}m)",
                        flush=True,
                    )

            elif phase == "CLIMB_FOR_RETURN":
                cmd_s = target_s_m
                cmd_l = target_right_m
                ctrl_mode = "WORLD_HEIGHT" if args.mode != "group_b" else "PX4_RNG_FUSION"
                cmd_world_z = ref_mgr.compute_target_z(
                    mode="WORLD_HEIGHT", est=est, dt=dt, mission_world_z=locked_cruise_z
                )
                if abs(corr_world_z - locked_cruise_z) < 0.20 or phase_elapsed > 5.0:
                    phase = "RETURN_TO_DOCK"
                    phase_t0 = now
                    print("[FSM] CLIMB_FOR_RETURN -> RETURN_TO_DOCK (flying backward to NW dock)", flush=True)

            elif phase == "RETURN_TO_DOCK":
                cmd_s = max(0.0, cmd_s - cruise_speed_mps * dt)
                cmd_l = target_right_m * min(1.0, cmd_s / 3.0)
                if use_onboard_laser_ctrl:
                    ctrl_mode = "CLEARANCE_GUARD"
                    cmd_world_z = ref_mgr.compute_target_z(
                        mode="CLEARANCE_GUARD", est=est, dt=dt,
                        mission_world_z=locked_cruise_z, min_clearance_m=min_clearance_m,
                    )
                else:
                    ctrl_mode = "WORLD_HEIGHT" if args.mode != "group_b" else "PX4_RNG_FUSION"
                    cmd_world_z = locked_cruise_z

                if (cmd_s <= 0.05 and math.hypot(ekf_s, ekf_l) < 0.45) or phase_elapsed > 24.0:
                    phase = "LAND_ON_DOCK"
                    phase_t0 = now
                    touchdown_since = None
                    land_target_agl_m = est.agl_m
                    print(
                        f"[FSM] RETURN_TO_DOCK -> LAND_ON_DOCK (truth=({truth_x:.2f},{truth_y:.2f},{truth_z_skids:.2f}m), agl={est.agl_m:.2f}m)",
                        flush=True,
                    )

            elif phase == "LAND_ON_DOCK":
                cmd_s, cmd_l = 0.0, 0.0
                if use_onboard_laser_ctrl:
                    ctrl_mode = "DECK_RELATIVE"
                    land_target_agl_m = max(0.0, land_target_agl_m - 0.40 * dt)
                    if est.range_valid:
                        cmd_world_z = ref_mgr.compute_target_z(
                            mode="DECK_RELATIVE", est=est, dt=dt,
                            deck_target_agl_m=land_target_agl_m,
                            deck_world_z=est.ground_z,
                        )
                    else:
                        cmd_world_z -= 0.35 * dt
                    if est.agl_m <= 0.10 and abs(ekf_world_vz) <= 0.25:
                        if touchdown_since is None:
                            touchdown_since = now
                        elif now - touchdown_since >= 0.5:
                            landing_truth_z = truth_z_skids
                            landing_truth_x = truth_x
                            landing_truth_y = truth_y
                            px4.set_auto_land()
                            phase = "WAIT_DISARM"
                            phase_t0 = now
                            print(
                                f"[FSM] Touchdown on NW dock! truth=({truth_x:.2f},{truth_y:.2f},{truth_z_skids:.3f}m) agl={est.agl_m:.3f}m",
                                flush=True,
                            )
                    else:
                        touchdown_since = None
                    if phase_elapsed > 15.0:
                        px4.set_auto_land()
                        phase = "WAIT_DISARM"
                        phase_t0 = now
                else:
                    ctrl_mode = "AUTO_LAND"
                    if now - last_req_t >= 0.8:
                        last_req_t = now
                        px4.set_auto_land()
                    if not px4.armed or phase_elapsed > 18.0:
                        landing_truth_z = truth_z_skids
                        landing_truth_x = truth_x
                        landing_truth_y = truth_y
                        completed_ok = not px4.armed
                        phase = "DONE"

            elif phase == "WAIT_DISARM":
                ctrl_mode = "AUTO_LAND"
                if now - last_req_t >= 0.9:
                    last_req_t = now
                    px4.set_auto_land()
                if not px4.armed or phase_elapsed > 12.0:
                    if landing_truth_z is None:
                        landing_truth_z = truth_z_skids
                        landing_truth_x = truth_x
                        landing_truth_y = truth_y
                    completed_ok = not px4.armed
                    phase = "DONE"

            if phase == "DONE" or t_exp > args.max_duration:
                if px4.armed:
                    px4.set_auto_land()
                if landing_truth_z is None:
                    landing_truth_z = truth_z_skids
                    landing_truth_x = truth_x
                    landing_truth_y = truth_y
                print(f"[FSM] Finished at t={t_exp:.2f}s (phase={phase}, disarmed={not px4.armed})", flush=True)
                break

            # Convert corrected world Z setpoint back into PX4's raw EKF frame!
            # For Group D: PX4 tracks raw_z = corr_z + vio_bias_z; subtracting downwash keeps baro loop clean.
            raw_z_for_px4 = cmd_world_z + vio_bias_z - downwash_offset
            cmd_ned_d = ekf_origin_world_z - raw_z_for_px4
            cmd_ned_n = home_n + cmd_s * fwd_n + cmd_l * right_n
            cmd_ned_e = home_e + cmd_s * fwd_e + cmd_l * right_e

            if phase not in ("WAIT_DISARM", "DONE") and not (not use_onboard_laser_ctrl and phase == "LAND_ON_DOCK"):
                px4.send_setpoint_ned(cmd_ned_n, cmd_ned_e, cmd_ned_d, yaw=home_yaw)

            writer.writerow([
                f"{t_exp:.3f}", phase, ctrl_mode,
                f"{truth_x:.4f}", f"{truth_y:.4f}", f"{truth_z_skids:.4f}", f"{true_zg:.4f}",
                f"{ekf_s:.4f}", f"{ekf_l:.4f}", f"{ekf_world_z:.4f}", f"{corr_world_z:.4f}", f"{vio_bias_z:.4f}",
                f"{cmd_s:.4f}", f"{cmd_world_z:.4f}",
                f"{est.raw_range_m:.4f}", f"{est.agl_m:.4f}", f"{est.ground_z:.4f}",
                est.terrain_state, int(est.range_valid),
                f"{true_vx_body:.4f}", f"{ekf_vx_body:.4f}", f"{flow_vx_est:.4f}", int(flow_aliased),
                f"{math.degrees(px4.roll):.2f}", f"{math.degrees(px4.pitch):.2f}",
                f"0x{px4.est_flags:x}", int(px4.armed),
            ])

            if now - last_print_t >= 1.5:
                last_print_t = now
                print(
                    f"[t={t_exp:5.1f}s] {phase:16s} x={truth_x:5.2f}m Z_tr={truth_z_skids:4.2f}m "
                    f"Z_ekf={ekf_world_z:4.2f}m Z_cor={corr_world_z:4.2f}m b_vio={vio_bias_z:+.2f}m | "
                    f"AGL={est.agl_m:4.2f}m Zg={est.ground_z:4.2f}({true_zg:4.2f}) [{est.terrain_state}]",
                    flush=True,
                )

            sleep_s = 0.02 - (time.monotonic() - now)
            if sleep_s > 0.0:
                time.sleep(sleep_s)

    hub.close()

    # ---------------- Quantitative Metrics Report ----------------
    def rmse(vals: List[float]) -> float:
        return math.sqrt(sum(v * v for v in vals) / len(vals)) if vals else float("nan")

    print("\n" + "=" * 78)
    print(f"RMUC2025 NO-GPS EXPERIMENT SUMMARY | mode={args.mode} | tag={tag}")
    print(f"CSV: {csv_path}")
    print(f"  Completed & Disarmed : {completed_ok}")
    if exit_dock_zs:
        min_z = min(exit_dock_zs)
        print(f"  Exit-Dock Z_true     : [{min_z:.2f}, {max(exit_dock_zs):.2f}] m | max drop vs 2.30m = {2.30 - min_z:+.2f} m")
    if cruise_z_errs:
        print(f"  Outbound Cruise RMSE : {rmse(cruise_z_errs):.3f} m (max |err|={max(abs(e) for e in cruise_z_errs):.3f} m)")
    if low_target_agl_errs:
        print(f"  Low-Alt Target AGL   : RMSE={rmse(low_target_agl_errs):.3f} m (mean bias={sum(low_target_agl_errs)/len(low_target_agl_errs):+.3f} m vs 0.70m)")
    if vio_xy_errs and vio_z_errs:
        print(f"  Live EKF vs Truth    : XY_RMSE={rmse(vio_xy_errs):.3f} m | Z_RMSE={rmse(vio_z_errs):.3f} m (final Z_err={vio_z_errs[-1]:+.3f} m)")
    if flow_edge_vel_spikes:
        print(f"  Step-Edge Flow Spike : flow_raw_max={max(flow_edge_vel_spikes):.2f} m/s | ekf_vx_err_max={max(ekf_edge_vel_spikes):.2f} m/s ({len(flow_edge_vel_spikes)} edge ticks)")
    if landing_truth_z is not None and landing_truth_x is not None and landing_truth_y is not None:
        pad_xy_err = math.hypot(landing_truth_x - 2.0, landing_truth_y - 13.3)
        pad_z_err = landing_truth_z - 1.30
        on_pad = (0.8 <= landing_truth_x <= 3.2 and 12.2 <= landing_truth_y <= 14.4 and abs(pad_z_err) < 0.15)
        print(f"  Return Dock Landing  : pos=({landing_truth_x:.2f},{landing_truth_y:.2f},{landing_truth_z:.3f}m) | pad_XY_err={pad_xy_err:.2f}m | pad_Z_err={pad_z_err:+.3f}m | ON_PAD={on_pad}")
    print(f"  Surface Jumps        : {len(jump_events)} detected")
    print("=" * 78 + "\n", flush=True)
    return csv_path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mode",
        choices=["vio_baseline", "of_vio_test", "group_a", "group_b", "group_c", "group_d"],
        required=True,
    )
    parser.add_argument("--tag", default="")
    parser.add_argument("--mavlink-uri", default="udpin:0.0.0.0:14550")
    parser.add_argument("--range-port", type=int, default=14542)
    parser.add_argument("--state-port", type=int, default=14543)
    parser.add_argument("--outbound-m", type=float, default=12.8)
    parser.add_argument("--cruise-speed", type=float, default=0.90)
    parser.add_argument("--baro-downwash-m", type=float, default=0.0)
    parser.add_argument("--send-flow-and-range", action="store_true")
    parser.add_argument("--max-duration", type=float, default=95.0)
    parser.add_argument("--log-dir", default="sim_height/logs_rmuc")
    args = parser.parse_args()
    run_rmuc_experiment(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
