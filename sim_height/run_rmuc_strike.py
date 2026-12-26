#!/usr/bin/env python3
"""RMUC2025 High-Relief Diagonal + Live YOLO26n detect_rt + Physical Armor Strike.

Full combat mission on the official RMUC2025 battlefield (NO GPS, NO Magnetometer,
LIVE bin/main OpenVINS stereo VIO, LIVE bin/detect_rt yolo26n.onnx, REAL Gazebo
rigid-body Contact sensor on the glowing Red Outpost Armor Plate):

  1. Takeoff from NW RMUC2025 Dock (2.0, 13.3, Z=1.30 m)
  2. Exit dock (-0.90 m drop) & cruise across 0.20 m valley floor
  3. Climb to Z=4.35 m and cross the 3.45 m RMUC2025 Center Tower (+3.25 m relief!)
  4. Dive 3.0 m down to Red Outpost standoff (s=17.8 m, Z=1.35 m)
  5. Live YOLO26n (bin/detect_rt) visual lock & u/v alignment onto Red Armor Plate
  6. Visual-servo dive strike -> physical Gazebo Contact hit!
  7. Impact-immune recoil + climb over 3.45 m Center Tower -> return & land on NW Dock

Modes:
  full_fusion     : Complete stack — OpenVINS VIO + 50 Hz Optical Flow (EKF2_OF_CTRL=1)
                    + EKF2_RNG_CTRL=0 + JointBiasHeightEstimator (with dive/impact freeze)
                    + Live YOLO26n + Laser-aided target/dock height
  pure_vio_strike : Baseline — Pure VIO height (EKF2_HGT_REF=3, no laser height fusion)
                    under the exact same VIO Z-drift stress
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from typing import Dict, List, Optional, Tuple

from pymavlink import mavutil

from height_estimator import HeightReferenceManager, JointBiasHeightEstimator
from rm_sensors import OpticalFlowSimulator, RmucTerrainLookup


MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1
PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6
PX4_CUSTOM_MAIN_MODE_AUTO = 4
PX4_CUSTOM_SUB_MODE_AUTO_LAND = 6
TYPE_MASK_POS_YAW = 0b0000_1001_1111_1000

# Diagonal geometry: NW Dock (2.0, 13.3) -> Red Outpost Armor (21.0, 5.5)
DOCK_X, DOCK_Y, DOCK_Z = 2.0, 13.3, 1.300
PLATE_X, PLATE_Y, PLATE_Z = 21.0, 5.5, 1.350
DIAG_DX = PLATE_X - DOCK_X
DIAG_DY = PLATE_Y - DOCK_Y
DIAG_LEN = math.hypot(DIAG_DX, DIAG_DY)  # 20.5387 m
DIAG_UX = DIAG_DX / DIAG_LEN             # +0.92508
DIAG_UY = DIAG_DY / DIAG_LEN             # -0.37977


class LiveYoloDetector:
    """Runs repository native ./bin/detect_rt --json reading /pure_uav_camera_color."""

    def __init__(self, repo_root: str, log_path: str) -> None:
        self._lock = threading.Lock()
        self._latest: Dict = {}
        self._latest_t = 0.0
        self._total_frames = 0
        self._total_present = 0
        self._stop = False
        self._log_file = open(log_path, "w", encoding="utf-8")

        cmd = [
            os.path.join(repo_root, "bin/detect_rt"),
            "--config", os.path.join(repo_root, "config/detector-rt.yaml"),
            "--camera-config", os.path.join(repo_root, "sim_height/camera_rmuc.yaml"),
            "--json",
        ]
        env = dict(os.environ)
        env["OMP_NUM_THREADS"] = "2"
        env["OPENBLAS_NUM_THREADS"] = "2"
        self._proc = subprocess.Popen(
            cmd,
            cwd=repo_root,
            env=env,
            stdout=subprocess.PIPE,
            stderr=self._log_file,
            text=True,
            bufsize=1,
        )
        self._thread = threading.Thread(target=self._reader, daemon=True)
        self._thread.start()

    def _reader(self) -> None:
        assert self._proc.stdout is not None
        for line in self._proc.stdout:
            if self._stop:
                break
            line = line.strip()
            if not line.startswith("{"):
                continue
            try:
                pkt = json.loads(line)
            except json.JSONDecodeError:
                continue
            now = time.monotonic()
            with self._lock:
                self._total_frames += 1
                if pkt.get("present") and pkt.get("boxes"):
                    self._total_present += 1
                self._latest = pkt
                self._latest_t = now

    def get_best_box(self, now_s: float, max_age_s: float = 0.35, min_conf: float = 0.25) -> Optional[Dict]:
        with self._lock:
            if not self._latest or (now_s - self._latest_t) > max_age_s:
                return None
            boxes = self._latest.get("boxes") or []
            best = None
            for b in boxes:
                if int(b.get("class_id", -1)) == 1 and float(b.get("conf", 0.0)) >= min_conf:
                    if best is None or float(b["conf"]) > float(best["conf"]):
                        best = dict(b)
            if best is not None:
                best["has_range"] = bool(self._latest.get("has_range", False))
                best["range_m"] = float(self._latest.get("range_m", 0.0))
            return best

    def stats(self) -> Tuple[int, int]:
        with self._lock:
            return self._total_frames, self._total_present

    def close(self) -> None:
        self._stop = True
        try:
            self._proc.terminate()
            self._proc.wait(timeout=3.0)
        except Exception:
            try:
                self._proc.kill()
            except Exception:
                pass
        self._log_file.close()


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
        self.contact_hits = 0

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
                    self.contact_hits = int(pkt.get("contact_hits", 0))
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
        self.est_flags = 0

    def wait_connection(self, timeout_s: float = 25.0) -> None:
        print("[MAV] Waiting for PX4 heartbeat...", flush=True)
        if self.mav.wait_heartbeat(timeout=timeout_s) is None:
            raise RuntimeError("Timed out waiting for PX4 heartbeat")
        print(f"[MAV] Connected: sys={self.mav.target_system} comp={self.mav.target_component}", flush=True)

    def poll(self) -> None:
        while True:
            msg = self.mav.recv_match(blocking=False)
            if msg is None:
                break
            t = msg.get_type()
            if t == "LOCAL_POSITION_NED":
                self.ned_x, self.ned_y, self.ned_z = float(msg.x), float(msg.y), float(msg.z)
                self.ned_vx, self.ned_vy, self.ned_vz = float(msg.vx), float(msg.vy), float(msg.vz)
                self.has_local_pos = True
            elif t == "ATTITUDE":
                self.roll, self.pitch, self.yaw = float(msg.roll), float(msg.pitch), float(msg.yaw)
                self.has_att = True
            elif t == "HEARTBEAT" and msg.get_srcSystem() == self.mav.target_system:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.main_mode = (msg.custom_mode >> 16) & 0xFF
            elif t == "ESTIMATOR_STATUS":
                self.est_flags = int(msg.flags)

    def send_distance_sensor(self, range_m: float) -> None:
        time_ms = int((time.monotonic() - self.boot_t0) * 1000.0) & 0xFFFFFFFF
        cm = int(max(5, min(1500, round(range_m * 100.0))))
        self.mav.mav.distance_sensor_send(
            time_ms, 5, 1500, cm,
            mavutil.mavlink.MAV_DISTANCE_SENSOR_LASER, 0,
            mavutil.mavlink.MAV_SENSOR_ROTATION_PITCH_270, 2,
        )

    def send_optical_flow_rad(self, sample) -> None:
        time_us = int((time.monotonic() - self.boot_t0) * 1e6)
        self.mav.mav.optical_flow_rad_send(
            time_us, 0, sample.integration_time_us,
            sample.integrated_x, sample.integrated_y,
            sample.integrated_xgyro, sample.integrated_ygyro, sample.integrated_zgyro,
            25, sample.quality, 0, sample.distance_m,
        )

    def send_setpoint_ned(self, n: float, e: float, d: float, yaw: float) -> None:
        time_ms = int((time.monotonic() - self.boot_t0) * 1000.0) & 0xFFFFFFFF
        self.mav.mav.set_position_target_local_ned_send(
            time_ms, self.mav.target_system, self.mav.target_component,
            mavutil.mavlink.MAV_FRAME_LOCAL_NED, TYPE_MASK_POS_YAW,
            float(n), float(e), float(d),
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(yaw), 0.0,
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


def run_strike(args: argparse.Namespace) -> str:
    os.makedirs(args.log_dir, exist_ok=True)
    ts = time.strftime("%Y%m%d_%H%M%S")
    tag = args.tag or args.mode
    csv_path = os.path.join(args.log_dir, f"strike_{tag}_{ts}.csv")
    det_log = os.path.join(args.log_dir, f"detect_rt_{tag}_{ts}.log")

    terrain = RmucTerrainLookup("sim_height/rmuc2025_terrain.json")
    hub = UdpSensorHub(args.range_port, args.state_port)
    px4 = Px4Client(args.mavlink_uri)
    yolo = LiveYoloDetector(args.repo_root, det_log)

    use_full_fusion = (args.mode == "full_fusion")
    of_sim = OpticalFlowSimulator(fov_lag_samples=6, flow_noise_rad_s=0.015, enable_edge_aliasing=True)

    try:
        px4.wait_connection(timeout_s=25.0)
        print(f"[STRIKE] mode={args.mode} | Waiting for NO-GPS EKF2 + live OpenVINS + lidar...", flush=True)

        t_wait = time.monotonic()
        cal_r, cal_n, cal_e, cal_z, cal_y, cal_tz = [], [], [], [], [], []
        last_of_t = time.monotonic()

        while time.monotonic() - t_wait < 35.0:
            now = time.monotonic()
            px4.poll()
            hub.poll(now)

            if use_full_fusion and (now - last_of_t) >= 0.02 and hub.range_m is not None and hub.truth_ok:
                dt_of = now - last_of_t
                last_of_t = now
                px4.send_distance_sensor(hub.range_m)
                px4.send_optical_flow_rad(of_sim.synthesize(dt_of, hub.truth, hub.range_m))

            ekf_ok = bool(px4.est_flags & (0x08 | 0x10)) and bool(px4.est_flags & 0x20)
            if px4.has_local_pos and px4.has_att and hub.range_m is not None and hub.truth_ok and ekf_ok:
                cal_r.append(hub.range_m)
                cal_n.append(px4.ned_x); cal_e.append(px4.ned_y); cal_z.append(px4.ned_z)
                cal_y.append(px4.yaw); cal_tz.append(float(hub.truth["z"]))
                if len(cal_z) > 25:
                    for arr in (cal_r, cal_n, cal_e, cal_z, cal_y, cal_tz):
                        arr.pop(0)
                if len(cal_z) >= 25:
                    mz = sum(cal_z) / len(cal_z)
                    stdz = math.sqrt(sum((v - mz) ** 2 for v in cal_z) / len(cal_z))
                    if stdz < 0.03 and abs(px4.ned_vz) < 0.10:
                        break
            time.sleep(0.02)

        if len(cal_z) < 15:
            raise RuntimeError(f"NO-GPS EKF2 did not converge! flags=0x{px4.est_flags:x}")

        sensor_to_skids_m = sum(cal_r) / len(cal_r)
        home_n = sum(cal_n) / len(cal_n)
        home_e = sum(cal_e) / len(cal_e)
        ekf_dock_ned_z = sum(cal_z) / len(cal_z)
        home_yaw = math.atan2(sum(math.sin(y) for y in cal_y), sum(math.cos(y) for y in cal_y))
        model_to_skids_z = DOCK_Z - (sum(cal_tz) / len(cal_tz))
        ekf_origin_world_z = DOCK_Z + ekf_dock_ned_z

        fwd_n, fwd_e = math.cos(home_yaw), math.sin(home_yaw)
        right_n, right_e = -math.sin(home_yaw), math.cos(home_yaw)

        print(
            f"[CAL] NW Dock Z={DOCK_Z:.2f}m | lidar={sensor_to_skids_m:.3f}m | "
            f"home_yaw={math.degrees(home_yaw):.1f}deg | flags=0x{px4.est_flags:x}",
            flush=True,
        )

        est_joint = JointBiasHeightEstimator(
            sensor_to_skids_m=sensor_to_skids_m,
            step_threshold_m=0.25,
            step_confirm_frames=2,
            bias_tau_s=0.65,
            flat_settle_s=0.25,
            max_bias_m=3.0,
        )
        ref_mgr = HeightReferenceManager(max_climb_rate_mps=0.90, max_descent_rate_mps=0.75)

        # Flight geometry along diagonal s in [0, 20.54 m]:
        #   s=0..1.8   : NW Dock (1.30 m)
        #   s=2.6..9.5 : Valley/Highland (0.40 -> 0.80 -> 0.20 m)
        #   s=12.5..15.5: Center Tower (2.98..3.45 m!) -> crossed at Z=4.65 m
        #   s=18.6     : Outpost Standoff (1.94 m in front of Red Armor Plate at s=20.54 m, Z=1.35 m)
        takeoff_agl_m = 1.00
        valley_z = 2.30
        tower_clear_z = 4.65
        standoff_s = 18.6
        plate_target_z = PLATE_Z      # 1.35 m (skids ~1.13 m so body/camera hits 1.35 m plate center!)
        # Note: x500 body center (base_link) is +0.227 m above skids bottom!
        # To hit plate center Z=1.35 m with fuselage/bumper, skids Z should be ~1.13 m!
        strike_skids_z = PLATE_Z - 0.22  # 1.13 m -> fuselage at 1.35 m, AGL over 0.20m floor = 0.93 m!
        cruise_speed = 1.05

        phase = "PRESTREAM"
        phase_t0 = time.monotonic()
        exp_t0 = phase_t0
        last_loop_t = phase_t0
        last_of_t = phase_t0
        last_req_t = 0.0
        last_print_t = 0.0

        cmd_s = 0.0
        cmd_l = 0.0
        cmd_world_z = valley_z
        settled_since: Optional[float] = None
        touchdown_since: Optional[float] = None
        land_target_agl = 1.00
        yolo_confirm_cnt = 0
        yolo_lock_frames = 0
        align_l = 0.0
        align_z = strike_skids_z
        recoil_target_s = 16.5
        descend_hold_s = standoff_s
        out_tower_peak = False
        out_tower_exit_s: Optional[float] = None
        ret_tower_peak = False
        ret_tower_exit_s: Optional[float] = None
        ret_dock_rim_s: Optional[float] = None
        land_hold_s = 0.0
        strike_hit_time: Optional[float] = None
        strike_hit_pos: Optional[Tuple[float, float, float]] = None
        strike_min_dist = 99.0
        prev_jumps = 0
        tower_max_true_zg = 0.0
        post_impact_z_errs: List[float] = []
        completed_ok = False
        landing_pos: Optional[Tuple[float, float, float]] = None

        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "t_s", "phase", "s_true",
                "truth_x", "truth_y", "truth_z_skids", "true_terrain_z",
                "ekf_s", "ekf_l", "ekf_z_world", "corr_z_world", "est_vio_bias_z",
                "cmd_s", "cmd_l", "cmd_z_world",
                "raw_range_m", "est_agl_m", "est_ground_z", "terrain_state",
                "yolo_ok", "yolo_conf", "yolo_u", "yolo_v", "yolo_range",
                "contact_hits", "roll_deg", "pitch_deg", "armed",
            ])

            print(f"[STRIKE] Launching RMUC2025 diagonal + armor strike -> {csv_path}", flush=True)

            while True:
                now = time.monotonic()
                dt = max(0.01, min(0.10, now - last_loop_t))
                last_loop_t = now
                t_exp = now - exp_t0

                px4.poll()
                hub.poll(now)

                # 50 Hz Optical Flow + Distance Sensor injection (full_fusion only)
                if use_full_fusion and hub.range_m is not None and hub.truth_ok:
                    dt_of = now - last_of_t
                    if dt_of >= 0.018:
                        last_of_t = now
                        px4.send_distance_sensor(hub.range_m)
                        px4.send_optical_flow_rad(of_sim.synthesize(dt_of, hub.truth, hub.range_m))

                truth_x = float(hub.truth.get("x", DOCK_X))
                truth_y = float(hub.truth.get("y", DOCK_Y))
                truth_z_skids = float(hub.truth.get("z", DOCK_Z)) + model_to_skids_z
                true_zg = terrain.height(truth_x, truth_y)
                s_true = (truth_x - DOCK_X) * DIAG_UX + (truth_y - DOCK_Y) * DIAG_UY

                # Distance from fuselage center (skids + 0.22 m) to Red Armor Plate center
                fuse_z = truth_z_skids + 0.22
                dist_to_plate = math.sqrt(
                    (truth_x - PLATE_X) ** 2 + (truth_y - PLATE_Y) ** 2 + (fuse_z - PLATE_Z) ** 2
                )
                if dist_to_plate < strike_min_dist:
                    strike_min_dist = dist_to_plate

                ekf_world_z = ekf_origin_world_z - px4.ned_z
                ekf_world_vz = -px4.ned_vz
                v_xy = math.hypot(px4.ned_vx, px4.ned_vy)

                dn = px4.ned_x - home_n
                de = px4.ned_y - home_e
                ekf_s = dn * fwd_n + de * fwd_e
                ekf_l = dn * right_n + de * right_e

                # Scheme 3 Elevation-Map flat-zone query using ONLY onboard EKF (ekf_s, ekf_l)
                est_x_enu = DOCK_X + ekf_s * DIAG_UX + ekf_l * DIAG_UY
                est_y_enu = DOCK_Y + ekf_s * DIAG_UY - ekf_l * DIAG_UX
                prior_zg = (
                    terrain.flat_prior_z(est_x_enu, est_y_enu, radius_m=0.50, max_std_m=0.14)
                    if use_full_fusion
                    else None
                )

                # Freeze VIO bias learning ONLY during aggressive strike dive & 1.5s post-impact shock window
                # (resume bias tracking during return climb so return tower clearance is laser-accurate!)
                freeze_bias = (
                    phase == "VISUAL_STRIKE_DIVE"
                    or (phase == "IMPACT_RECOIL_CLIMB" and (now - phase_t0) < 1.5)
                )
                jest = est_joint.update(
                    now_s=now,
                    raw_vio_world_z=ekf_world_z,
                    world_vz=ekf_world_vz,
                    v_xy=v_xy,
                    roll_rad=px4.roll,
                    pitch_rad=px4.pitch,
                    raw_range_m=hub.range_m,
                    range_stamp_s=hub.range_t,
                    freeze_bias=freeze_bias,
                    prior_ground_z=prior_zg,
                )
                est = jest.base
                vio_bias_z = jest.vio_bias_z if use_full_fusion else 0.0
                corr_world_z = jest.corrected_world_z if use_full_fusion else ekf_world_z

                if est.surface_jump_count > prev_jumps:
                    prev_jumps = est.surface_jump_count
                    print(
                        f"[JUMP] t={t_exp:5.2f}s s={s_true:5.2f}m {est.terrain_state:9s} "
                        f"dZg={est.delta_ground_m:+.2f}m -> est_Zg={est.ground_z:.2f}m (true={true_zg:.2f}m)",
                        flush=True,
                    )

                if 11.5 <= s_true <= 16.5 and true_zg > tower_max_true_zg:
                    tower_max_true_zg = true_zg

                # Poll live YOLO26n detect_rt output
                box = yolo.get_best_box(now, max_age_s=0.40, min_conf=0.25)
                yolo_ok = box is not None
                yolo_conf = float(box["conf"]) if box else 0.0
                yolo_u = float(box["u"]) if box else -1.0
                yolo_v = float(box["v"]) if box else -1.0
                yolo_rng = float(box["range_m"]) if (box and box.get("has_range")) else 0.0

                # Detect real Gazebo Contact hit on Red Outpost Armor Plate!
                if hub.contact_hits > 0 and strike_hit_time is None:
                    strike_hit_time = t_exp
                    strike_hit_pos = (truth_x, truth_y, fuse_z)
                    print(
                        f"\n*** [HIT!] REAL GAZEBO CONTACT ON RED ARMOR PLATE! t={t_exp:.2f}s ***\n"
                        f"    Fuselage=({truth_x:.3f}, {truth_y:.3f}, {fuse_z:.3f}m) vs "
                        f"PlateCenter=({PLATE_X:.3f}, {PLATE_Y:.3f}, {PLATE_Z:.3f}m) | "
                        f"dZ={fuse_z - PLATE_Z:+.3f}m | 3D_dist={dist_to_plate:.3f}m\n",
                        flush=True,
                    )

                # ---------------- State Machine ----------------
                phase_elapsed = now - phase_t0

                if phase == "PRESTREAM":
                    cmd_s, cmd_l, cmd_world_z = 0.0, 0.0, valley_z
                    ref_mgr.reset(DOCK_Z)
                    if phase_elapsed >= 1.5:
                        phase = "ARM_AND_OFFBOARD"
                        phase_t0 = now

                elif phase == "ARM_AND_OFFBOARD":
                    cmd_s, cmd_l, cmd_world_z = 0.0, 0.0, valley_z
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
                        print("[FSM] Armed & OFFBOARD -> DOCK_TAKEOFF", flush=True)
                    elif phase_elapsed > 15.0:
                        raise RuntimeError("Failed to arm/enter OFFBOARD")

                elif phase == "DOCK_TAKEOFF":
                    cmd_s, cmd_l = 0.0, 0.0
                    if use_full_fusion:
                        cmd_world_z = ref_mgr.compute_target_z(
                            "DECK_RELATIVE", est, dt, deck_target_agl_m=takeoff_agl_m, deck_world_z=DOCK_Z
                        )
                        err_z = abs(est.agl_m - takeoff_agl_m)
                    else:
                        cmd_world_z = valley_z
                        err_z = abs(ekf_world_z - valley_z)
                    if (err_z < 0.14 and abs(ekf_world_vz) < 0.25) or phase_elapsed > 12.0:
                        if settled_since is None:
                            settled_since = now
                        elif now - settled_since >= 0.8 or phase_elapsed > 12.0:
                            ref_mgr.reset(valley_z)
                            phase = "EXIT_DOCK_VALLEY"
                            phase_t0 = now
                            print(
                                f"[FSM] DOCK_TAKEOFF -> EXIT_DOCK_VALLEY (Z_tr={truth_z_skids:.2f}m, agl={est.agl_m:.2f}m)",
                                flush=True,
                            )
                    else:
                        settled_since = None

                elif phase == "EXIT_DOCK_VALLEY":
                    # Cross 1.30m dock edge (-0.90m drop), 0.80m highland, and 0.20m valley floor
                    cmd_s = min(9.5, cmd_s + cruise_speed * dt)
                    cmd_l = 0.0
                    if use_full_fusion:
                        cmd_world_z = ref_mgr.compute_target_z(
                            "CLEARANCE_GUARD", est, dt, mission_world_z=valley_z, min_clearance_m=1.15
                        )
                    else:
                        cmd_world_z = valley_z
                    if (cmd_s >= 9.45 and ekf_s >= 8.8) or phase_elapsed > 14.0:
                        phase = "CLIMB_FOR_TOWER"
                        phase_t0 = now
                        print(
                            f"[FSM] EXIT_DOCK_VALLEY -> CLIMB_FOR_TOWER (climbing 2.30 -> {tower_clear_z:.2f}m for 3.45m Center Tower!)",
                            flush=True,
                        )

                elif phase == "CLIMB_FOR_TOWER":
                    # Climb cleanly at s=9.5m BEFORE entering the 3.45m Center Tower footprint (s=12.5..15.5m)
                    cmd_s = 9.5
                    cmd_l = 0.0
                    cmd_world_z = ref_mgr.compute_target_z(
                        "WORLD_HEIGHT", est, dt, mission_world_z=tower_clear_z
                    )
                    if abs(corr_world_z - tower_clear_z) < 0.22 or phase_elapsed > 9.0:
                        phase = "CROSS_CENTER_TOWER"
                        phase_t0 = now
                        print(
                            f"[FSM] CLIMB_FOR_TOWER -> CROSS_CENTER_TOWER (Z_tr={truth_z_skids:.2f}m, s={s_true:.2f}m)",
                            flush=True,
                        )

                elif phase == "CROSS_CENTER_TOWER":
                    # Fly straight over the 3.45 m RMUC2025 Center Tower!
                    # Downward laser sees 0.50 -> 0.91 -> 2.98/3.45 -> 0.50 m (+2.0m / -2.0m cliff!)
                    cmd_l = 0.0
                    if use_full_fusion:
                        if est.delta_ground_m >= 1.2:
                            out_tower_peak = True
                        elif out_tower_peak and est.delta_ground_m <= -1.2 and out_tower_exit_s is None:
                            out_tower_exit_s = ekf_s
                            print(f"[TRN] Downward laser detected Center Tower east drop-off at ekf_s={ekf_s:.2f}m!", flush=True)
                        cmd_s = min(ekf_s + 1.5, cmd_s + cruise_speed * dt)
                        cmd_world_z = ref_mgr.compute_target_z(
                            "CLEARANCE_GUARD", est, dt, mission_world_z=tower_clear_z, min_clearance_m=0.90
                        )
                        cleared_outpost = (
                            (out_tower_exit_s is not None and ekf_s >= out_tower_exit_s + 3.2)
                            or phase_elapsed > 16.0
                        )
                    else:
                        cmd_s = min(standoff_s, cmd_s + cruise_speed * dt)
                        cmd_world_z = tower_clear_z
                        cleared_outpost = (cmd_s >= standoff_s - 0.05 and ekf_s >= standoff_s - 0.6) or phase_elapsed > 11.0

                    if cleared_outpost:
                        descend_hold_s = ekf_s if use_full_fusion else standoff_s
                        cmd_s = descend_hold_s
                        phase = "DESCEND_TO_OUTPOST"
                        phase_t0 = now
                        print(
                            f"[FSM] CROSS_CENTER_TOWER -> DESCEND_TO_OUTPOST (cleared {tower_max_true_zg:.2f}m tower! "
                            f"Holding s_ekf={descend_hold_s:.2f}m, diving {tower_clear_z:.2f} -> 1.13m)",
                            flush=True,
                        )

                elif phase == "DESCEND_TO_OUTPOST":
                    cmd_s = descend_hold_s
                    cmd_l = 0.0
                    if use_full_fusion:
                        # Target AGL = 0.93 m above 0.20 m arena floor -> skids Z=1.13 m -> fuselage Z=1.35 m (plate center!)
                        cmd_world_z = ref_mgr.compute_target_z(
                            "DECK_RELATIVE", est, dt, deck_target_agl_m=0.93, deck_world_z=0.20
                        )
                        err_z = abs(est.agl_m - 0.93)
                    else:
                        cmd_world_z = ref_mgr.compute_target_z(
                            "WORLD_HEIGHT", est, dt, mission_world_z=strike_skids_z
                        )
                        err_z = abs(ekf_world_z - strike_skids_z)
                    if (err_z < 0.18 and abs(ekf_world_vz) < 0.30) or phase_elapsed > 7.0:
                        phase = "VISUAL_ALIGN"
                        phase_t0 = now
                        yolo_confirm_cnt = 0
                        align_l = 0.0
                        align_z = cmd_world_z
                        print(
                            f"[FSM] DESCEND_TO_OUTPOST -> VISUAL_ALIGN (s={s_true:.2f}m, fuse_Z={fuse_z:.2f}m vs plate {PLATE_Z:.2f}m)",
                            flush=True,
                        )

                elif phase == "VISUAL_ALIGN":
                    # Damped geometric visual-servo alignment (ZERO integrator windup / oscillation!)
                    # Color camera focal length fx = fy = 465.74 px (640x360, HFOV=1.204 rad)
                    if yolo_ok:
                        yolo_lock_frames += 1
                        yolo_confirm_cnt += 1
                        r_est = max(1.2, min(5.5, yolo_rng if yolo_rng > 0.3 else 3.0))
                        # If target depth > 3.2 m, close in smoothly to ~2.5 m standoff
                        if yolo_rng > 3.2:
                            cmd_s = min(ekf_s + 1.4, cmd_s + 0.85 * dt)
                        du_px = yolo_u - 320.0   # +du => target is RIGHT => +l
                        # Camera sits +8.1 cm above fuselage center -> aim v=195 so fuselage hits plate center Z=1.35m!
                        dv_px = yolo_v - 195.0   # +dv => target is BELOW => -z
                        # Direct geometric target in EKF frame (damped low-pass, no overshoot)
                        tgt_l = max(-1.5, min(1.5, ekf_l + 0.65 * (du_px / 465.74) * r_est))
                        z_floor = (est.ground_z + 0.90) if (use_full_fusion and est.range_valid) else 0.70
                        tgt_z = max(z_floor, min(2.35, corr_world_z - 0.60 * (dv_px / 465.74) * r_est))
                        align_l = 0.82 * align_l + 0.18 * tgt_l
                        align_z = 0.82 * align_z + 0.18 * tgt_z
                    cmd_l = align_l
                    cmd_world_z = ref_mgr.compute_target_z("WORLD_HEIGHT", est, dt, mission_world_z=align_z)

                    centered = yolo_ok and abs(yolo_u - 320.0) <= 24.0 and abs(yolo_v - 195.0) <= 24.0
                    in_range = (not yolo_ok) or (yolo_rng <= 0.1) or (yolo_rng <= 3.3)
                    if (yolo_confirm_cnt >= 4 and centered and in_range and phase_elapsed >= 1.2) or (
                        yolo_confirm_cnt >= 4 and in_range and phase_elapsed >= 4.0
                    ) or phase_elapsed >= 7.0:
                        phase = "VISUAL_STRIKE_DIVE"
                        phase_t0 = now
                        print(
                            f"[FSM] VISUAL_ALIGN -> VISUAL_STRIKE_DIVE! (yolo_frames={yolo_lock_frames}, "
                            f"u={yolo_u:.1f}, v={yolo_v:.1f}, rng={yolo_rng:.2f}m, conf={yolo_conf:.2f}, fuse_Z={fuse_z:.2f}m)",
                            flush=True,
                        )

                elif phase == "VISUAL_STRIKE_DIVE":
                    # Controlled closed-loop geometric visual-servo strike straight into Red Armor Plate!
                    cmd_s = min(ekf_s + 0.9, max(cmd_s, ekf_s) + 1.00 * dt)
                    if yolo_ok and (yolo_rng <= 0.1 or yolo_rng > 0.65):
                        r_est = max(0.8, min(4.0, yolo_rng if yolo_rng > 0.3 else 2.0))
                        du_px = yolo_u - 320.0
                        dv_px = yolo_v - 195.0
                        tgt_l = max(-1.6, min(1.6, ekf_l + 0.65 * (du_px / 465.74) * r_est))
                        z_floor = (est.ground_z + 0.93) if (use_full_fusion and est.range_valid) else 0.75
                        tgt_z = max(z_floor, min(2.30, corr_world_z - 0.55 * (dv_px / 465.74) * r_est))
                        align_l = 0.80 * align_l + 0.20 * tgt_l
                        align_z = 0.80 * align_z + 0.20 * tgt_z
                    cmd_l = align_l
                    cmd_world_z = align_z

                    if strike_hit_time is not None or phase_elapsed >= 9.0:
                        phase = "IMPACT_RECOIL_CLIMB"
                        phase_t0 = now
                        # Gentle recoil + immediate climb margin (prevents sag & pitch/yaw snap at impact!)
                        cmd_s = ekf_s - 0.25
                        recoil_target_s = ekf_s - 2.0
                        ref_mgr.reset(max(corr_world_z + 0.45, 1.85))
                        print(
                            f"[FSM] VISUAL_STRIKE_DIVE -> IMPACT_RECOIL_CLIMB "
                            f"(hit={strike_hit_time is not None}, min_dist={strike_min_dist:.3f}m, recoil_s={recoil_target_s:.2f}m)",
                            flush=True,
                        )

                elif phase == "IMPACT_RECOIL_CLIMB":
                    # Pull back ~2.2m in open Outpost courtyard & climb to 4.65m BEFORE returning over Center Tower!
                    cmd_s = max(recoil_target_s, cmd_s - 1.35 * dt)
                    cmd_l = 0.0
                    cmd_world_z = ref_mgr.compute_target_z("WORLD_HEIGHT", est, dt, mission_world_z=tower_clear_z)
                    if (abs(corr_world_z - tower_clear_z) < 0.30 and ekf_s <= recoil_target_s + 0.8) or phase_elapsed >= 9.0:
                        phase = "RETURN_OVER_TOWER"
                        phase_t0 = now
                        ret_tower_peak = False
                        ret_tower_exit_s = None
                        ret_dock_rim_s = None
                        land_hold_s = 0.0
                        print(
                            f"[FSM] IMPACT_RECOIL_CLIMB -> RETURN_OVER_TOWER "
                            f"(Z_tr={truth_z_skids:.2f}m, b_vio={vio_bias_z:+.2f}m)",
                            flush=True,
                        )

                elif phase == "RETURN_OVER_TOWER":
                    cmd_l = 0.0
                    if use_full_fusion:
                        if est.delta_ground_m >= 1.2:
                            ret_tower_peak = True
                        elif ret_tower_peak and est.delta_ground_m <= -1.2 and ret_tower_exit_s is None:
                            ret_tower_exit_s = ekf_s
                            print(f"[TRN] Return laser detected Center Tower west drop-off at ekf_s={ekf_s:.2f}m!", flush=True)
                        cleared_ret_tower = (
                            (ret_tower_exit_s is not None and ekf_s < ret_tower_exit_s - 1.8)
                            or ekf_s < 8.5
                        )
                        # Laser TRN NW Dock rim detection: +0.40m STEP_UP when approaching dock -> center +1.15m inward!
                        if cleared_ret_tower and ekf_s < 5.5 and ret_dock_rim_s is None and est.delta_ground_m >= 0.40:
                            ret_dock_rim_s = ekf_s
                            land_hold_s = max(0.0, ret_dock_rim_s - 1.15)
                            print(
                                f"[TRN] Downward laser detected NW Dock rim STEP_UP at ekf_s={ekf_s:.2f}m "
                                f"-> centering dock landing at s_ekf={land_hold_s:.2f}m!",
                                flush=True,
                            )
                        stop_s = land_hold_s if ret_dock_rim_s is not None else 0.0
                        cmd_s = max(stop_s, cmd_s - cruise_speed * dt)
                        target_ret_z = valley_z if cleared_ret_tower else tower_clear_z
                        cmd_world_z = ref_mgr.compute_target_z(
                            "CLEARANCE_GUARD", est, dt, mission_world_z=target_ret_z, min_clearance_m=1.10
                        )
                        arrived_dock = (
                            (ret_dock_rim_s is not None and cmd_s <= stop_s + 0.05 and abs(ekf_s - stop_s) < 0.45)
                            or (cmd_s <= 0.05 and math.hypot(ekf_s, ekf_l) < 0.85)
                            or phase_elapsed >= 28.0
                        )
                    else:
                        cmd_s = max(0.0, cmd_s - cruise_speed * dt)
                        target_ret_z = tower_clear_z if ekf_s > 10.5 else valley_z
                        cmd_world_z = ref_mgr.compute_target_z("WORLD_HEIGHT", est, dt, mission_world_z=target_ret_z)
                        arrived_dock = (cmd_s <= 0.05 and math.hypot(ekf_s, ekf_l) < 0.85) or phase_elapsed >= 28.0

                    if ekf_s < 9.0:
                        post_impact_z_errs.append(corr_world_z - truth_z_skids)

                    if arrived_dock:
                        phase = "LAND_ON_DOCK"
                        phase_t0 = now
                        touchdown_since = None
                        land_target_agl = est.agl_m
                        print(
                            f"[FSM] RETURN_OVER_TOWER -> LAND_ON_DOCK "
                            f"(truth=({truth_x:.2f},{truth_y:.2f},{truth_z_skids:.2f}m), agl={est.agl_m:.2f}m)",
                            flush=True,
                        )

                elif phase == "LAND_ON_DOCK":
                    cmd_s = land_hold_s if (use_full_fusion and ret_dock_rim_s is not None) else 0.0
                    cmd_l = 0.0
                    if use_full_fusion:
                        land_target_agl = max(0.0, land_target_agl - 0.42 * dt)
                        if est.range_valid:
                            cmd_world_z = ref_mgr.compute_target_z(
                                "DECK_RELATIVE", est, dt, deck_target_agl_m=land_target_agl, deck_world_z=est.ground_z
                            )
                        else:
                            cmd_world_z -= 0.35 * dt
                        if est.agl_m <= 0.12 and abs(ekf_world_vz) <= 0.30:
                            if touchdown_since is None:
                                touchdown_since = now
                            elif now - touchdown_since >= 0.25:
                                landing_pos = (truth_x, truth_y, truth_z_skids)
                                px4.set_auto_land()
                                phase = "WAIT_DISARM"
                                phase_t0 = now
                        else:
                            touchdown_since = None
                        if phase_elapsed > 15.0:
                            px4.set_auto_land()
                            phase = "WAIT_DISARM"
                            phase_t0 = now
                    else:
                        if now - last_req_t >= 0.8:
                            last_req_t = now
                            px4.set_auto_land()
                        if not px4.armed or phase_elapsed > 18.0:
                            landing_pos = (truth_x, truth_y, truth_z_skids)
                            completed_ok = not px4.armed
                            phase = "DONE"

                elif phase == "WAIT_DISARM":
                    if now - last_req_t >= 0.9:
                        last_req_t = now
                        px4.set_auto_land()
                    if not px4.armed or phase_elapsed > 12.0:
                        if landing_pos is None:
                            landing_pos = (truth_x, truth_y, truth_z_skids)
                        completed_ok = not px4.armed
                        phase = "DONE"

                if phase == "DONE" or t_exp > args.max_duration:
                    if px4.armed:
                        px4.set_auto_land()
                    if landing_pos is None:
                        landing_pos = (truth_x, truth_y, truth_z_skids)
                    break

                raw_z_for_px4 = cmd_world_z + vio_bias_z
                cmd_ned_d = ekf_origin_world_z - raw_z_for_px4
                cmd_ned_n = home_n + cmd_s * fwd_n + cmd_l * right_n
                cmd_ned_e = home_e + cmd_s * fwd_e + cmd_l * right_e

                if phase not in ("WAIT_DISARM", "DONE") and not (not use_full_fusion and phase == "LAND_ON_DOCK"):
                    px4.send_setpoint_ned(cmd_ned_n, cmd_ned_e, cmd_ned_d, yaw=home_yaw)

                writer.writerow([
                    f"{t_exp:.3f}", phase, f"{s_true:.3f}",
                    f"{truth_x:.4f}", f"{truth_y:.4f}", f"{truth_z_skids:.4f}", f"{true_zg:.4f}",
                    f"{ekf_s:.4f}", f"{ekf_l:.4f}", f"{ekf_world_z:.4f}", f"{corr_world_z:.4f}", f"{vio_bias_z:.4f}",
                    f"{cmd_s:.4f}", f"{cmd_l:.4f}", f"{cmd_world_z:.4f}",
                    f"{est.raw_range_m:.4f}", f"{est.agl_m:.4f}", f"{est.ground_z:.4f}", est.terrain_state,
                    int(yolo_ok), f"{yolo_conf:.3f}", f"{yolo_u:.1f}", f"{yolo_v:.1f}", f"{yolo_rng:.3f}",
                    hub.contact_hits, f"{math.degrees(px4.roll):.2f}", f"{math.degrees(px4.pitch):.2f}", int(px4.armed),
                ])

                if now - last_print_t >= 1.5:
                    last_print_t = now
                    ystr = f"YOLO(u={yolo_u:.0f},v={yolo_v:.0f},c={yolo_conf:.2f})" if yolo_ok else "YOLO(-)"
                    print(
                        f"[t={t_exp:5.1f}s] {phase:19s} s={s_true:5.2f}m Z_tr={truth_z_skids:4.2f}m "
                        f"Z_ekf={ekf_world_z:4.2f}m Z_cor={corr_world_z:4.2f}m b={vio_bias_z:+.2f}m | "
                        f"AGL={est.agl_m:4.2f}m Zg={est.ground_z:4.2f}({true_zg:4.2f}) | {ystr} hits={hub.contact_hits}",
                        flush=True,
                    )

                sleep_s = 0.02 - (time.monotonic() - now)
                if sleep_s > 0.0:
                    time.sleep(sleep_s)

        det_frames, det_present = yolo.stats()
        print("\n" + "=" * 82)
        print(f"RMUC2025 HIGH-RELIEF + LIVE ARMOR STRIKE SUMMARY | mode={args.mode}")
        print(f"CSV: {csv_path}")
        print(f"  Completed & Disarmed : {completed_ok}")
        print(f"  Max Terrain Crossed  : {tower_max_true_zg:.2f} m Center Tower (relief vs 0.20m floor = {tower_max_true_zg - 0.20:.2f} m)")
        print(f"  Live detect_rt YOLO  : {det_present} red-armor detections / {det_frames} frames (align lock={yolo_lock_frames})")
        if strike_hit_pos is not None:
            hx, hy, hz = strike_hit_pos
            print(
                f"  PHYSICAL ARMOR HIT   : YES (hits={hub.contact_hits}) at t={strike_hit_time:.2f}s | "
                f"fuse=({hx:.2f},{hy:.2f},{hz:.3f}m) vs plate Z={PLATE_Z:.3f}m (dZ={hz - PLATE_Z:+.3f}m)"
            )
        else:
            print(f"  PHYSICAL ARMOR HIT   : NO (closest 3D approach to plate center = {strike_min_dist:.3f} m)")
        if post_impact_z_errs:
            post_rmse = math.sqrt(sum(e * e for e in post_impact_z_errs) / len(post_impact_z_errs))
            print(f"  Post-Impact Z RMSE   : {post_rmse:.3f} m (corr_Z vs truth during return leg)")
        if landing_pos is not None:
            lx, ly, lz = landing_pos
            pxy = math.hypot(lx - DOCK_X, ly - DOCK_Y)
            pz = lz - DOCK_Z
            on_pad = (0.8 <= lx <= 3.2 and 12.2 <= ly <= 14.4 and abs(pz) < 0.15)
            print(f"  Return Dock Landing  : pos=({lx:.2f},{ly:.2f},{lz:.3f}m) | pad_XY={pxy:.2f}m | pad_Z={pz:+.3f}m | ON_PAD={on_pad}")
        print("=" * 82 + "\n", flush=True)
        return csv_path
    finally:
        yolo.close()
        hub.close()


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["full_fusion", "pure_vio_strike"], default="full_fusion")
    parser.add_argument("--tag", default="")
    parser.add_argument("--repo-root", default="/home/kxy/文档/GitHub/pure-uav")
    parser.add_argument("--mavlink-uri", default="udpin:0.0.0.0:14550")
    parser.add_argument("--range-port", type=int, default=14542)
    parser.add_argument("--state-port", type=int, default=14543)
    parser.add_argument("--max-duration", type=float, default=115.0)
    parser.add_argument("--log-dir", default="sim_height/logs_strike")
    args = parser.parse_args()
    run_strike(args)
    return 0


if __name__ == "__main__":
    sys.exit(main())
