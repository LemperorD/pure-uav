"""Sensor simulation models for RMUC2025 NO-GPS experiments.

Includes:
  1. RmucTerrainLookup: fast exact terrain height Z_g(x, y) from rmuc2025_terrain.json
  2. OpticalFlowSimulator: physically accurate MAVLink OPTICAL_FLOW_RAD synthesizer
     matching PX4 v1.15 optflow_fusion.cpp FRD sign conventions, plus realistic
     step-edge FOV aliasing lag and optional texture quality degradation.
  3. VioDriftInjector: optional controlled synthetic Z-axis slow drift / scale bias
     so all 4 height architectures (A/B/C/D) can also be stress-tested under severe
     indoor VIO Z-drift in addition to live OpenVINS behavior.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import math
import os
import random
from typing import Deque, Optional, Tuple


class RmucTerrainLookup:
    def __init__(self, json_path: str = "sim_height/rmuc2025_terrain.json") -> None:
        self.res = 0.25
        self.nx = 0
        self.ny = 0
        self.grid = []
        if os.path.exists(json_path):
            with open(json_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            self.res = float(data["res"])
            self.nx = int(data["nx"])
            self.ny = int(data["ny"])
            self.grid = data["grid"]

    def height(self, x_enu: float, y_enu: float) -> float:
        if not self.grid:
            return 0.20
        ix = max(0, min(self.nx - 1, int(math.floor(x_enu / self.res))))
        iy = max(0, min(self.ny - 1, int(math.floor(y_enu / self.res))))
        return float(self.grid[iy][ix])

    def flat_prior_z(
        self,
        x_enu: float,
        y_enu: float,
        radius_m: float = 0.50,
        max_std_m: float = 0.14,
    ) -> Optional[float]:
        """Scheme-3 Elevation Map flat-zone query at ONBOARD estimated (x, y).

        Returns median static arena elevation ONLY when the +/-radius_m
        neighborhood has low elevation variance (std <= max_std_m), cleanly
        gating out cliffs/ramps/towers while anchoring absolute Z_g over flat zones.
        """
        if not self.grid:
            return None
        r_cells = max(1, int(round(radius_m / self.res)))
        cx = int(math.floor(x_enu / self.res))
        cy = int(math.floor(y_enu / self.res))
        if cx < r_cells or cy < r_cells or cx >= self.nx - r_cells or cy >= self.ny - r_cells:
            return None
        vals = [
            float(self.grid[iy][ix])
            for iy in range(cy - r_cells, cy + r_cells + 1)
            for ix in range(cx - r_cells, cx + r_cells + 1)
        ]
        mean = sum(vals) / len(vals)
        var = sum((v - mean) ** 2 for v in vals) / len(vals)
        if math.sqrt(var) > max_std_m:
            return None
        vals.sort()
        return vals[len(vals) // 2]


@dataclass
class OpticalFlowSample:
    integration_time_us: int
    integrated_x: float
    integrated_y: float
    integrated_xgyro: float
    integrated_ygyro: float
    integrated_zgyro: float
    distance_m: float
    quality: int
    edge_aliased: bool
    flow_vx_body_est: float
    flow_vy_body_est: float


class OpticalFlowSimulator:
    """Synthesizes 50 Hz PX4-compatible OPTICAL_FLOW_RAD from Gazebo truth + lidar.

    PX4 v1.15 optflow_fusion.cpp equations (body FRD frame):
        flow_rate_comp = flow_rate - gyro_rate_xy
        vel_body_x_frd = -flow_rate_comp_y * range
        vel_body_y_frd = +flow_rate_comp_x * range
    Therefore:
        flow_rate_comp_x = +vel_body_y_frd / d_eff
        flow_rate_comp_y = -vel_body_x_frd / d_eff

    When crossing a discontinuous terrain step (dock edge / highland step), a real
    optical flow camera's finite FOV blends old & new surface distances over ~120 ms
    while the narrow ToF beam switches instantaneously — producing the classic
    horizontal velocity spike when `d_eff != range_tof`.
    """

    def __init__(
        self,
        fov_lag_samples: int = 6,
        flow_noise_rad_s: float = 0.015,
        enable_edge_aliasing: bool = True,
        seed: int = 42,
    ) -> None:
        self.fov_lag_samples = max(1, fov_lag_samples)
        self.flow_noise_rad_s = flow_noise_rad_s
        self.enable_edge_aliasing = enable_edge_aliasing
        self._rng = random.Random(seed)
        self._dist_window: Deque[float] = deque(maxlen=self.fov_lag_samples)

    @staticmethod
    def world_enu_vel_to_body_frd(
        vx_e: float, vy_n: float, vz_u: float, roll: float, pitch: float, yaw: float
    ) -> Tuple[float, float, float]:
        """Rotate world ENU velocity into body FRD (X fwd, Y right, Z down).

        Gazebo truth (roll, pitch, yaw) are standard ZYX Euler angles of body FLU
        relative to world ENU.
        """
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        cy, sy = math.cos(yaw), math.sin(yaw)

        # R_enu_from_flu columns are body FLU axes in ENU; transpose maps ENU -> FLU.
        r00 = cy * cp
        r01 = cy * sp * sr - sy * cr
        r02 = cy * sp * cr + sy * sr
        r10 = sy * cp
        r11 = sy * sp * sr + cy * cr
        r12 = sy * sp * cr - cy * sr
        r20 = -sp
        r21 = cp * sr
        r22 = cp * cr

        vx_flu = r00 * vx_e + r10 * vy_n + r20 * vz_u
        vy_flu = r01 * vx_e + r11 * vy_n + r21 * vz_u
        vz_flu = r02 * vx_e + r12 * vy_n + r22 * vz_u

        # FLU -> FRD: x_frd = x_flu, y_frd = -y_flu, z_frd = -z_flu
        return (vx_flu, -vy_flu, -vz_flu)

    def synthesize(
        self,
        dt_s: float,
        truth: dict,
        raw_lidar_m: float,
    ) -> OpticalFlowSample:
        dt_s = max(0.005, min(0.10, dt_s))
        roll = float(truth.get("roll", 0.0))
        pitch = float(truth.get("pitch", 0.0))
        yaw = float(truth.get("yaw", 0.0))
        vx_e = float(truth.get("vx", 0.0))
        vy_n = float(truth.get("vy", 0.0))
        vz_u = float(truth.get("vz", 0.0))

        # Gazebo IMU angular velocity is in body FLU -> convert to body FRD
        wx_frd = float(truth.get("wx", 0.0))
        wy_frd = -float(truth.get("wy", 0.0))
        wz_frd = -float(truth.get("wz", 0.0))

        vx_frd, vy_frd, _ = self.world_enu_vel_to_body_frd(vx_e, vy_n, vz_u, roll, pitch, yaw)

        d_tof = max(0.12, min(10.0, float(raw_lidar_m)))
        self._dist_window.append(d_tof)

        # Effective optical-flow scene depth lags behind single-beam ToF across step edges.
        if self.enable_edge_aliasing and len(self._dist_window) > 1:
            d_eff = sum(self._dist_window) / len(self._dist_window)
        else:
            d_eff = d_tof

        edge_aliased = abs(d_eff - d_tof) > 0.15

        flow_comp_x = (vy_frd / d_eff) + self._rng.gauss(0.0, self.flow_noise_rad_s)
        flow_comp_y = (-vx_frd / d_eff) + self._rng.gauss(0.0, self.flow_noise_rad_s)

        # Quality degrades slightly during sharp step-edge aliasing or very low height (<0.20 m)
        if d_tof < 0.18:
            quality = 80
        elif edge_aliased:
            quality = 165
        else:
            quality = 235

        # NOTE: PX4 EKF2.cpp:2339-2340 negates BOTH pixel_flow and delta_angle when
        # converting MAVLink OPTICAL_FLOW_RAD into internal EKF LOS rates:
        #   ekf_flow_rate = -pixel_flow / dt
        #   ekf_gyro_rate = -delta_angle / dt
        int_x = -(flow_comp_x + wx_frd) * dt_s
        int_y = -(flow_comp_y + wy_frd) * dt_s

        # What EKF2 infers as body horizontal velocity using instantaneous ToF range:
        est_vx_frd = -flow_comp_y * d_tof
        est_vy_frd = flow_comp_x * d_tof

        return OpticalFlowSample(
            integration_time_us=int(round(dt_s * 1e6)),
            integrated_x=int_x,
            integrated_y=int_y,
            integrated_xgyro=-wx_frd * dt_s,
            integrated_ygyro=-wy_frd * dt_s,
            integrated_zgyro=-wz_frd * dt_s,
            distance_m=d_tof,
            quality=quality,
            edge_aliased=edge_aliased,
            flow_vx_body_est=est_vx_frd,
            flow_vy_body_est=est_vy_frd,
        )
