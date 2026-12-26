"""Multi-reference height estimator and reference manager for autonomous UAVs.

Separates four physically distinct vertical quantities instead of naively
blending SLAM/EKF height with downward laser rangefinder readings:
  - world_z:     UAV skids height in world ENU frame (Z_w)
  - agl_m:       Attitude-compensated skids clearance above surface below (H_agl)
  - ground_z:    Estimated world elevation of surface currently below UAV (Z_g)
  - deck_rel_m:  Height relative to takeoff/landing deck surface (H_deck)

Core identity (ENU, +Z up):
    H_agl = Z_w - Z_g
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Optional, Tuple


@dataclass
class HeightEstimate:
    timestamp_s: float
    world_z: float
    world_vz: float
    raw_range_m: float
    agl_m: float
    ground_z: float
    ground_std: float
    range_valid: bool
    terrain_state: str  # STABLE | STEP_DOWN | STEP_UP | SLOPE | RANGE_LOST
    surface_jump_count: int
    delta_ground_m: float


def true_terrain_height(x_enu: float, y_enu: float = 0.0) -> float:
    """Exact ground elevation Z_g(x, y) of sim_height/worlds/height_arena.sdf."""
    if -1.5 <= x_enu <= 1.5 and -1.5 <= y_enu <= 1.5:
        return 1.50
    if 4.8 <= x_enu <= 7.2 and -1.8 <= y_enu <= 1.8:
        return 0.80
    if 9.2 <= x_enu <= 13.2 and -1.8 <= y_enu <= 1.8:
        return 1.20 * (x_enu - 9.2) / 4.0
    if 13.2 <= x_enu <= 16.2 and -1.8 <= y_enu <= 1.8:
        return 1.20
    return 0.0


class HeightEstimator:
    """Independent ground-elevation and AGL estimator (Scheme 1 + Adaptive 1D KF)."""

    def __init__(
        self,
        sensor_to_skids_m: float = 0.197,
        range_min_m: float = 0.05,
        range_max_m: float = 12.0,
        range_timeout_s: float = 0.25,
        step_threshold_m: float = 0.28,
        step_confirm_frames: int = 2,
        sigma_g_base: float = 0.02,
        sigma_slope: float = 0.45,
        sigma_meas: float = 0.04,
        max_tilt_rad: float = math.radians(35.0),
    ) -> None:
        self.sensor_to_skids_m = sensor_to_skids_m
        self.range_min_m = range_min_m
        self.range_max_m = range_max_m
        self.range_timeout_s = range_timeout_s
        self.step_threshold_m = step_threshold_m
        self.step_confirm_frames = step_confirm_frames
        self.sigma_g_base = sigma_g_base
        self.sigma_slope = sigma_slope
        self.sigma_meas = sigma_meas
        self.max_tilt_rad = max_tilt_rad

        self._initialized = False
        self._ground_z = 0.0
        self._ground_var = 0.10
        self._last_t: Optional[float] = None
        self._last_valid_range_t: Optional[float] = None
        self._anchor_agl = 0.0
        self._anchor_world_z = 0.0
        self._jump_count = 0

        self._pending_step_sign = 0
        self._pending_step_frames = 0
        self._ground_hist: Deque[Tuple[float, float]] = deque(maxlen=25)

    def reset(self, initial_ground_z: float = 0.0) -> None:
        self._initialized = False
        self._ground_z = initial_ground_z
        self._ground_var = 0.05
        self._last_t = None
        self._last_valid_range_t = None
        self._pending_step_sign = 0
        self._pending_step_frames = 0
        self._ground_hist.clear()

    def update(
        self,
        now_s: float,
        world_z: float,
        world_vz: float,
        v_xy: float,
        roll_rad: float,
        pitch_rad: float,
        raw_range_m: Optional[float],
        range_stamp_s: Optional[float],
    ) -> HeightEstimate:
        dt = 0.05 if self._last_t is None else max(0.005, min(0.25, now_s - self._last_t))
        self._last_t = now_s

        tilt_cos = math.cos(roll_rad) * math.cos(pitch_rad)
        tilt_ok = (
            abs(roll_rad) <= self.max_tilt_rad
            and abs(pitch_rad) <= self.max_tilt_rad
            and tilt_cos > 0.5
        )
        fresh = (
            raw_range_m is not None
            and range_stamp_s is not None
            and (now_s - range_stamp_s) <= self.range_timeout_s
            and math.isfinite(raw_range_m)
            and self.range_min_m <= raw_range_m <= self.range_max_m
        )

        if fresh and tilt_ok:
            assert raw_range_m is not None
            agl_obs = max(0.0, (raw_range_m - self.sensor_to_skids_m) * tilt_cos)
            zg_obs = world_z - agl_obs
            self._last_valid_range_t = now_s
            self._anchor_agl = agl_obs
            self._anchor_world_z = world_z

            if not self._initialized:
                self._ground_z = zg_obs
                self._ground_var = self.sigma_meas ** 2
                self._initialized = True
                self._ground_hist.append((now_s, self._ground_z))
                return HeightEstimate(
                    timestamp_s=now_s,
                    world_z=world_z,
                    world_vz=world_vz,
                    raw_range_m=raw_range_m,
                    agl_m=agl_obs,
                    ground_z=self._ground_z,
                    ground_std=math.sqrt(self._ground_var),
                    range_valid=True,
                    terrain_state="STABLE",
                    surface_jump_count=self._jump_count,
                    delta_ground_m=0.0,
                )

            # Predict ground elevation uncertainty proportional to horizontal travel.
            q_step = (self.sigma_g_base ** 2 + (self.sigma_slope * max(0.0, v_xy)) ** 2) * dt
            self._ground_var = min(4.0, self._ground_var + q_step)

            innov = zg_obs - self._ground_z
            terrain_state = "STABLE"
            delta_g = 0.0

            if abs(innov) >= self.step_threshold_m:
                sign = 1 if innov > 0.0 else -1
                if sign == self._pending_step_sign:
                    self._pending_step_frames += 1
                else:
                    self._pending_step_sign = sign
                    self._pending_step_frames = 1

                if self._pending_step_frames >= self.step_confirm_frames:
                    # Confirmed discontinuous surface transition (dock edge / obstacle box).
                    delta_g = innov
                    self._ground_z = zg_obs
                    self._ground_var = max(self.sigma_meas ** 2, 0.02)
                    self._jump_count += 1
                    terrain_state = "STEP_UP" if sign > 0 else "STEP_DOWN"
                    self._pending_step_sign = 0
                    self._pending_step_frames = 0
                    self._ground_hist.clear()
                    self._ground_hist.append((now_s, self._ground_z))
            else:
                self._pending_step_sign = 0
                self._pending_step_frames = 0
                # Standard 1D Kalman update for continuous terrain (flat or ramp).
                r_var = self.sigma_meas ** 2
                k_gain = self._ground_var / (self._ground_var + r_var)
                self._ground_z += k_gain * innov
                self._ground_var = (1.0 - k_gain) * self._ground_var
                self._ground_hist.append((now_s, self._ground_z))

                # Detect continuous slope over a ~0.6 s window (physically coupled to v_xy:
                # stationary ground satisfies |dZg/dt| = |grad(Zg) . v_xy| <= 0.65 * v_xy;
                # rapid Zg drift while hovering/climbing slowly is VIO drift, NOT a slope!).
                if len(self._ground_hist) >= 8:
                    t_old, z_old = self._ground_hist[0]
                    span = now_s - t_old
                    if span >= 0.35 and v_xy >= 0.50:
                        rate = abs(self._ground_z - z_old) / span
                        if 0.12 <= rate <= 0.65 * v_xy:
                            terrain_state = "SLOPE"

            return HeightEstimate(
                timestamp_s=now_s,
                world_z=world_z,
                world_vz=world_vz,
                raw_range_m=raw_range_m,
                agl_m=agl_obs,
                ground_z=self._ground_z,
                ground_std=math.sqrt(self._ground_var),
                range_valid=True,
                terrain_state=terrain_state,
                surface_jump_count=self._jump_count,
                delta_ground_m=delta_g,
            )

        # Fallback when rangefinder is stale, frozen, out-of-range, or over-tilted:
        # propagate AGL from the last trusted anchor using delta(world_z).
        est_agl = max(0.0, self._anchor_agl + (world_z - self._anchor_world_z))
        return HeightEstimate(
            timestamp_s=now_s,
            world_z=world_z,
            world_vz=world_vz,
            raw_range_m=-1.0 if raw_range_m is None else raw_range_m,
            agl_m=est_agl,
            ground_z=self._ground_z,
            ground_std=math.sqrt(self._ground_var),
            range_valid=False,
            terrain_state="RANGE_LOST",
            surface_jump_count=self._jump_count,
            delta_ground_m=0.0,
        )


class HeightReferenceManager:
    """Translates mission-level height policy into a smooth world_z setpoint."""

    def __init__(
        self,
        max_climb_rate_mps: float = 0.8,
        max_descent_rate_mps: float = 0.5,
    ) -> None:
        self.max_climb_rate_mps = max_climb_rate_mps
        self.max_descent_rate_mps = max_descent_rate_mps
        self._cmd_z: Optional[float] = None

    def reset(self, current_z: float) -> None:
        self._cmd_z = current_z

    def compute_target_z(
        self,
        mode: str,
        est: HeightEstimate,
        dt: float,
        mission_world_z: float = 2.50,
        min_clearance_m: float = 1.45,
        desired_agl_m: float = 1.20,
        deck_target_agl_m: float = 1.00,
        deck_world_z: float = 1.50,
    ) -> float:
        if mode == "DECK_RELATIVE":
            if est.range_valid:
                # Closed-loop against live downward laser above the deck surface.
                raw_target = est.world_z + (deck_target_agl_m - est.agl_m)
            else:
                raw_target = deck_world_z + deck_target_agl_m
        elif mode == "WORLD_HEIGHT":
            raw_target = mission_world_z
        elif mode == "CLEARANCE_GUARD":
            # Never descend below mission_world_z when ground drops away;
            # smoothly climb if terrain rises close enough to threaten min_clearance_m.
            guard_z = est.ground_z + min_clearance_m
            raw_target = max(mission_world_z, guard_z)
        elif mode == "TERRAIN_FOLLOW":
            raw_target = est.ground_z + desired_agl_m
        else:
            raw_target = mission_world_z

        if self._cmd_z is None:
            self._cmd_z = raw_target
            return self._cmd_z

        err = raw_target - self._cmd_z
        if err > 0.0:
            step = min(err, self.max_climb_rate_mps * dt)
        else:
            step = max(err, -self.max_descent_rate_mps * dt)
        self._cmd_z += step
        return self._cmd_z


@dataclass
class JointBiasEstimate:
    base: HeightEstimate
    vio_bias_z: float          # Estimated VIO vertical drift bias b_vio (raw_z - true_z)
    corrected_world_z: float   # world_z - vio_bias_z
    bias_updating: bool        # True when flat-surface gate allows updating b_vio


class JointBiasHeightEstimator:
    """Scheme 2: Terrain-gated online VIO vertical drift bias estimator.

    Simultaneously estimates:
      - Z_g:   current surface elevation in corrected world frame
      - b_vio: slow vertical drift bias of VIO world altitude (Z_vio = Z_true + b_vio)

    Key safety gate (solves observability vs terrain jump conflict):
      - When flying over a confirmed flat surface (no recent STEP/SLOPE and small
        innovation against the latched surface elevation), a slow leaky update
        absorbs drift into `b_vio` while holding `Z_g_ref` anchored.
      - Whenever a discontinuous surface jump (STEP_UP/STEP_DOWN) or continuous
        SLOPE is detected, `b_vio` is IMMEDIATELY FROZEN and only `Z_g` updates.
    """

    def __init__(
        self,
        sensor_to_skids_m: float = 0.197,
        step_threshold_m: float = 0.25,
        step_confirm_frames: int = 2,
        bias_tau_s: float = 2.5,
        flat_settle_s: float = 0.45,
        max_bias_m: float = 2.0,
    ) -> None:
        self._inner = HeightEstimator(
            sensor_to_skids_m=sensor_to_skids_m,
            step_threshold_m=step_threshold_m,
            step_confirm_frames=step_confirm_frames,
        )
        self.bias_tau_s = bias_tau_s
        self.flat_settle_s = flat_settle_s
        self.max_bias_m = max_bias_m

        self._vio_bias_z = 0.0
        self._latched_surface_z: Optional[float] = None
        self._stable_since: Optional[float] = None
        self._last_t: Optional[float] = None

    def reset(self, initial_ground_z: float = 0.0) -> None:
        self._inner.reset(initial_ground_z)
        self._vio_bias_z = 0.0
        self._latched_surface_z = initial_ground_z
        self._stable_since = None
        self._last_t = None

    def update(
        self,
        now_s: float,
        raw_vio_world_z: float,
        world_vz: float,
        v_xy: float,
        roll_rad: float,
        pitch_rad: float,
        raw_range_m: Optional[float],
        range_stamp_s: Optional[float],
        freeze_bias: bool = False,
        max_bias_tilt_rad: float = math.radians(15.0),
        prior_ground_z: Optional[float] = None,
    ) -> JointBiasEstimate:
        dt = 0.05 if self._last_t is None else max(0.005, min(0.25, now_s - self._last_t))
        self._last_t = now_s

        # Feed bias-corrected world Z into the terrain/step estimator.
        corr_z = raw_vio_world_z - self._vio_bias_z
        est = self._inner.update(
            now_s=now_s,
            world_z=corr_z,
            world_vz=world_vz,
            v_xy=v_xy,
            roll_rad=roll_rad,
            pitch_rad=pitch_rad,
            raw_range_m=raw_range_m,
            range_stamp_s=range_stamp_s,
        )

        # Freeze bias learning during aggressive dive pitch/roll, contact shock, or terrain steps!
        gentle_attitude = (
            abs(roll_rad) <= max_bias_tilt_rad and abs(pitch_rad) <= max_bias_tilt_rad
        )
        bias_updating = False
        if est.range_valid and est.terrain_state == "STABLE":
            if not freeze_bias and gentle_attitude:
                if self._stable_since is None:
                    self._stable_since = now_s
                    if prior_ground_z is not None:
                        self._latched_surface_z = prior_ground_z
                    elif self._latched_surface_z is None:
                        self._latched_surface_z = est.ground_z
                elif (now_s - self._stable_since) >= self.flat_settle_s:
                    # Confirmed piecewise-flat surface: residual zg_obs - ref_z
                    # comes from VIO Z drift b_vio -> absorb smoothly into b_vio.
                    if prior_ground_z is not None:
                        # Scheme 3: known static elevation-map flat-zone anchor
                        # breaks multi-step observability drift cleanly.
                        self._latched_surface_z = prior_ground_z
                    assert self._latched_surface_z is not None
                    zg_raw_corr = corr_z - est.agl_m
                    residual = zg_raw_corr - self._latched_surface_z
                    max_res = 3.5 if prior_ground_z is not None else 0.70
                    if abs(residual) < max_res:
                        tau_eff = min(self.bias_tau_s, 0.40) if v_xy < 0.50 else self.bias_tau_s
                        alpha = min(0.30, dt / max(0.25, tau_eff))
                        self._vio_bias_z = max(
                            -self.max_bias_m,
                            min(self.max_bias_m, self._vio_bias_z + alpha * residual),
                        )
                        corr_z = raw_vio_world_z - self._vio_bias_z
                        est.world_z = corr_z
                        est.ground_z = self._latched_surface_z
                        bias_updating = True
                    else:
                        # Unexpected large divergence without map prior: freeze bias and re-latch.
                        self._stable_since = now_s
                        self._latched_surface_z = est.ground_z
            else:
                # Temporary maneuver freeze (dive/recoil/high tilt) over STABLE ground:
                # freeze b_vio AND preserve _latched_surface_z so floor anchor isn't lost!
                self._stable_since = None
        else:
            # STEP_UP / STEP_DOWN / SLOPE / RANGE_LOST -> IMMEDIATELY FREEZE b_vio & re-latch surface!
            self._stable_since = None
            if est.range_valid:
                self._latched_surface_z = est.ground_z

        return JointBiasEstimate(
            base=est,
            vio_bias_z=self._vio_bias_z,
            corrected_world_z=corr_z,
            bias_updating=bias_updating,
        )

