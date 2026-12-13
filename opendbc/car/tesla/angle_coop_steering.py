"""Tesla Angle-Based Cooperative Steering (ported & enhanced from dzid26/opendbc coop_steering.py).

Features:
- 3-level feel profiles + off (0=关闭, 1=柔和, 2=标准, 3=灵敏) hot-reloaded from /data/tesla_custom_config.json
- Low-speed (<21.6 km/h) SteerJerkLimiter with 3.0s smooth recovery window after driver release
  (prevents the model from snapping the wheel back after low-speed obstacle avoidance)
- Speed-dependent lateral-accel mapping, planner-aware slew, smooth centering, anti-windup
- Engagement angular-acceleration limiter (300 deg/s^2)
- Final rate limit matches Panda tesla.h safety limits via apply_steer_angle_limits_vm
"""
from dataclasses import replace
import json
import math
import numpy as np

from opendbc.car import DT_CTRL, rate_limit
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.tesla.values import CarControllerParams
from opendbc.car.vehicle_model import VehicleModel

DT_LAT_CTRL = DT_CTRL * CarControllerParams.STEER_STEP
CONFIG_PATH = "/data/tesla_custom_config.json"

# Limit steering acceleration when engaging
STEER_RESUME_RATE_LIMIT_RAMP_RATE = 300.0  # deg/s^2


class CoopSteeringCarControllerParams(CarControllerParams):
  ANGLE_LIMITS = replace(CarControllerParams.ANGLE_LIMITS, MAX_ANGLE_RATE=5)


# 0=关闭, 1=微调, 2=标准 (default), 3=大角, 4=自由 (tailored from 00000092 real torque/speed logs)
COOP_STEER_PROFILES = {
  1: {"min_torque": 0.55, "max_torque": 2.50, "max_lat_accel": 1.30, "delta_gain": 95.0},
  2: {"min_torque": 0.45, "max_torque": 2.50, "max_lat_accel": 2.00, "delta_gain": 125.0},
  3: {"min_torque": 0.40, "max_torque": 2.50, "max_lat_accel": 2.80, "delta_gain": 155.0},
  4: {"min_torque": 0.35, "max_torque": 2.50, "max_lat_accel": 3.50, "delta_gain": 185.0},
}

STEER_OVERRIDE_STANDSTILL_VEGO = 0.1  # m/s
STEER_OVERRIDE_TARGET_ANGLE_MAX = CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX  # deg
# EPAS3S_torsionBarTorque raw 4094/4095 are UNDEFINABLE_DATA/SNA (+/-20.44..20.45 Nm)
STEER_TORQUE_MAX_VALID = 20.0  # Nm

# Low-speed model-fighting mitigation (SteerJerkLimiter) — covers p90 (40.5 km/h) of city coop driving
STEER_DESIRED_LIMITER_ALLOW_SPEED = 11.67  # m/s (~42.0 km/h)
STEER_DESIRED_LIMITER_ACCEL = 100.0        # deg/s^2 right after driver override
STEER_DESIRED_LIMITER_HOLD_S = 3.0         # seconds to ramp back to full model accel


def _read_coop_mode(path: str = CONFIG_PATH) -> int:
  try:
    with open(path, "r", encoding="utf-8") as f:
      raw = json.load(f)
    if isinstance(raw, dict) and "coop_mode" in raw:
      v = int(raw["coop_mode"])
      return v if v in (0, 1, 2, 3, 4) else 2
  except (OSError, ValueError, TypeError):
    pass
  return 2


def get_steer_from_lat_accel(lat_accel: float, vEgo: float, VM: VehicleModel) -> float:
  curvature = lat_accel / (max(1.0, vEgo) ** 2)
  return math.degrees(VM.get_steer_from_curvature(curvature, vEgo, 0.0))


def apply_bounds(signal: float, limit: float) -> float:
  return float(np.clip(signal, -limit, limit))


def apply_deadzone(signal: float, deadzone: float) -> float:
  return signal - apply_bounds(signal, deadzone)


def get_override_torque_to_angle(vEgo: float, VM: VehicleModel, lat_accel: float, torque_range: float) -> float:
  steer_from_lat_accel = apply_bounds(get_steer_from_lat_accel(lat_accel, vEgo, VM), STEER_OVERRIDE_TARGET_ANGLE_MAX)
  return steer_from_lat_accel / max(torque_range, 0.1)


def calc_override_angle_delta_limit(torque: float, gain_limit: float, torque_range: float) -> float:
  delta_gain_limit_max = (
    CoopSteeringCarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE / DT_LAT_CTRL / max(torque_range, 0.1)
  )
  return torque * min(gain_limit, delta_gain_limit_max) * DT_LAT_CTRL


class SteerRateLimiter:
  def __init__(self):
    self._last = 0.0

  def reset(self, angle: float) -> None:
    self._last = angle

  def update(self, angle: float, angle_delta_lim: float) -> float:
    angle_lim = rate_limit(angle, self._last, -angle_delta_lim, angle_delta_lim)
    self._last = angle_lim
    return angle_lim


class SteerJerkLimiter:
  """Second-order accel/jerk limiter to prevent low-speed snap-back after driver override."""

  def __init__(self):
    self.angle_cmd = 0.0
    self.vel_cmd = 0.0
    self.acc_cmd = 0.0

  def reset(self, angle: float = 0.0) -> None:
    self.angle_cmd = float(angle)
    self.vel_cmd = 0.0
    self.acc_cmd = 0.0

  def update(self, target_angle: float, dt: float, v_max: float, a_max: float, j_max: float, eps: float = 1e-8) -> float:
    err = target_angle - self.angle_cmd
    if abs(err) < eps and abs(self.vel_cmd) < eps:
      self.angle_cmd = target_angle
      self.vel_cmd = 0.0
      self.acc_cmd = 0.0
      return self.angle_cmd

    bd = (self.vel_cmd * self.vel_cmd) / (2.0 * max(a_max, eps))
    if abs(err) <= bd + 1e-12:
      if abs(self.vel_cmd) > 1e-12:
        desired_acc = -a_max if self.vel_cmd > 0 else a_max
      else:
        desired_acc = 0.0
    else:
      desired_acc = a_max if err > 0 else -a_max

    max_acc_delta = j_max * dt
    desired_acc = float(np.clip(desired_acc, self.acc_cmd - max_acc_delta, self.acc_cmd + max_acc_delta))
    self.acc_cmd = desired_acc
    self.vel_cmd = float(np.clip(self.vel_cmd + self.acc_cmd * dt, -v_max, v_max))
    self.angle_cmd += self.vel_cmd * dt

    new_err = target_angle - self.angle_cmd
    if not np.isclose(err, 0.0, atol=0.0):
      if (err > 0 and new_err <= 0) or (err < 0 and new_err >= 0):
        self.angle_cmd = target_angle
        self.vel_cmd = 0.0
        self.acc_cmd = 0.0
    return self.angle_cmd


class TeslaAngleCoopController:
  def __init__(self, config_path: str = CONFIG_PATH):
    self._config_path = config_path
    self._mode = _read_coop_mode(config_path)
    self._cfg_cnt = 0
    self.apply_angle_last = 0.0
    self.coop_apply_angle_sat_last = 0.0
    self.angle_override = 0.0
    self.override_active_counter = STEER_DESIRED_LIMITER_HOLD_S
    self.resume_rate_limiter_delta = SteerRateLimiter()
    self.resume_rate_limiter = SteerRateLimiter()
    self.override_accel_rate_limiter = SteerJerkLimiter()

  def _refresh_mode(self) -> int:
    if self._cfg_cnt % 50 == 0:
      self._mode = _read_coop_mode(self._config_path)
    self._cfg_cnt += 1
    return self._mode

  def _profile(self) -> dict[str, float]:
    return COOP_STEER_PROFILES.get(self._mode, COOP_STEER_PROFILES[2])

  def reset_override_state(self, apply_angle: float) -> None:
    self.apply_angle_last = float(apply_angle)
    self.angle_override = 0.0
    self.coop_apply_angle_sat_last = float(apply_angle)
    self.override_active_counter = STEER_DESIRED_LIMITER_HOLD_S
    self.resume_rate_limiter_delta.reset(0.0)
    self.resume_rate_limiter.reset(float(apply_angle))
    self.override_accel_rate_limiter.reset(float(apply_angle))

  def compute_override_targets(self, vEgo: float, steering_torque: float, VM: VehicleModel) -> tuple[float, float]:
    prof = self._profile()
    torque_range = prof["max_torque"] - prof["min_torque"]
    torque_to_angle = get_override_torque_to_angle(vEgo, VM, prof["max_lat_accel"], torque_range)
    driver_torque_with_deadzone = apply_deadzone(steering_torque, prof["min_torque"])
    neutral_torque = 0.0 if abs(vEgo) <= STEER_OVERRIDE_STANDSTILL_VEGO else self.angle_override / max(torque_to_angle, 1e-6)
    return driver_torque_with_deadzone * torque_to_angle, driver_torque_with_deadzone - neutral_torque

  def override_slew_step(self, angle_override_target: float, override_torque: float) -> float:
    prof = self._profile()
    torque_range = prof["max_torque"] - prof["min_torque"]
    centering_gain = CoopSteeringCarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE / DT_LAT_CTRL / max(torque_range, 0.1)
    target_error = angle_override_target - self.angle_override
    slew_rate_away = calc_override_angle_delta_limit(abs(override_torque), prof["delta_gain"], torque_range)
    slew_rate_center = calc_override_angle_delta_limit(abs(override_torque), centering_gain, torque_range)
    down_step = slew_rate_center if self.angle_override > 0 else slew_rate_away
    up_step = slew_rate_center if self.angle_override < 0 else slew_rate_away
    return float(np.clip(target_error, -down_step, up_step))

  def adjust_slew_for_planner(self, slew_step: float, apply_angle_step: float, override_torque: float) -> float:
    prof = self._profile()
    torque_range = prof["max_torque"] - prof["min_torque"]
    direction = slew_step * apply_angle_step
    if direction > 0:
      return slew_step - apply_bounds(apply_angle_step, abs(slew_step))
    if direction < 0:
      driver_effort = min(1.0, abs(override_torque) / max(torque_range, 0.1))
      return slew_step - driver_effort * apply_angle_step
    return slew_step

  @staticmethod
  def unwind_on_saturation(angle_override: float, sat_error: float) -> float:
    if angle_override * sat_error <= 0:
      return angle_override
    return angle_override - apply_bounds(sat_error, abs(angle_override))

  def overriding_steer_desired_accel_limit(self, apply_angle: float, vEgo: float, steering_torque: float) -> float:
    """At low city speeds (<21.6 km/h), limit model snap-back acceleration for 3s after driver override."""
    prof = self._profile()
    if abs(steering_torque) >= prof["min_torque"]:
      self.override_active_counter = 0.0
    else:
      self.override_active_counter = min(self.override_active_counter + DT_LAT_CTRL, STEER_DESIRED_LIMITER_HOLD_S)

    max_angle_rate = CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE / DT_LAT_CTRL
    max_angle_accel = max_angle_rate / DT_LAT_CTRL
    if vEgo < STEER_DESIRED_LIMITER_ALLOW_SPEED and self.override_active_counter < STEER_DESIRED_LIMITER_HOLD_S:
      max_angle_accel = float(np.interp(
        self.override_active_counter,
        [0.0, STEER_DESIRED_LIMITER_HOLD_S],
        [STEER_DESIRED_LIMITER_ACCEL, max_angle_accel],
      ))
      return self.override_accel_rate_limiter.update(apply_angle, DT_LAT_CTRL, max_angle_rate, max_angle_accel, 100_000.0)
    self.override_accel_rate_limiter.reset(apply_angle)
    return apply_angle

  def resume_steer_desired_rate_limit(self, lat_active: bool, apply_angle: float) -> float:
    if not lat_active:
      self.resume_rate_limiter_delta.reset(0.0)
      self.resume_rate_limiter.reset(apply_angle)
      return apply_angle
    angle_rate_delta_lim = self.resume_rate_limiter_delta.update(
      CarControllerParams.ANGLE_LIMITS.MAX_ANGLE_RATE,
      STEER_RESUME_RATE_LIMIT_RAMP_RATE * (DT_LAT_CTRL ** 2),
    )
    return self.resume_rate_limiter.update(apply_angle, angle_rate_delta_lim)

  def update(self, apply_angle: float, lat_active: bool, CS, VM: VehicleModel) -> float:
    mode = self._refresh_mode()
    if not lat_active or mode == 0:
      self.reset_override_state(apply_angle)
      return float(apply_angle)

    driver_torque = float(CS.out.steeringTorque)
    if not math.isfinite(driver_torque) or abs(driver_torque) > STEER_TORQUE_MAX_VALID:
      driver_torque = 0.0

    apply_angle = self.resume_steer_desired_rate_limit(lat_active, apply_angle)
    apply_angle = self.overriding_steer_desired_accel_limit(apply_angle, CS.out.vEgo, driver_torque)

    apply_angle_step = apply_angle - self.apply_angle_last
    self.apply_angle_last = apply_angle

    angle_override_target, override_torque = self.compute_override_targets(CS.out.vEgo, driver_torque, VM)
    slew_step = self.override_slew_step(angle_override_target, override_torque)
    slew_step = self.adjust_slew_for_planner(slew_step, apply_angle_step, override_torque)
    self.angle_override += slew_step

    target_with_override = apply_angle + self.angle_override

    self.coop_apply_angle_sat_last = apply_steer_angle_limits_vm(
      target_with_override,
      self.coop_apply_angle_sat_last,
      CS.out.vEgoRaw,
      CS.out.steeringAngleDeg,
      lat_active,
      CoopSteeringCarControllerParams,
      VM,
    )
    sat_error = target_with_override - self.coop_apply_angle_sat_last
    self.angle_override = self.unwind_on_saturation(self.angle_override, sat_error)

    return float(self.coop_apply_angle_sat_last)
