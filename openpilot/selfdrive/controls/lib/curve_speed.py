import math

import numpy as np

from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY

MAX_LAT_ACCEL = 2.8
MAX_ACCEL_OFFSET = 0.5
MAX_OFFSET_JERK = 0.5
LOOKAHEAD_TIME = 6.0

# FalconPilot item 3: curve target speed correction.
# Correction is -10..0 km/h (default -5); it only ever slows the car
# earlier for a curve and never makes it faster than stock.
# Fail-safe rules:
# - An abnormal positive offset setting falls back to the default
#   -5 km/h (it must not silently disable the correction); below
#   -10 km/h clamps to -10.
# - The speed cap and accel offset are latched for CAP_HOLD_S after
#   the last curve detection, so a one-frame model dropout does not
#   release the cap mid-curve (cap discontinuity). While latched,
#   the cap only ever moves down, never up.
# - Missing/invalid model data keeps the latched cap/offset for the
#   hold period instead of failing open; with no prior detection it
#   produces no offset and no cap (nothing to slow for).
# - Array length mismatches are treated as invalid data for the
#   missing tail (the common prefix is still scanned).
CURVE_OFFSET_MIN_KPH = -10.0
CURVE_OFFSET_MAX_KPH = 0.0
CURVE_OFFSET_DEFAULT_KPH = -5.0
MAX_CURVE_DECEL_OFFSET = 1.0  # m/s^2, cap on total curve accel offset
KPH_TO_MS = 1000.0 / 3600.0
CAP_HOLD_S = 1.0
MAX_MODEL_V_MS = 70.0
MAX_YAW_RATE = 2.0


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def clamp_curve_offset_kph(value):
  if isinstance(value, (bytes, bytearray)):
    try:
      value = bytes(value).decode('ascii')
    except (UnicodeDecodeError, ValueError):
      return CURVE_OFFSET_DEFAULT_KPH
  value = _num(value) if not isinstance(value, str) else _num(_parse_str(value))
  if value is None or value > CURVE_OFFSET_MAX_KPH:
    return CURVE_OFFSET_DEFAULT_KPH
  return float(np.clip(value, CURVE_OFFSET_MIN_KPH, CURVE_OFFSET_MAX_KPH))


def _parse_str(value):
  try:
    return float(value.strip())
  except (TypeError, ValueError, OverflowError):
    return None


class CurveSpeed:
  def __init__(self, dt):
    dt = _num(dt)
    self.dt = dt if dt is not None and 0.0 < dt <= 1.0 else 0.05
    self.accel_offset = 0.0
    self._offset_kph = CURVE_OFFSET_DEFAULT_KPH
    self._offset_read_counter = 0
    self.v_target_cap = None  # m/s, set while a curve correction is active
    self._cap_hold_frames = 0
    self._held_target = 0.0

  def reset(self):
    self.accel_offset = 0.0
    self.v_target_cap = None
    self._cap_hold_frames = 0
    self._held_target = 0.0

  def _read_offset_kph(self):
    # Re-read about once a second. On a read failure keep the last
    # known value (initially the default); never reset a stricter
    # user setting to a laxer one because of a transient error.
    self._offset_read_counter += 1
    if self._offset_read_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get("FalconCurveSpeedOffsetKph", return_default=True)
        if value is not None:
          self._offset_kph = clamp_curve_offset_kph(value)
      except Exception:
        pass
    return self._offset_kph

  def _model_points(self, model):
    """Return (points, data_valid); points are (t, v, yaw_rate)."""
    try:
      ts = list(model.position.t)
      vs = list(model.velocity.x)
      yaws = list(model.orientationRate.z)
    except (AttributeError, TypeError):
      return [], False
    if not ts or not vs or not yaws:
      return [], False
    data_valid = len(ts) == len(vs) == len(yaws)
    points = []
    for t, v, yaw_rate in zip(ts, vs, yaws, strict=False):
      t, v, yaw_rate = _num(t), _num(v), _num(yaw_rate)
      if t is None or v is None or yaw_rate is None:
        data_valid = False
        continue
      if not (0.0 <= t <= 30.0 and 0.0 <= v <= MAX_MODEL_V_MS and abs(yaw_rate) <= MAX_YAW_RATE):
        data_valid = False
        continue
      points.append((t, v, yaw_rate))
    return points, data_valid and bool(points)

  def update(self, model, roll, offset_kph=None, stock_offset_enabled=True):
    if offset_kph is None:
      offset_kph = self._read_offset_kph()
    else:
      offset_kph = clamp_curve_offset_kph(offset_kph)
    roll = _num(roll)
    if roll is None or abs(roll) > 1.0:
      roll = 0.0  # unknown roll must not disable curve detection

    points, data_valid = self._model_points(model)
    v_now = points[0][1] if points else None

    target = None
    new_cap = None
    for t, v, yaw_rate in points:
      lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll
      if t < LOOKAHEAD_TIME and abs(lat_accel) >= MAX_LAT_ACCEL:
        target = -MAX_ACCEL_OFFSET if stock_offset_enabled is True else 0.0
        if offset_kph < 0.0:
          # Target speed at the curve: model speed there plus the
          # (negative) correction. The planner caps v_cruise at this.
          target_v = max(0.0, v + offset_kph * KPH_TO_MS)
          new_cap = target_v
          if t > 0.5 and v_now is not None:
            required = (target_v - v_now) / t
            if math.isfinite(required):
              target = min(target, max(required, -MAX_CURVE_DECEL_OFFSET))
        break

    hold_frames = max(1, round(CAP_HOLD_S / self.dt))
    if target is not None:
      self._held_target = target
      self._cap_hold_frames = hold_frames
      if new_cap is not None:
        # While latched the cap only moves down (no upward flicker).
        self.v_target_cap = new_cap if self.v_target_cap is None else min(self.v_target_cap, new_cap)
      elif offset_kph >= 0.0:
        self.v_target_cap = None
    elif self._cap_hold_frames > 0 and (not data_valid or self.v_target_cap is not None or self._held_target < 0.0):
      # No curve in this frame: keep cap/offset through the hold
      # period (model dropout or brief straightening), then release.
      self._cap_hold_frames -= 1
      target = self._held_target
      if self._cap_hold_frames == 0:
        self.v_target_cap = None
        self._held_target = 0.0
        target = 0.0
    else:
      target = 0.0
      self.v_target_cap = None
      self._held_target = 0.0

    if _num(self.accel_offset) is None:
      self.accel_offset = 0.0
    max_step = MAX_OFFSET_JERK * self.dt
    self.accel_offset = float(np.clip(target, self.accel_offset - max_step, self.accel_offset + max_step))
    if not math.isfinite(self.accel_offset):
      self.accel_offset = min(target, 0.0)
    return min(self.accel_offset, 0.0)
