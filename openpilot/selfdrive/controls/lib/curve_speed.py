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
CURVE_OFFSET_MIN_KPH = -10.0
CURVE_OFFSET_MAX_KPH = 0.0
CURVE_OFFSET_DEFAULT_KPH = -5.0
MAX_CURVE_DECEL_OFFSET = 1.0  # m/s^2, cap on total curve accel offset
KPH_TO_MS = 1000.0 / 3600.0


def clamp_curve_offset_kph(value):
  try:
    value = float(value)
  except (TypeError, ValueError):
    return CURVE_OFFSET_DEFAULT_KPH
  if not math.isfinite(value):
    return CURVE_OFFSET_DEFAULT_KPH
  return float(np.clip(value, CURVE_OFFSET_MIN_KPH, CURVE_OFFSET_MAX_KPH))


class CurveSpeed:
  def __init__(self, dt):
    self.dt = dt
    self.accel_offset = 0.0
    self._offset_kph = CURVE_OFFSET_DEFAULT_KPH
    self._offset_read_counter = 0
    self.v_target_cap = None  # m/s, set while a curve correction is active

  def reset(self):
    self.accel_offset = 0.0
    self.v_target_cap = None

  def _read_offset_kph(self):
    # Re-read about once a second; fall back to the default if the
    # parameter is unavailable (e.g. registry not yet rebuilt).
    self._offset_read_counter += 1
    if self._offset_read_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get("FalconCurveSpeedOffsetKph", return_default=True)
        self._offset_kph = clamp_curve_offset_kph(value)
      except Exception:
        try:
          with open("/data/params/d/FalconCurveSpeedOffsetKph") as f:
            self._offset_kph = clamp_curve_offset_kph(f.read().strip())
        except Exception:
          self._offset_kph = CURVE_OFFSET_DEFAULT_KPH
    return self._offset_kph

  def update(self, model, roll, offset_kph=None, stock_offset_enabled=True):
    if offset_kph is None:
      offset_kph = self._read_offset_kph()
    else:
      offset_kph = clamp_curve_offset_kph(offset_kph)

    velocities = list(model.velocity.x)
    v_now = velocities[0] if velocities else 0.0
    if not math.isfinite(v_now):
      v_now = 0.0

    target = 0.0
    self.v_target_cap = None
    for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
      if not (math.isfinite(t) and math.isfinite(v) and math.isfinite(yaw_rate) and math.isfinite(roll)):
        continue
      # lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * (roll + predicted_roll)
      lat_accel = v * yaw_rate - ACCELERATION_DUE_TO_GRAVITY * roll
      if t < LOOKAHEAD_TIME and abs(lat_accel) >= MAX_LAT_ACCEL:
        target = -MAX_ACCEL_OFFSET if stock_offset_enabled else 0.0
        if offset_kph < 0.0:
          # Target speed at the curve: model speed there plus the
          # (negative) correction. The planner caps v_cruise at this.
          target_v = max(0.0, v + offset_kph * KPH_TO_MS)
          self.v_target_cap = target_v
          if t > 0.5:
            required = (target_v - v_now) / t
            if math.isfinite(required):
              target = min(target, max(required, -MAX_CURVE_DECEL_OFFSET))
        break
    max_step = MAX_OFFSET_JERK * self.dt
    self.accel_offset = float(np.clip(target, self.accel_offset - max_step, self.accel_offset + max_step))
    return min(self.accel_offset, 0.0)
