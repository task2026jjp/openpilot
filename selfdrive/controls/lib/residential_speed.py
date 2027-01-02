import math
import numbers

# FalconPilot item 5: residential road 30 km/h cap.
# Detection available in this tree is the map speed limit from
# liveMapDataSP (no road-class field is exposed): a valid map limit
# at or below 30 km/h is treated as a residential / living road.
# This only caps the cruise target speed; it never raises a lower
# driver-set speed and never commands braking by itself.
RESIDENTIAL_CAP_KPH = 30.0
KPH_TO_MS = 1000.0 / 3600.0
RESIDENTIAL_CAP_MS = RESIDENTIAL_CAP_KPH * KPH_TO_MS


def _finite_real(value):
  if isinstance(value, bool) or not isinstance(value, numbers.Real):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def residential_capped_v_cruise(v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid, enabled=True):
  if enabled is not True or map_speed_limit_valid is not True:
    return v_cruise_ms

  v_cruise = _finite_real(v_cruise_ms)
  map_speed_limit = _finite_real(map_speed_limit_ms)
  if v_cruise is None or map_speed_limit is None:
    return v_cruise_ms
  if map_speed_limit <= 0.0 or map_speed_limit > RESIDENTIAL_CAP_MS + 0.1:
    return v_cruise_ms
  return min(v_cruise, RESIDENTIAL_CAP_MS, map_speed_limit)
