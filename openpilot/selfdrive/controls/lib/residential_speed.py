import math

# FalconPilot item 5: residential-road 30 km/h cap.
# Target-speed cap only; map data alone never brakes, and a lower
# driver-set speed is never raised. If the map claims a valid limit
# but the value is garbage/implausibly low, fail closed to the
# 30 km/h cap instead of releasing to the uncapped cruise speed.
# A valid limit above 30 km/h means "not a residential road": no cap.
RESIDENTIAL_CAP_KPH = 30.0
KPH_TO_MS = 1000.0 / 3600.0
RESIDENTIAL_CAP_MS = RESIDENTIAL_CAP_KPH * KPH_TO_MS
MIN_PLAUSIBLE_LIMIT_MS = 5.0 * KPH_TO_MS


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def residential_capped_v_cruise(v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid, enabled=True):
  v = _num(v_cruise_ms)
  v_cruise_ms = 0.0 if v is None else max(0.0, v)
  if enabled is not True or map_speed_limit_valid is not True:
    return v_cruise_ms
  limit = _num(map_speed_limit_ms)
  if limit is None or limit < MIN_PLAUSIBLE_LIMIT_MS:
    return min(v_cruise_ms, RESIDENTIAL_CAP_MS)
  if limit > RESIDENTIAL_CAP_MS + 0.1:
    return v_cruise_ms
  return min(v_cruise_ms, RESIDENTIAL_CAP_MS, limit)
