import math

# FalconPilot item 6: cap the cruise target at the map speed limit.
# Target-speed cap only; map data alone never brakes, and a lower
# driver-set speed is never raised. If the map claims a valid limit
# but the value is garbage/implausible, fail closed to a 30 km/h cap
# instead of releasing to the uncapped cruise speed (the planner
# additionally latches the last valid cap across validity flicker).
MIN_LIMIT_MS = 5.0 / 3.6
MAX_LIMIT_MS = 40.0  # 144 km/h, above any Japanese limit
FALLBACK_CAP_MS = 30.0 / 3.6


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def speed_limit_capped_v_cruise(v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid, enabled=True):
  v = _num(v_cruise_ms)
  v_cruise_ms = 0.0 if v is None else max(0.0, v)
  if enabled is not True or map_speed_limit_valid is not True:
    return v_cruise_ms
  limit = _num(map_speed_limit_ms)
  if limit is None or not (MIN_LIMIT_MS <= limit <= MAX_LIMIT_MS):
    return min(v_cruise_ms, FALLBACK_CAP_MS)
  return min(v_cruise_ms, limit)
