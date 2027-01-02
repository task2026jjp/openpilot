import math

# FalconPilot: general-road map speed-limit link (stock Sunnypilot
# Speed Limit Assist is highway-oriented). Cap target speed only;
# never raise a lower driver-set speed, map data alone never brakes.
# Garbage/implausible limit is ignored: map data alone never
# brakes, so a map glitch must not cap cruise speed.
MIN_LIMIT_MS = 5.0 / 3.6
MAX_LIMIT_MS = 40.0  # 144 km/h, above any Japanese limit
FALLBACK_CAP_MS = 30.0 / 3.6


def _num(x):
  if isinstance(x, bool) or not isinstance(x, (int, float)):
    return None
  try:
    value = float(x)
  except (OverflowError, ValueError):
    return None
  return value if math.isfinite(value) else None


def speed_limit_capped_v_cruise(v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid, enabled=True):
  v = _num(v_cruise_ms)
  v_cruise_ms = 0.0 if v is None else max(0.0, v)
  if enabled is not True or map_speed_limit_valid is not True:
    return v_cruise_ms
  limit = _num(map_speed_limit_ms)
  if limit is None or not (MIN_LIMIT_MS <= limit <= MAX_LIMIT_MS):
    return v_cruise_ms  # implausible map value: no cap
  return min(v_cruise_ms, limit)
