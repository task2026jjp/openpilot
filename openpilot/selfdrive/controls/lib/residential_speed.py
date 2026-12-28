import math

# FalconPilot item 5: residential road 30 km/h cap.
# Detection available in this tree is the map speed limit from
# liveMapDataSP (no road-class field is exposed): a valid map limit
# at or below 30 km/h is treated as a residential / living road.
# This only caps the cruise target speed; it never raises a lower
# driver-set speed and never commands braking by itself.
_cache = {"t": 0.0, "v": None}
def _read_kph():
  import time as _time
  now = _time.monotonic()
  if _cache["v"] is not None and now - _cache["t"] < 1.0:
    return _cache["v"]
  v = _read_kph_uncached()
  _cache["t"], _cache["v"] = now, v
  return v

def _read_kph_uncached():
  try:
    with open("/data/params/d/FalconResidentialSpeedKph") as f:
      v = int(f.read().strip())
    return float(v) if 10 <= v <= 30 else 30.0
  except Exception:
    return 30.0

RESIDENTIAL_CAP_KPH = 30.0
DETECT_THRESHOLD_MS = 30.0 * 1000.0 / 3600.0
KPH_TO_MS = 1000.0 / 3600.0
RESIDENTIAL_CAP_MS = RESIDENTIAL_CAP_KPH * KPH_TO_MS


def residential_capped_v_cruise(v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid, enabled=True):
  if enabled is not True or map_speed_limit_valid is not True:
    return v_cruise_ms
  if not (math.isfinite(v_cruise_ms) and math.isfinite(map_speed_limit_ms)):
    return v_cruise_ms
  if map_speed_limit_ms <= 0.0 or map_speed_limit_ms > DETECT_THRESHOLD_MS + 0.1:
    return v_cruise_ms
  cap_ms = _read_kph() * KPH_TO_MS  # re-read: parked changes apply without restart
  return min(v_cruise_ms, cap_ms, map_speed_limit_ms)
