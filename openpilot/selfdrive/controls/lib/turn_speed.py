import math

# FalconPilot item 7: slow down to about 20 km/h before a turn.
# A turn is inferred from one blinker on plus predicted lateral
# acceleration ahead in the model path, at town speeds only, so a
# highway lane change does not trigger it. This only caps the cruise
# target speed; it never raises a lower driver-set speed and never
# commands braking from map data alone.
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
    with open("/data/params/d/FalconTurnSpeedKph") as f:
      v = int(f.read().strip())
    return float(v) if 5 <= v <= 40 else 20.0
  except Exception:
    return 20.0

TURN_TARGET_KPH = 20.0
TURN_MAX_V_EGO_KPH = 60.0
TURN_MIN_PRED_LAT_ACCEL = 1.5  # m/s^2
KPH_TO_MS = 1000.0 / 3600.0


def turn_capped_v_cruise(v_cruise_ms, v_ego_ms, one_blinker, max_pred_lat_accel, enabled=True):
  if not enabled or not one_blinker:
    return v_cruise_ms
  if not (math.isfinite(v_cruise_ms) and math.isfinite(v_ego_ms) and math.isfinite(max_pred_lat_accel)):
    return v_cruise_ms
  target_kph = _read_kph()  # re-read: parked changes apply without restart
  v_ego_kph = v_ego_ms / KPH_TO_MS
  if v_ego_kph <= target_kph or v_ego_kph > TURN_MAX_V_EGO_KPH:
    return v_cruise_ms
  if abs(max_pred_lat_accel) < TURN_MIN_PRED_LAT_ACCEL:
    return v_cruise_ms
  return min(v_cruise_ms, target_kph * KPH_TO_MS)
