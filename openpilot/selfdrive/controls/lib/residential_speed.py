import math

# FalconPilot item 5: residential road 30 km/h cap.
# Detection available in this tree is the map speed limit from
# liveMapDataSP (no road-class field is exposed): a valid map limit
# at or below 30 km/h is treated as a residential / living road.
# This only caps the cruise target speed; it never raises a lower
# driver-set speed and never commands braking by itself.
RESIDENTIAL_CAP_KPH = 30.0
KPH_TO_MS = 1000.0 / 3600.0
RESIDENTIAL_CAP_MS = RESIDENTIAL_CAP_KPH * KPH_TO_MS


def residential_capped_v_cruise(v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid, enabled=True):
  if not enabled or not map_speed_limit_valid:
    return v_cruise_ms
  if not (math.isfinite(v_cruise_ms) and math.isfinite(map_speed_limit_ms)):
    return v_cruise_ms
  if map_speed_limit_ms <= 0.0 or map_speed_limit_ms > RESIDENTIAL_CAP_MS + 0.1:
    return v_cruise_ms
  return min(v_cruise_ms, RESIDENTIAL_CAP_MS, map_speed_limit_ms)
