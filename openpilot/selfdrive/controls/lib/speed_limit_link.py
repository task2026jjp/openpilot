import math

# FalconPilot item 6: link the cruise target speed to the map speed
# limit. This only caps the target speed at the map limit; it never
# raises a lower driver-set speed, never commands braking by itself,
# and does nothing when the map limit is invalid or missing.


def speed_limit_capped_v_cruise(v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid, enabled=True):
  if not enabled or not map_speed_limit_valid:
    return v_cruise_ms
  if not (math.isfinite(v_cruise_ms) and math.isfinite(map_speed_limit_ms)):
    return v_cruise_ms
  if map_speed_limit_ms <= 0.0:
    return v_cruise_ms
  return min(v_cruise_ms, map_speed_limit_ms)
