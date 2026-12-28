import math

# FalconPilot item 10: narrow road / parked vehicle warning.
# Warn when the road ahead is narrow or a parked vehicle is ahead;
# slow by capping the cruise target speed only (no sudden braking).
# False-warning suppression: the condition must persist for several
# consecutive frames, town speeds only, and driver gas/brake input
# overrides the slowdown (driver judgment first).
WARN_WIDTH_M = 4.5
SLOW_WIDTH_M = 4.0
SLOW_TARGET_KPH = 20.0
MAX_V_EGO_KPH = 50.0
MIN_CONSECUTIVE_FRAMES = 10  # ~0.5 s at 20 Hz
KPH_TO_MS = 1000.0 / 3600.0


def narrow_road_assessment(v_cruise_ms, v_ego_ms, road_width_m, parked_vehicle_ahead,
                           consecutive_frames, gas_pressed=False, brake_pressed=False, enabled=True):
  """Return (v_cruise_ms, warn, slow)."""
  if not enabled or consecutive_frames < MIN_CONSECUTIVE_FRAMES:
    return v_cruise_ms, False, False
  if not (math.isfinite(v_cruise_ms) and math.isfinite(v_ego_ms)):
    return v_cruise_ms, False, False
  if v_ego_ms / KPH_TO_MS > MAX_V_EGO_KPH or v_ego_ms <= 0.0:
    return v_cruise_ms, False, False
  width_valid = road_width_m is not None and math.isfinite(road_width_m) and 0.0 < road_width_m < 30.0
  narrow = width_valid and road_width_m < WARN_WIDTH_M
  if not narrow and not parked_vehicle_ahead:
    return v_cruise_ms, False, False
  slow_needed = parked_vehicle_ahead or (width_valid and road_width_m < SLOW_WIDTH_M)
  if slow_needed and not gas_pressed and not brake_pressed:
    return min(v_cruise_ms, SLOW_TARGET_KPH * KPH_TO_MS), True, True
  return v_cruise_ms, True, False
