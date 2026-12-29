import math

# FalconPilot item 10: narrow road / parked vehicle warning.
# Warn when the road ahead is narrow or a parked vehicle is ahead;
# slow by capping the cruise target speed only (no sudden braking).
# False-warning suppression: the condition must persist for several
# consecutive frames, town speeds only, and driver gas/brake input
# overrides the slowdown (driver judgment first).
# All booleans are strict (only True counts) and a non-finite
# v_cruise never passes through.
WARN_WIDTH_M = 4.5
SLOW_WIDTH_M = 4.0
SLOW_TARGET_KPH = 20.0
MAX_V_EGO_KPH = 50.0
MIN_CONSECUTIVE_FRAMES = 10  # ~0.5 s at 20 Hz
KPH_TO_MS = 1000.0 / 3600.0


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def narrow_road_assessment(v_cruise_ms, v_ego_ms, road_width_m, parked_vehicle_ahead,
                           consecutive_frames, gas_pressed=False, brake_pressed=False, enabled=True):
  """Return (v_cruise_ms, warn, slow)."""
  v = _num(v_cruise_ms)
  v_cruise_ms = 0.0 if v is None else max(0.0, v)
  frames = _num(consecutive_frames)
  if enabled is not True or frames is None or frames < MIN_CONSECUTIVE_FRAMES:
    return v_cruise_ms, False, False
  v_ego = _num(v_ego_ms)
  if v_ego is None or v_ego / KPH_TO_MS > MAX_V_EGO_KPH or v_ego <= 0.0:
    return v_cruise_ms, False, False
  width = _num(road_width_m)
  width_valid = width is not None and 0.0 < width < 30.0
  narrow = width_valid and width < WARN_WIDTH_M
  parked = parked_vehicle_ahead is True
  if not narrow and not parked:
    return v_cruise_ms, False, False
  slow_needed = parked or (width_valid and width < SLOW_WIDTH_M)
  if slow_needed and gas_pressed is not True and brake_pressed is not True:
    return min(v_cruise_ms, SLOW_TARGET_KPH * KPH_TO_MS), True, True
  return v_cruise_ms, True, False
