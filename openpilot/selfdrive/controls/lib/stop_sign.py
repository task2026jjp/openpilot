import math

# FalconPilot item 11: stop sign handling.
# There is no stop-sign position/direction data source in this tree,
# so map data alone never brakes. The only stop input used is the
# driving model's own planned stop with no lead vehicle (the model
# stopping for a stop sign / red light): warn the driver, do not
# accelerate toward it, and once stopped hold the stop until the
# driver operates the accelerator to start again.
# A latched hold is released ONLY by explicit driver accelerator
# input: not by the enable setting flipping off (a settings read
# failure must not drop a stop hold), not by bad inputs, and never
# by a timeout.
MAX_V_EGO_KPH = 50.0
KPH_TO_MS = 1000.0 / 3600.0


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def stop_sign_assessment(v_cruise_ms, v_ego_ms, model_should_stop, lead_present,
                         standstill, gas_pressed, hold_active, enabled=True):
  """Return (v_cruise_ms, warn, force_should_stop, hold_active)."""
  if gas_pressed is True:
    v = _num(v_cruise_ms)
    return (0.0 if v is None else max(0.0, v)), False, False, False
  v_cruise = _num(v_cruise_ms)
  v_ego = _num(v_ego_ms)
  if v_cruise is None or v_ego is None:
    # Bad inputs must never pass through and must not drop a latch.
    return (0.0, True, True, True) if hold_active is True else (0.0, False, False, False)
  v_cruise = max(0.0, v_cruise)
  if hold_active is True:
    return 0.0, True, True, True
  if enabled is not True:
    return v_cruise, False, False, False
  if model_should_stop is True and lead_present is not True and -0.5 <= v_ego <= MAX_V_EGO_KPH * KPH_TO_MS:
    if v_ego < 0.5 or standstill is True:
      return 0.0, True, True, True
    # Approaching a planned stop: warn, never accelerate toward it.
    return min(v_cruise, v_ego), True, False, False
  return v_cruise, False, False, False
