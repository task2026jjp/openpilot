import math
from numbers import Real

def _ok(v):
  return isinstance(v, Real) and not isinstance(v, bool) and math.isfinite(v) and v >= 0

# FalconPilot item 11: stop sign handling.
# There is no stop-sign position/direction data source in this tree,
# so map data alone never brakes. The only stop input used is the
# driving model's own planned stop with no lead vehicle (the model
# stopping for a stop sign / red light): warn the driver, do not
# accelerate toward it, and once stopped hold the stop until the
# driver operates the accelerator to start again.
MAX_V_EGO_KPH = 50.0
KPH_TO_MS = 1000.0 / 3600.0


def stop_sign_assessment(v_cruise_ms, v_ego_ms, model_should_stop, lead_present,
                         standstill, gas_pressed, hold_active, enabled=True):
  """Return (v_cruise_ms, warn, force_should_stop, hold_active)."""
  # Finite check first, never bypassed: NaN/inf must never pass
  # through, and a latched stop must not drop on bad inputs.
  if not (_ok(v_cruise_ms) and _ok(v_ego_ms)):
    if hold_active:
      return 0.0, True, True, True
    return 0.0, False, False, hold_active
  if not enabled or gas_pressed:
    return v_cruise_ms, False, False, False

  # Latched stop: stay holding until driver accelerator input,
  # regardless of model_should_stop / lead / speed / standstill.
  if hold_active:
    return min(v_cruise_ms, 0.0), True, True, True

  if model_should_stop and not lead_present and 0.0 <= v_ego_ms / KPH_TO_MS <= MAX_V_EGO_KPH:
    if standstill or v_ego_ms < 0.5:
      return min(v_cruise_ms, 0.0), True, True, True
    # Approaching a planned stop: warn, never accelerate toward it.
    return min(v_cruise_ms, v_ego_ms), True, False, hold_active

  return v_cruise_ms, False, False, False
