import math

# FalconPilot item 9: hill rollback prevention at stop / start.
# Grade is estimated from the model path slope ahead (dz/dx).
# - While the planner already wants to stop on an uphill grade, keep
#   should_stop and request enough brake accel to hold.
# - If rollback is detected (negative v_ego) on an uphill grade,
#   request stronger brake accel and should_stop.
# - When starting uphill, add grade compensation so the accel
#   request covers the hill load instead of rolling back first.
# It does not act when: disabled, grade unknown or below 3%, driver
# presses gas (start intent) or brake, speed is above walking pace
# (except rollback), or longitudinal control is not openpilot's
# (checked by the caller).
MIN_GRADE = 0.03
HOLD_ACCEL = -0.5
ROLLBACK_ACCEL = -1.0
MAX_GRADE_COMP = 0.8
G = 9.81
_rollback_latched = False


def estimate_grade(xs, zs):
  try:
    x0, z0 = float(xs[0]), float(zs[0])
    for x, z in zip(xs, zs, strict=False):
      x, z = float(x), float(z)
      if x - x0 >= 8.0:
        if not (math.isfinite(x) and math.isfinite(z) and math.isfinite(x0) and math.isfinite(z0)):
          return None
        grade = (z - z0) / (x - x0)
        return max(-0.4, min(0.4, grade)) if math.isfinite(grade) else None
  except (TypeError, ValueError, IndexError):
    return None
  return None


def hill_hold(a_target, should_stop, v_ego, standstill, grade,
              brake_pressed=False, gas_pressed=False, enabled=True):
  """Return (a_target, should_stop, active)."""
  global _rollback_latched
  if not enabled or grade is None or brake_pressed or gas_pressed:
    _rollback_latched = False
    return a_target, should_stop, False
  if not (math.isfinite(v_ego) and math.isfinite(grade)):
    return a_target, should_stop, False
  if not math.isfinite(a_target):
    # NaN/inf must not erase a braking request on a hill.
    if grade >= MIN_GRADE and v_ego < 0.5:
      return -min(G * grade, 4.0), True, True
    return 0.0, should_stop, False
  if grade < MIN_GRADE:
    return a_target, should_stop, False

  if -1.5 < v_ego < -0.01:
    _rollback_latched = True
  if _rollback_latched:
    if v_ego >= 0 or gas_pressed or grade < MIN_GRADE:
      _rollback_latched = False
    else:
      return min(a_target, -max(1.0, min(G * grade * 1.5, 4.5))), True, True

  # Standstill flag alone is not enough: require near-zero speed too.
  if 0 <= v_ego < 1.5:
    if should_stop:
      fade = max(0.0, min(1.0, (1.5 - v_ego) / 0.5)) if v_ego > 1.0 else 1.0
      hold = -max(0.5, min(G * grade * 1.2, 4.0)) * fade
      return min(a_target, hold), True, fade > 0
    # Starting uphill: grade compensation ramps in smoothly as the
    # planner output rises through [-0.5, 0], no step discontinuity.
    comp = min(G * grade, MAX_GRADE_COMP)
    if a_target <= 0:
      return a_target, should_stop, False
    # Continuous start assistance, zero at a_target=0.
    assisted = a_target + comp * a_target / (a_target + 0.25)
    if assisted > a_target:
      return assisted, should_stop, True
  return a_target, should_stop, False
