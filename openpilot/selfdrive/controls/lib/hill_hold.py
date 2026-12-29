import math

# FalconPilot item 9: hill rollback prevention at stop / start.
# Grade is estimated from the model path slope ahead (dz/dx).
# - While the planner already wants to stop on an uphill grade, keep
#   should_stop and request enough brake accel to hold.
# - If rollback is detected (negative v_ego, any magnitude) on an
#   uphill grade, request stronger brake accel and should_stop.
# - When starting uphill, add grade compensation so the accel
#   request covers the hill load instead of rolling back first;
#   only when the planner already intends to move (a_target not
#   braking), never to launch against a stop plan.
# Unknown grade must not release an existing stop hold. It does not
# act when: disabled, grade below 3% (and no stop hold to protect),
# driver presses gas (start intent) or brake, speed is above
# walking pace (except rollback), or longitudinal control is not
# openpilot's (checked by the caller). All booleans are strict:
# only True counts.
MIN_GRADE = 0.03
HOLD_ACCEL = -0.5
ROLLBACK_ACCEL = -1.0
MAX_GRADE_COMP = 0.8
G = 9.81


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def estimate_grade(xs, zs):
  try:
    pairs = [(_num(x), _num(z)) for x, z in zip(xs, zs, strict=False)]
  except TypeError:
    return None
  origin = None
  for x, z in pairs:
    if x is None or z is None:
      continue
    if origin is None:
      origin = (x, z)
      continue
    if x - origin[0] >= 8.0:
      grade = (z - origin[1]) / (x - origin[0])
      return grade if math.isfinite(grade) and abs(grade) <= 0.25 else None
  return None


def hill_hold(a_target, should_stop, v_ego, standstill, grade,
              brake_pressed=False, gas_pressed=False, enabled=True):
  """Return (a_target, should_stop, active)."""
  if enabled is not True or brake_pressed is True or gas_pressed is True:
    a = _num(a_target)
    return (HOLD_ACCEL if a is None else a), should_stop is True, False
  a_target = _num(a_target)
  v_ego = _num(v_ego)
  if a_target is None or v_ego is None:
    return HOLD_ACCEL, True, True
  grade = _num(grade)
  if grade is None:
    # Unknown grade must not release an existing stop hold, and
    # rollback brakes regardless of the (unknown) grade.
    if should_stop is True and (standstill is True or v_ego < 0.5):
      return min(a_target, HOLD_ACCEL), True, True
    if v_ego < -0.1:
      return min(a_target, ROLLBACK_ACCEL), True, True
    return a_target, should_stop is True, False
  if v_ego < -0.1 and grade >= MIN_GRADE:  # rolling back uphill
    return min(a_target, ROLLBACK_ACCEL), True, True
  if grade < MIN_GRADE:
    # Still protect an existing stop hold at standstill.
    if should_stop is True and (standstill is True or v_ego < 0.5):
      return min(a_target, HOLD_ACCEL), True, True
    return a_target, should_stop is True, False
  if standstill is True or v_ego < 0.5:
    if should_stop is True:
      return min(a_target, HOLD_ACCEL), True, True
    # Starting uphill: cover the hill load so it does not roll back.
    comp = min(G * grade, MAX_GRADE_COMP)
    if -0.1 <= a_target < comp:
      return comp, False, True
  return a_target, should_stop is True, False
