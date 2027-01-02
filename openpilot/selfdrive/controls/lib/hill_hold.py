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
# openpilot's (checked by the caller). Booleans accept True/1 only.
MIN_GRADE = 0.03
HOLD_ACCEL = -0.5
ROLLBACK_ACCEL = -1.0
MAX_GRADE_COMP = 0.8
G = 9.81
ROLLBACK_V_MS = -0.02  # any real rollback, not only < -0.1 m/s

def _true(value):
  """True for True / 1 / 1.0 / numpy integer or bool 1; garbage never counts."""
  if value is True:
    return True
  if isinstance(value, (str, bytes, bytearray)):
    return False
  try:
    return float(value) == 1.0 and value == 1
  except (TypeError, ValueError, OverflowError):
    return False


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
  if not _true(enabled) or _true(brake_pressed) or _true(gas_pressed):
    # Disabled / driver override: never invent a brake request from a
    # garbage accel; pass a neutral 0 and let the planner sanitize.
    a = _num(a_target)
    return (0.0 if a is None else a), _true(should_stop), False
  a_target = _num(a_target)
  v_ego = _num(v_ego)
  # Abnormal accel/speed must not invent a brake request at speed or
  # without stop intent (Ergo critical: a_target=NaN, v_ego=30 and
  # a_target=1.0, v_ego=NaN both returned -0.5/should_stop). Only an
  # existing stop intent / standstill is protected; otherwise return
  # a neutral, non-positive accel and let the planner's invalid-plan
  # handling decide. Unknown speed must not weaken a stronger brake.
  stop_intent = _true(should_stop) or _true(standstill)
  if a_target is None:
    if stop_intent or (v_ego is not None and v_ego < 0.5):
      return HOLD_ACCEL, True, True
    return 0.0, False, False
  if v_ego is None:
    if stop_intent:
      return min(a_target, HOLD_ACCEL), True, True
    return min(a_target, 0.0), False, False
  grade = _num(grade)
  if grade is None:
    # Unknown grade must not release an existing stop hold. Rollback
    # with unknown grade brakes only under stop intent: on flat or
    # downhill ground (or intentional reverse) it must not intervene
    # (Ergo high: grade=None, v_ego=-0.1, a_target=0 returned -1.0).
    if _true(should_stop) and (_true(standstill) or v_ego < 0.5):
      return min(a_target, HOLD_ACCEL), True, True
    if stop_intent and v_ego < ROLLBACK_V_MS:
      return min(a_target, ROLLBACK_ACCEL), True, True
    return a_target, _true(should_stop), False
  # Hold force must cover gravity on the grade, not a fixed -0.5.
  hold_accel = max(-2.0, min(HOLD_ACCEL, -(G * max(grade, 0.0) + 0.3)))
  rollback_accel = max(-2.5, min(ROLLBACK_ACCEL, hold_accel - 0.5))
  if v_ego < ROLLBACK_V_MS and grade >= MIN_GRADE:  # rolling back uphill
    return min(a_target, rollback_accel), True, True
  if grade < MIN_GRADE:
    # Still protect an existing stop hold at standstill.
    if _true(should_stop) and (_true(standstill) or v_ego < 0.5):
      return min(a_target, hold_accel), True, True
    return a_target, _true(should_stop), False
  if _true(standstill) or v_ego < 0.5:
    if _true(should_stop):
      return min(a_target, hold_accel), True, True
    # Starting uphill: cover the hill load so it does not roll back.
    comp = min(G * grade, MAX_GRADE_COMP)
    # Only top up a non-negative (move-intent) request. A braking
    # request must NEVER be flipped into acceleration (Ergo critical:
    # a_target=-0.05, grade=0.03 returned +0.294).
    if 0.0 <= a_target < comp:
      return min(comp, a_target + 0.3), False, True  # jerk-limited step
  return a_target, _true(should_stop), False
