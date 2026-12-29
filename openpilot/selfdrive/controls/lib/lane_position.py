"""Lane position guidance before a turn (Japan, left-hand traffic).

Guidance only: never steers. Turn intent comes from the blinker because
no navigation route data is connected in this tree yet.
All booleans are strict (only True counts) and non-finite or
implausible geometry never produces guidance.
"""
import math


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def lane_position_warning(left_blinker: bool, right_blinker: bool, v_ego: float,
                          lane_center_offset: float | None, enabled: bool = True) -> bool:
  """Warn when positioned on the wrong side for the intended turn.

  lane_center_offset: road center lateral offset from ego, metres,
  positive = center is to the left. Before a left turn the car should be
  left of center (offset negative); before a right turn, right of center
  is wrong in left-hand traffic, so warn when far right of center too.
  """
  if enabled is not True:
    return False
  left, right = left_blinker is True, right_blinker is True
  if left == right:
    return False
  v_ego = _num(v_ego)
  offset = _num(lane_center_offset)
  if v_ego is None or offset is None or abs(offset) > 10.0:
    return False
  if not (0.0 < v_ego <= 60.0 / 3.6):
    return False
  if left:
    return offset > 0.5
  return offset < -0.5


def recommended_offset(left_blinker: bool, right_blinker: bool, road_width: float | None) -> float | None:
  """Target lateral offset from road center before the turn, metres.

  Positive = left of center. Guidance value only; steering connection
  and navigation route input are not implemented in this tree.
  """
  left, right = left_blinker is True, right_blinker is True
  width = _num(road_width)
  if left == right or width is None or not (0.0 < width <= 30.0):
    return None
  side = 1.0 if left else -1.0
  return side * min(1.0, width / 4.0)
