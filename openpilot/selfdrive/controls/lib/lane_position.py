"""Lane position guidance before a turn (Japan, left-hand traffic).

Guidance only: never steers. Turn intent comes from the blinker because
no navigation route data is connected in this tree yet.
"""


def lane_position_warning(left_blinker: bool, right_blinker: bool, v_ego: float,
                          lane_center_offset: float | None, enabled: bool = True) -> bool:
  """Warn when positioned on the wrong side for the intended turn.

  lane_center_offset: road center lateral offset from ego, metres,
  positive = center is to the left. Before a left turn the car should be
  left of center (offset negative); before a right turn, right of center
  is wrong in left-hand traffic, so warn when far right of center too.
  """
  if not enabled or lane_center_offset is None:
    return False
  if bool(left_blinker) == bool(right_blinker):
    return False
  if not (0.0 < v_ego <= 60.0 / 3.6):
    return False
  if left_blinker:
    return lane_center_offset > 0.5
  return lane_center_offset < -0.5


def recommended_offset(left_blinker: bool, right_blinker: bool, road_width: float | None) -> float | None:
  """Target lateral offset from road center before the turn, metres.

  Positive = left of center. Guidance value only; steering connection
  and navigation route input are not implemented in this tree.
  """
  if bool(left_blinker) == bool(right_blinker) or road_width is None or road_width <= 0:
    return None
  side = 1.0 if left_blinker else -1.0
  return side * min(1.0, road_width / 4.0)
