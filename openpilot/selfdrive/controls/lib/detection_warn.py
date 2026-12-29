import math

# FalconPilot item 13: wrong-way / bicycle / lead vehicle warning.
# Warning only; this never brakes. False-warning suppression:
# conditions must persist for several consecutive frames and each
# detection needs distance, lateral offset and speed agreement.
# There is no bicycle classifier in this tree: a slow, side-offset
# lead is treated as a possible bicycle, which is a limitation.
# All booleans are strict (only True counts); a lead must actually
# be present for every warning kind.
MIN_CONSECUTIVE_FRAMES = 10  # ~0.5 s at 20 Hz


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def detection_warning(v_ego_ms, lead_present, lead_d_rel, lead_y_rel, lead_v_rel,
                      lead_prob, lead_v_abs, consecutive_frames, enabled=True):
  """Return warning kind: 'wrong_way' | 'bicycle' | 'lead' | None."""
  frames = _num(consecutive_frames)
  if enabled is not True or lead_present is not True or frames is None or frames < MIN_CONSECUTIVE_FRAMES:
    return None
  v_ego_ms, lead_d_rel, lead_y_rel, lead_v_rel, lead_prob, lead_v_abs = (
    _num(v) for v in (v_ego_ms, lead_d_rel, lead_y_rel, lead_v_rel, lead_prob, lead_v_abs))
  if None in (v_ego_ms, lead_d_rel, lead_y_rel, lead_v_rel, lead_prob, lead_v_abs):
    return None
  if not (0.0 <= v_ego_ms <= 50.0) or not (0.7 < lead_prob <= 1.0) or not (3.0 < lead_d_rel < 60.0):
    return None
  if abs(lead_y_rel) > 5.0 or abs(lead_v_rel) > 60.0 or not (-5.0 < lead_v_abs < 60.0):
    return None

  # Wrong-way: oncoming vehicle in our lane, closing much faster
  # than our own speed.
  if abs(lead_y_rel) < 1.2 and lead_v_rel < -(v_ego_ms + 5.0):
    return "wrong_way"

  # Possible bicycle: slow object offset to the side, ahead.
  if 0.8 < abs(lead_y_rel) < 2.5 and 1.0 < lead_v_abs < 7.0 and lead_d_rel < 30.0:
    return "bicycle"

  # Lead vehicle close ahead in lane.
  if abs(lead_y_rel) < 1.0 and lead_d_rel < 15.0 and v_ego_ms > 5.0:
    return "lead"

  return None
