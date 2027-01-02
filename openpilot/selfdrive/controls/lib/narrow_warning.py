"""FalconPilot narrow-road / parked-vehicle warning (warning only).

No vehicle control output exists in this module: no braking, no
acceleration, no steering, no speed cap. It returns a warning level
and display text only.

Remaining-width estimation:
  remaining = effective road width - parked-vehicle protrusion
              - oncoming-vehicle occupancy
The estimate carries an error band; the lower bound decides the
warning level. Unknown inputs never produce a "passable" display:
the level stays at least CAUTION and the text says it cannot judge.
"""
import math

LEVEL_NONE = 0      # enough margin: display only
LEVEL_CAUTION = 1   # small margin: caution display + voice suggestion
LEVEL_STRONG = 2    # almost no margin / lower bound below vehicle width

DEFAULT_VEHICLE_WIDTH_M = 1.9   # including mirrors, experiment default
CAUTION_MARGIN_M = 0.6          # margin below this -> caution
STRONG_MARGIN_M = 0.2           # margin below this -> strong
HYSTERESIS_M = 0.15             # level-change hysteresis
PERSIST_FRAMES = 3              # frames before level rises (strong: immediate)


def _num(v):
  if isinstance(v, bool):
    return None
  try:
    v = float(v)
  except (TypeError, ValueError, OverflowError):
    return None
  return v if math.isfinite(v) else None


class NarrowWarning:
  """Stateful warning judgment. Feed one frame at a time.

  Frame input (dict), all widths in metres, None = unknown:
    road_width_m            effective road width at the vehicle
    parked_protrusion_m     width taken by parked vehicles (0 if none)
    oncoming_occupancy_m    width taken by oncoming vehicle (0 if none)
    narrow_side             "left"/"right"/"both"/None
    vehicle_width_m         optional, defaults to 1.9

  Output (dict): level, remaining_width_m (estimate or None),
  remaining_lower_m, margin_lower_m, narrow_side, display_text,
  voice (suggested announcement key or None), control_output None.
  """

  def __init__(self):
    self.level = LEVEL_NONE
    self._pending_level = LEVEL_NONE
    self._pending_frames = 0

  def update(self, frame):
    frame = frame or {}
    road = _num(frame.get("road_width_m"))
    parked = _num(frame.get("parked_protrusion_m"))
    oncoming = _num(frame.get("oncoming_occupancy_m"))
    vehicle = _num(frame.get("vehicle_width_m")) or DEFAULT_VEHICLE_WIDTH_M
    side = frame.get("narrow_side")
    if side not in ("left", "right", "both"):
      side = None

    unknown = road is None or parked is None or oncoming is None \
        or road <= 0 or parked < 0 or oncoming < 0 or vehicle <= 0
    if unknown:
      # Never display passable/safe when unknown; keep at least caution.
      self.level = max(self.level, LEVEL_CAUTION)
      self._pending_level = self.level
      self._pending_frames = 0
      return self._out(None, None, None, side, unknown=True)

    remaining = road - parked - oncoming
    # Error band grows with the number/size of estimated terms.
    error = 0.2 + 0.1 * (parked > 0) + 0.1 * (oncoming > 0)
    lower = remaining - error
    margin_lower = lower - vehicle

    # Raw level from lower-bound margin, with hysteresis on the way down.
    if margin_lower < STRONG_MARGIN_M:
      raw = LEVEL_STRONG
    elif margin_lower < CAUTION_MARGIN_M:
      raw = LEVEL_CAUTION
    else:
      raw = LEVEL_NONE
    if raw < self.level:
      # Require extra margin before lowering the level.
      thresholds = {LEVEL_STRONG: STRONG_MARGIN_M, LEVEL_CAUTION: CAUTION_MARGIN_M}
      if margin_lower < thresholds.get(self.level, 0.0) + HYSTERESIS_M:
        raw = self.level

    if raw > self.level:
      if raw == LEVEL_STRONG:
        self.level = raw  # strong warning is immediate
        self._pending_frames = 0
      else:
        if raw == self._pending_level:
          self._pending_frames += 1
        else:
          self._pending_level = raw
          self._pending_frames = 1
        if self._pending_frames >= PERSIST_FRAMES:
          self.level = raw
          self._pending_frames = 0
    else:
      self.level = raw
      self._pending_level = raw
      self._pending_frames = 0

    return self._out(remaining, lower, margin_lower, side, unknown=False)

  def _out(self, remaining, lower, margin_lower, side, unknown):
    side_text = {"left": "左側", "right": "右側", "both": "両側"}.get(side, "")
    if unknown:
      text = "狭路判定できません"
      voice = None
    elif self.level == LEVEL_STRONG:
      text = f"{side_text}狭路・余裕ほぼなし" if side_text else "狭路・余裕ほぼなし"
      voice = "narrow_strong"
    elif self.level == LEVEL_CAUTION:
      text = f"{side_text}狭路注意" if side_text else "狭路注意"
      voice = "narrow_caution"
    else:
      text = ""  # display only; never claim "passable/safe" as a judgment
      voice = None
    return {
      "level": self.level,
      "remaining_width_m": None if remaining is None else round(remaining, 2),
      "remaining_lower_m": None if lower is None else round(lower, 2),
      "margin_lower_m": None if margin_lower is None else round(margin_lower, 2),
      "narrow_side": side,
      "unknown": unknown,
      "display_text": text,
      "voice": voice,
      "control_output": None,  # warning only: never controls the vehicle
    }
