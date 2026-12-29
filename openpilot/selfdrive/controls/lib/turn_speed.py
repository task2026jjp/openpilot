import math

# FalconPilot item 7: slow to about 20 km/h before a turn.
# Target-speed cap only. The cap is latched (TurnSpeedCap) so a
# one-frame blinker / lateral-accel dropout does not release it
# mid-turn; it releases only after the turn condition has been
# absent for RELEASE_S, on an explicit disable, above town speed,
# or after MAX_ACTIVE_S (stuck-blinker guard, then re-trigger is
# required). Invalid inputs while the turn condition may apply
# fail closed to the cap, never to the uncapped cruise speed.
TURN_TARGET_KPH = 20.0
TURN_MAX_V_EGO_KPH = 60.0
TURN_MIN_PRED_LAT_ACCEL = 1.5
TURN_RELEASE_LAT_ACCEL = 1.0
RELEASE_S = 2.0
MAX_ACTIVE_S = 60.0
KPH_TO_MS = 1000.0 / 3600.0
TURN_CAP_MS = TURN_TARGET_KPH * KPH_TO_MS


def _num(value):
  if isinstance(value, bool):
    return None
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return None
  return value if math.isfinite(value) else None


def _sanitize_v_cruise(v_cruise_ms):
  v = _num(v_cruise_ms)
  return 0.0 if v is None else max(0.0, v)


def turn_capped_v_cruise(v_cruise_ms, v_ego_ms, one_blinker, max_pred_lat_accel, enabled=True):
  v_cruise_ms = _sanitize_v_cruise(v_cruise_ms)
  if enabled is not True or one_blinker is not True:
    return v_cruise_ms
  v_ego_ms = _num(v_ego_ms)
  max_pred_lat_accel = _num(max_pred_lat_accel)
  if v_ego_ms is None or max_pred_lat_accel is None:
    return min(v_cruise_ms, TURN_CAP_MS)
  if v_ego_ms / KPH_TO_MS > TURN_MAX_V_EGO_KPH:
    return v_cruise_ms
  if abs(max_pred_lat_accel) < TURN_MIN_PRED_LAT_ACCEL:
    return v_cruise_ms
  return min(v_cruise_ms, TURN_CAP_MS)


class TurnSpeedCap:
  """Latched turn cap; call update() once per planner frame."""

  def __init__(self, dt=0.05):
    dt = _num(dt)
    self.dt = dt if dt is not None and 0.0 < dt <= 1.0 else 0.05
    self.active = False
    self._release_frames = 0
    self._active_frames = 0
    self._cooldown = False  # after MAX_ACTIVE_S, until condition drops

  def reset(self):
    self.active = False
    self._release_frames = 0
    self._active_frames = 0
    self._cooldown = False

  def update(self, v_cruise_ms, v_ego_ms, one_blinker, max_pred_lat_accel, enabled=True):
    v_cruise_ms = _sanitize_v_cruise(v_cruise_ms)
    if enabled is not True:
      self.reset()
      return v_cruise_ms
    v_ego = _num(v_ego_ms)
    lat = _num(max_pred_lat_accel)
    condition = (one_blinker is True and v_ego is not None and lat is not None
                 and v_ego / KPH_TO_MS <= TURN_MAX_V_EGO_KPH
                 and abs(lat) >= TURN_MIN_PRED_LAT_ACCEL)
    # Unknown speed/lat while signalling: may be a turn, fail closed.
    unknown = one_blinker is True and (v_ego is None or lat is None)
    if not condition and not unknown:
      self._cooldown = False
    if self.active:
      self._active_frames += 1
      if v_ego is not None and v_ego / KPH_TO_MS > TURN_MAX_V_EGO_KPH:
        self.reset()
        return v_cruise_ms
      if self._active_frames * self.dt >= MAX_ACTIVE_S:
        self.reset()
        self._cooldown = True
        return v_cruise_ms
      turn_over = (one_blinker is not True) or (lat is not None and abs(lat) < TURN_RELEASE_LAT_ACCEL)
      if turn_over and not unknown:
        self._release_frames += 1
        if self._release_frames * self.dt >= RELEASE_S:
          self.reset()
          return v_cruise_ms
      else:
        self._release_frames = 0
      return min(v_cruise_ms, TURN_CAP_MS)
    if unknown:
      return min(v_cruise_ms, TURN_CAP_MS)
    if condition and not self._cooldown:
      self.active = True
      self._active_frames = 0
      self._release_frames = 0
      return min(v_cruise_ms, TURN_CAP_MS)
    return v_cruise_ms
