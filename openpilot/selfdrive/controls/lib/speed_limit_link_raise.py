import math

# FalconPilot: cap at map limit, and raise set speed to limit
# e.g. entering 60 km/h road raises set speed to 60 km/h.
# Raise: hysteresis, rate limit, manual override latch, fail-closed.
# Ergo fix 2027-01-02: _num guard (None/str/bool), dt cap, 120km/h map cap.

def _num(x):
  if type(x) not in (int, float): return None
  try: return float(x) if math.isfinite(x) else None
  except OverflowError: return None

MAX_LIMIT_MS = 120.0 / 3.6

def speed_limit_capped_v_cruise(v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid, enabled=True):
  if enabled is not True or map_speed_limit_valid is not True:
    return v_cruise_ms
  v, lim = _num(v_cruise_ms), _num(map_speed_limit_ms)
  if v is None or lim is None or lim <= 0.0:
    return v_cruise_ms
  return min(v, lim)

class SpeedLimitRaise:
  def __init__(self, confirm_s=2.0, rate_kmh_per_s=2.0, hysteresis_kmh=1.0):
    self.confirm_s = confirm_s
    self.rate_ms_per_s = rate_kmh_per_s / 3.6
    self.hysteresis_ms = hysteresis_kmh / 3.6
    self._candidate = None
    self._stable_s = 0.0
    self._manual_limit = None

  def update(self, dt_s, v_cruise_ms, map_speed_limit_ms, map_speed_limit_valid,
             enabled=True, manual_override=False):
    lim = _num(map_speed_limit_ms)
    if manual_override is True:
      # Driver intent latch: do not raise to this limit again.
      self._manual_limit = lim
      self._candidate = None; self._stable_s = 0.0
      return v_cruise_ms
    if enabled is not True or map_speed_limit_valid is not True:
      self._candidate = None; self._stable_s = 0.0
      if enabled is not True:
        self._manual_limit = None
      return v_cruise_ms
    dt, v = _num(dt_s), _num(v_cruise_ms)
    if dt is None or v is None or lim is None:
      return v_cruise_ms
    if dt <= 0 or lim <= 0 or lim > MAX_LIMIT_MS or v < 0:
      return v_cruise_ms
    dt = min(dt, 1.0)
    if self._manual_limit is not None:
      if abs(lim - self._manual_limit) <= self.hysteresis_ms:
        return v_cruise_ms
      self._manual_limit = None
    if lim <= v:
      self._candidate = None; self._stable_s = 0.0
      return v_cruise_ms
    if self._candidate is None and lim <= v + self.hysteresis_ms:
      return v_cruise_ms
    if self._candidate is None or abs(lim - self._candidate) > self.hysteresis_ms:
      self._candidate = lim; self._stable_s = 0.0
      return v_cruise_ms
    self._stable_s += dt
    if self._stable_s < self.confirm_s:
      return v_cruise_ms
    return min(lim, v + self.rate_ms_per_s * dt)
