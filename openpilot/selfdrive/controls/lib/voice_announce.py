# FalconPilot voice announcements (female voice No.8 selected by boss).
# Each announcement fires once per episode (rising edge) with a
# cooldown, and can be turned off individually. Announcement only;
# this never changes control.
#
# Fail-closed: a kind missing from `enabled` (or not explicitly True)
# does not announce. An episode that starts while disabled is not
# consumed: enabling mid-episode still announces once.
import math

COOLDOWN_S = 30.0
KINDS = ("stop", "turn", "speed_up", "lane_change", "lead")


class VoiceAnnouncer:
  def __init__(self):
    self._active = {k: False for k in KINDS}
    self._last_fired = {k: -1e9 for k in KINDS}

  def update(self, now_s, conditions, enabled):
    """conditions/enabled: dict kind->bool. Return list of kinds to announce."""
    if isinstance(now_s, bool) or not isinstance(now_s, (int, float)) \
        or not math.isfinite(now_s) \
        or not isinstance(conditions, dict) or not isinstance(enabled, dict):
      return []
    fired = []
    for kind in KINDS:
      cond = conditions.get(kind) is True
      if not cond:
        self._active[kind] = False
        continue
      if enabled.get(kind) is not True:
        continue  # not consumed: may still announce when enabled
      if self._active[kind]:
        continue
      self._active[kind] = True  # consumed even if cooldown blocks it
      if now_s - self._last_fired[kind] >= COOLDOWN_S:
        fired.append(kind)
        self._last_fired[kind] = now_s
    return fired
