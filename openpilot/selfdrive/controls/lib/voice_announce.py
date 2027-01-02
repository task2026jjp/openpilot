# FalconPilot voice announcements (female voice No.8 selected by boss).
# Each announcement fires once per episode (rising edge) with a
# cooldown, and can be turned off individually. Announcement only;
# this never changes control.
COOLDOWN_S = 30.0
KINDS = ("stop", "turn", "speed_up", "lane_change", "lead")


class VoiceAnnouncer:
  def __init__(self):
    self._active = {k: False for k in KINDS}
    self._last_fired = {k: -1e9 for k in KINDS}

  def update(self, now_s, conditions, enabled):
    """conditions/enabled: dict kind->bool. Return list of kinds to announce."""
    fired = []
    if type(now_s) not in (int, float) or now_s != now_s or not hasattr(conditions, "get") or not hasattr(enabled, "get"):
      return fired
    for kind in KINDS:
      cond = bool(conditions.get(kind, False))
      if cond and not self._active[kind] and enabled.get(kind, False) \
          and now_s - self._last_fired[kind] >= COOLDOWN_S:
        fired.append(kind)
        self._last_fired[kind] = now_s
      self._active[kind] = cond
    return fired
