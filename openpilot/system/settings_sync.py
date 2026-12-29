"""Device-side settings sync path (app -> device). App itself is built last.

Only allowlisted Falcon keys are accepted. General settings are not
applied while driving; they are rejected so the app can resend when stopped.
Signal braking can never be turned ON through this path.

Conflict handling: every apply carries a strictly increasing sequence
number. A stale/replayed request (seq <= last applied seq) is rejected
whole, so an old app state can never overwrite a newer one. The driving
state is re-checked inside the lock immediately before writing, and
every written value is read back; success is only reported for values
whose read-back matches.
"""
import threading

BOOL_KEYS = {
  "FalconResidential30Enabled", "FalconSpeedLimitLinkEnabled", "FalconTurnSpeedEnabled",
  "FalconNarrowRoadEnabled", "FalconStopSignEnabled", "FalconDetectionWarnEnabled",
  "FalconLawsonWifiEnabled", "FalconVoiceStopEnabled", "FalconVoiceTurnEnabled",
  "FalconVoiceSpeedUpEnabled", "FalconVoiceLaneChangeEnabled", "FalconVoiceLeadEnabled",
  "FalconVoiceRedLightEnabled", "FalconStopChimeEnabled", "FalconSettingSoundEnabled",
  "FalconLeadSoundEnabled", "FalconSignalLogEnabled", "FalconQrLinkEnabled",
  "FalconLanePositionEnabled", "FalconTailscaleEnabled", "FalconLogPhoneEnabled",
  "FalconHillHoldEnabled", "FalconVoiceResidentialEnabled",
}
INT_KEYS = {"FalconCurveSpeedOffsetKph": (-10, 0)}
NEVER_ON = {"FalconTrafficLightStopEnabled"}
MAX_KEYS_PER_REQUEST = 64
SEQ_KEY = "FalconSettingsSyncSeq"


def validate(desired: dict, is_onroad: bool) -> tuple[dict, dict]:
  """Return (accepted, rejected_with_reason)."""
  if not isinstance(desired, dict):
    return {}, {"_": "not a dict"}
  if len(desired) > MAX_KEYS_PER_REQUEST:
    return {}, {"_": "too many keys"}
  if not isinstance(is_onroad, bool):
    is_onroad = True  # unknown driving state: reject
  accepted, rejected = {}, {}
  for key, value in desired.items():
    if not isinstance(key, str):
      rejected[str(key)] = "key not a string"
      continue
    if key in NEVER_ON:
      if value is not False:
        rejected[key] = "signal braking cannot be turned ON"
      else:
        accepted[key] = False  # turning it OFF is always allowed
      continue
    if key in BOOL_KEYS:
      if not isinstance(value, bool):
        rejected[key] = "not a bool"
      elif is_onroad:
        rejected[key] = "driving: resend when stopped"
      else:
        accepted[key] = value
    elif key in INT_KEYS:
      lo, hi = INT_KEYS[key]
      if not isinstance(value, int) or isinstance(value, bool) or not (lo <= value <= hi):
        rejected[key] = f"out of range {lo}..{hi}"
      elif is_onroad:
        rejected[key] = "driving: resend when stopped"
      else:
        accepted[key] = value
    else:
      rejected[key] = "not allowlisted"
  return accepted, rejected


class SettingsSync:
  """Serialized, sequence-checked apply against a Params-like object.

  params must provide get_bool/put_bool/get/put. is_onroad_fn must
  return True/False; anything else (or an exception) is treated as
  driving. The last applied seq is persisted in params when possible
  so a replay after a process restart is still rejected.
  """

  def __init__(self, params, is_onroad_fn):
    self._params = params
    self._is_onroad_fn = is_onroad_fn
    self._lock = threading.Lock()
    self._last_seq = self._read_persisted_seq()

  def _read_persisted_seq(self) -> int:
    try:
      value = self._params.get(SEQ_KEY)
      if isinstance(value, int) and not isinstance(value, bool) and value >= 0:
        return value
    except Exception:
      pass
    return 0

  def _is_onroad(self) -> bool:
    try:
      value = self._is_onroad_fn()
    except Exception:
      return True
    return value is not False  # only an explicit False means stopped

  def apply(self, desired: dict, seq: int) -> dict:
    """Return {"applied": {...}, "rejected": {...}, "seq": last_seq}."""
    if not isinstance(seq, int) or isinstance(seq, bool) or seq <= 0:
      return {"applied": {}, "rejected": {"_": "seq must be a positive int"}, "seq": self._last_seq}
    with self._lock:
      # Re-read the persisted seq: another process may have applied a
      # newer request since this object was created.
      self._last_seq = max(self._last_seq, self._read_persisted_seq())
      if seq <= self._last_seq:
        return {"applied": {}, "rejected": {"_": f"stale seq {seq} <= {self._last_seq}"}, "seq": self._last_seq}
      accepted, rejected = validate(desired, self._is_onroad())
      applied = {}
      for key, value in accepted.items():
        # Re-check driving state before each write: if the car starts
        # moving mid-apply, remaining general settings are not written.
        if key not in NEVER_ON and self._is_onroad():
          rejected[key] = "driving: resend when stopped"
          continue
        try:
          if isinstance(value, bool):
            self._params.put_bool(key, value, block=True)
            readback = self._params.get_bool(key)
          else:
            self._params.put(key, value, block=True)
            readback = self._params.get(key)
        except Exception as e:
          rejected[key] = f"write failed: {type(e).__name__}"
          continue
        if readback != value or isinstance(readback, bool) != isinstance(value, bool):
          rejected[key] = "read-back mismatch"
          continue
        applied[key] = value
      # Advance the seq only when nothing was rejected, so the app can
      # retry a partially applied request with the same seq.
      if applied and not rejected:
        self._last_seq = seq
        try:
          self._params.put(SEQ_KEY, seq, block=True)
        except Exception:
          pass  # in-memory seq still guards this process
      return {"applied": applied, "rejected": rejected, "seq": self._last_seq}
