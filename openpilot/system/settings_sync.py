"""Device-side settings sync path (app -> device). App itself is built last.

Only allowlisted Falcon keys are accepted. General settings are not
applied while driving; they are rejected so the app can resend when stopped.
Signal braking can never be turned ON through this path.
"""

BOOL_KEYS = {
  "FalconResidential30Enabled", "FalconSpeedLimitLinkEnabled", "FalconTurnSpeedEnabled",
  "FalconNarrowRoadEnabled", "FalconStopSignEnabled", "FalconDetectionWarnEnabled",
  "FalconLawsonWifiEnabled", "FalconVoiceStopEnabled", "FalconVoiceTurnEnabled",
  "FalconVoiceSpeedUpEnabled", "FalconVoiceLaneChangeEnabled", "FalconVoiceLeadEnabled",
  "FalconVoiceRedLightEnabled", "FalconStopChimeEnabled", "FalconSettingSoundEnabled",
  "FalconLeadSoundEnabled", "FalconSignalLogEnabled", "FalconQrLinkEnabled",
  "FalconLanePositionEnabled", "FalconTailscaleEnabled",
}
INT_KEYS = {"FalconCurveSpeedOffsetKph": (-10, 0)}
NEVER_ON = {"FalconTrafficLightStopEnabled"}


def validate(desired: dict, is_onroad: bool) -> tuple[dict, dict]:
  """Return (accepted, rejected_with_reason)."""
  accepted, rejected = {}, {}
  for key, value in desired.items():
    if key in NEVER_ON:
      if value:
        rejected[key] = "signal braking cannot be turned ON"
      else:
        accepted[key] = False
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
