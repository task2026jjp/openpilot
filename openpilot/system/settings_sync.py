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
  "FalconLanePositionEnabled", "FalconVoiceResidentialEnabled",
}
INT_KEYS = {"FalconCurveSpeedOffsetKph": (-10, 0), "FalconTurnSpeedKph": (5, 40), "FalconResidentialSpeedKph": (10, 30)}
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
    elif key == "LanguageSetting" and value in ("ja", "en"):
      if is_onroad:
        rejected[key] = "driving: resend when stopped"
      else:
        accepted[key] = value
    elif key == "OnroadUploads" and isinstance(value, bool):
      if is_onroad:
        rejected[key] = "driving: resend when stopped"
      else:
        accepted[key] = False
    else:
      rejected[key] = "not allowlisted"
  return accepted, rejected


# --- Settings sync daemon: server -> params -> readback -------------------
# App keys mapped to device params. Unmapped keys are rejected (not faked).
APP_KEY_MAP = {
  "curveSpeedOffsetKph": ("FalconCurveSpeedOffsetKph", "int"),
  "speedLimitLink": ("FalconSpeedLimitLinkEnabled", "bool"),
  "trafficLightLog": ("FalconSignalLogEnabled", "bool"),
  "leadChime": ("FalconLeadSoundEnabled", "bool"),
  "lawsonWifi": ("FalconLawsonWifiEnabled", "bool"),
  "voiceStop": ("FalconVoiceStopEnabled", "bool"),
  "voiceTurn": ("FalconVoiceTurnEnabled", "bool"),
  "voiceSpeedUp": ("FalconVoiceSpeedUpEnabled", "bool"),
  "voiceLaneChange": ("FalconVoiceLaneChangeEnabled", "bool"),
  "voiceLead": ("FalconVoiceLeadEnabled", "bool"),
  "voiceResidential": ("FalconVoiceResidentialEnabled", "bool"),
}
FN_BASE = "https://us-central1-falcon-pilot-926e7.cloudfunctions.net/"
TOKEN_PATH = "/data/falcon_pair_token"


def map_desired(desired: dict) -> tuple[dict, dict]:
  """Return (param_values, rejected_app_keys)."""
  values, rejected = {}, {}
  for key, value in desired.items():
    if key in APP_KEY_MAP:
      param, kind = APP_KEY_MAP[key]
      values[param] = value
    elif key == "turnSpeedKph":
      if isinstance(value, int) and not isinstance(value, bool):
        values["FalconTurnSpeedEnabled"] = value > 0
        values["FalconTurnSpeedKph"] = max(5, min(40, value)) if value > 0 else 0
    elif key == "japaneseUi" and isinstance(value, bool):
      values["LanguageSetting"] = "ja" if value else "en"
    elif key == "noVideoUpload":
      values["OnroadUploads"] = False
    elif key == "residentialSpeedKph":
      if isinstance(value, int) and not isinstance(value, bool):
        values["FalconResidential30Enabled"] = value > 0
        values["FalconResidentialSpeedKph"] = max(10, min(30, value)) if value > 0 else 0
    else:
      rejected[key] = "not mapped on device"
  return values, rejected



PARAMS_DIR = "/data/params/d"

def _write_param_file(key, text):
  import os
  os.makedirs(PARAMS_DIR, exist_ok=True)
  tmp = os.path.join(PARAMS_DIR, key + ".tmp")
  with open(tmp, "w") as f:
    f.write(text)
  os.replace(tmp, os.path.join(PARAMS_DIR, key))

def _read_param_file(key):
  import os
  try:
    with open(os.path.join(PARAMS_DIR, key)) as f:
      return f.read().strip()
  except Exception:
    return None

def main():
  import hashlib
  import json
  import os
  import time
  import urllib.request

  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog

  params = Params()
  last_revision = -1
  last_readback_revision = -1
  while True:
    try:
      device_id = params.get("DongleId")
      if isinstance(device_id, bytes):
        device_id = device_id.decode(errors='ignore')
      token = ""
      if os.path.exists(TOKEN_PATH):
        with open(TOKEN_PATH) as f:
          token = f.read().strip()
      if device_id and token:
        token_hash = hashlib.sha256(token.encode()).hexdigest()

        def post(name, payload):
          req = urllib.request.Request(
            FN_BASE + name, data=json.dumps(payload).encode(),
            headers={"Content-Type": "application/json"})
          with urllib.request.urlopen(req, timeout=15) as r:
            return json.loads(r.read())

        data = post("qrDeviceSettingsPoll",
                    {"deviceId": device_id, "tokenHash": token_hash})
        revision = int(data.get("revision", 0))
        desired = data.get("desired") or {}
        apply_now = revision != last_revision
        if True:
          values, rejected = map_desired(desired)
          is_onroad = not params.get_bool("IsOffroad")
          accepted, validate_rejected = validate(values, is_onroad=is_onroad)
          rejected.update(validate_rejected)
          if is_onroad:
            accepted = {k: v for k, v in accepted.items()
                        if k not in ("LanguageSetting", "OnroadUploads")}
          for key, value in (accepted.items() if apply_now else []):
            text = ("1" if value else "0") if isinstance(value, bool) else str(value)
            try:
              if isinstance(value, bool):
                params.put_bool(key, value)
              elif key == "LanguageSetting":
                params.put(key, value)
              else:
                params.put(key, str(int(value)))
            except Exception:
              # Registry may not know Falcon keys yet: write the
              # param file directly so readers can fall back to it.
              try:
                _write_param_file(key, text)
              except Exception:
                cloudlog.exception(f"falcon settings sync put failed {key}")
          # Read back what actually landed; report only mapped app keys.
          readback = {}
          try:
            gc = params.get("GitCommit")
            readback["deviceVersion"] = gc.decode(errors='ignore') if isinstance(gc, bytes) else gc
          except Exception:
            readback["deviceVersion"] = None
          for app_key, value in desired.items():
            if app_key in rejected:
              continue
            if app_key == "japaneseUi":
              readback[app_key] = (params.get("LanguageSetting").decode(errors='ignore') if isinstance(params.get("LanguageSetting"), bytes) else params.get("LanguageSetting")) == "ja"
            elif app_key == "noVideoUpload":
              readback[app_key] = not params.get_bool("OnroadUploads")
            elif app_key in ("turnSpeedKph", "residentialSpeedKph"):
              raw_f = _read_param_file("FalconTurnSpeedKph" if app_key == "turnSpeedKph" else "FalconResidentialSpeedKph")
              try:
                v = int(raw_f) if raw_f is not None else None
                lo, hi = (5, 40) if app_key == "turnSpeedKph" else (10, 30)
                en_f = _read_param_file("FalconTurnSpeedEnabled" if app_key == "turnSpeedKph" else "FalconResidential30Enabled")
                if en_f in ("0", "false", "False"):
                  readback[app_key] = 0
                else:
                  readback[app_key] = v if v is not None and lo <= v <= hi else None
              except ValueError:
                readback[app_key] = None
            else:
              param, kind = APP_KEY_MAP[app_key]
              if kind == "bool":
                try:
                  readback[app_key] = params.get_bool(param)
                except Exception:
                  raw_f = _read_param_file(param)
                  readback[app_key] = (raw_f in ("1", "true", "True")) if raw_f is not None else None
              else:
                try:
                  raw = params.get(param)
                except Exception:
                  raw = _read_param_file(param)
                if isinstance(raw, bytes):
                  raw = raw.decode(errors='ignore')
                try:
                  readback[app_key] = int(raw)
                except (TypeError, ValueError):
                  readback[app_key] = None
          if True:  # always send readback incl deviceVersion
            post("qrDeviceSettingsReadback",
                 {"deviceId": device_id, "tokenHash": token_hash,
                  "revision": revision, "readback": readback})
            last_readback_revision = revision
          cloudlog.info(f"falcon settings sync rev={revision} applied={sorted(accepted)} rejected={sorted(rejected)}")
          # Driving rejections stay unconsumed so they apply once stopped.
          if not any("driving" in str(r) for r in rejected.values()):
            last_revision = revision
    except Exception:
      cloudlog.exception("falcon settings sync failed")
    time.sleep(10)


if __name__ == "__main__":
  main()
