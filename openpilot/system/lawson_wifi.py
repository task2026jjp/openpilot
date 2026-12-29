import subprocess
import time
import urllib.parse

# FalconPilot Lawson free Wi-Fi (conservative).
# - Default OFF (FalconLawsonWifiEnabled).
# - Offroad only; never connects while onroad/driving, and disconnects
#   if the car goes onroad or the feature is turned off.
# - Any existing Wi-Fi connection (home / tethering) takes priority:
#   if already connected to anything else, do nothing.
# - SSID alone is not trusted (a fake AP can broadcast the same SSID):
#   after connecting, a captive-portal probe must redirect to an
#   allowlisted Lawson/docomo host. A probe that simply succeeds
#   (HTTP 204, as a fake open AP with internet would return), fails,
#   or redirects anywhere else means disconnect. This also means the
#   connection is dropped until the portal identity can be verified;
#   that is intentional.
# - No email registration, no terms agreement, no portal consent
#   is ever sent automatically.
# - No MAC cloning; device default MAC only.
# - Connection is marked metered and OnroadUploads is never changed,
#   so qcamera video is not uploaded (item 1 block also remains).
SSID = "LAWSON_Free_Wi-Fi"
PROFILE = "falcon-lawson"
PORTAL_HOST_ALLOWLIST = ("lawson.co.jp", "docomo.ne.jp", "nttdocomo.co.jp")
MAX_ATTEMPTS_PER_DAY = 5
PROBE_URL = "http://connectivitycheck.gstatic.com/generate_204"


def decide(enabled, is_onroad, already_connected, ssid_visible, attempts_today):
  # Unknown/non-bool state fails closed: only explicit bools connect.
  if enabled is not True:
    return "disabled"
  if is_onroad is not False:
    return "onroad"
  if already_connected is not False:
    return "already_connected"
  if isinstance(attempts_today, bool) or not isinstance(attempts_today, int) \
      or attempts_today < 0 or attempts_today >= MAX_ATTEMPTS_PER_DAY:
    return "attempt_limit"
  if ssid_visible is not True:
    return "not_visible"
  return "connect"


def portal_host_allowed(url):
  if not isinstance(url, str):
    return False
  try:
    parsed = urllib.parse.urlsplit(url)
    host = parsed.hostname
  except ValueError:
    return False
  if parsed.scheme not in ("http", "https") or not host:
    return False
  if parsed.username or parsed.password:
    return False  # userinfo trick: http://lawson.co.jp@evil.example/
  host = host.lower().rstrip(".")
  return any(host == d or host.endswith("." + d) for d in PORTAL_HOST_ALLOWLIST)


def portal_probe_ok(status, final_url):
  """Only an allowlisted portal redirect proves this is Lawson's AP."""
  return status != 204 and portal_host_allowed(final_url)


def _nmcli(*args):
  return subprocess.run(["nmcli", *args], capture_output=True, text=True, timeout=20)


def _active_wifi_ssids():
  """Set of connected Wi-Fi SSIDs, or None when unknown."""
  try:
    out = _nmcli("-t", "-f", "ACTIVE,SSID", "device", "wifi", "list")
    if out.returncode != 0:
      return None
    ssids = set()
    for line in out.stdout.splitlines():
      active, _, ssid = line.partition(":")
      if active == "yes":
        ssids.add(ssid.replace("\\:", ":"))
    return ssids
  except Exception:
    return None


def _ssid_visible():
  try:
    out = _nmcli("-t", "-f", "SSID", "device", "wifi", "list")
    if out.returncode != 0:
      return False
    return SSID in [line.strip().replace("\\:", ":") for line in out.stdout.splitlines()]
  except Exception:
    return False


def _disconnect():
  try:
    _nmcli("connection", "down", PROFILE)
  except Exception:
    pass


def _profile_ssid_ok():
  """Refuse to reuse a pre-existing profile that points elsewhere."""
  try:
    out = _nmcli("-g", "802-11-wireless.ssid", "connection", "show", PROFILE)
  except Exception:
    return False
  if out.returncode != 0:
    return True  # no profile yet: nmcli connect will create ours
  return out.stdout.strip() == SSID


def _connect_and_verify(params, cloudlog):
  if not _profile_ssid_ok():
    cloudlog.warning("falcon lawson wifi: existing profile SSID mismatch, refusing")
    return False
  result = _nmcli("device", "wifi", "connect", SSID, "name", PROFILE)
  if result.returncode != 0:
    cloudlog.warning("falcon lawson wifi: connect failed")
    return False
  _nmcli("connection", "modify", PROFILE, "connection.metered", "yes",
         "connection.autoconnect", "no")
  # Re-check state after connecting: the car may have gone onroad, or
  # the feature may have been turned off, while nmcli was running.
  try:
    still_ok = params.get_bool("FalconLawsonWifiEnabled") and params.get_bool("IsOffroad")
  except Exception:
    still_ok = False
  active = _active_wifi_ssids()
  if not still_ok or active != {SSID}:
    cloudlog.warning("falcon lawson wifi: state changed or unexpected SSID, disconnecting")
    _disconnect()
    return False
  # Verify portal identity; disconnect on any doubt, including a
  # probe error or a plain 204 (fake-AP indistinguishable).
  try:
    import urllib.request
    req = urllib.request.Request(PROBE_URL)
    with urllib.request.urlopen(req, timeout=10) as resp:
      status, final_url = resp.status, resp.geturl()
  except Exception:
    cloudlog.warning("falcon lawson wifi: portal probe failed, disconnecting")
    _disconnect()
    return False
  if not portal_probe_ok(status, final_url):
    cloudlog.warning("falcon lawson wifi: portal host not allowlisted, disconnecting")
    _disconnect()
    return False
  return True


def main():
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  params = Params()
  attempts = 0
  day = time.strftime("%Y-%m-%d")
  we_connected = False
  while True:
    try:
      if time.strftime("%Y-%m-%d") != day:
        day = time.strftime("%Y-%m-%d")
        attempts = 0
      # IsOnroad does not exist as a param; IsOffroad is the real one.
      # Missing/false IsOffroad means "treat as onroad" (fail closed).
      enabled = params.get_bool("FalconLawsonWifiEnabled")
      is_onroad = not params.get_bool("IsOffroad")
      active = _active_wifi_ssids()
      if we_connected and (not enabled or is_onroad or active != {SSID}):
        _disconnect()
        we_connected = False
        active = _active_wifi_ssids()
      already_connected = None if active is None else len(active) > 0
      action = decide(enabled, is_onroad, already_connected, _ssid_visible(), attempts)
      if action == "connect":
        attempts += 1
        cloudlog.warning("falcon lawson wifi: attempting offroad connection (no portal consent)")
        we_connected = _connect_and_verify(params, cloudlog)
    except Exception:
      cloudlog.exception("falcon lawson wifi error")
    time.sleep(60)


if __name__ == "__main__":
  main()
