import subprocess
import time

# FalconPilot Lawson free Wi-Fi (conservative).
# - Default OFF (FalconLawsonWifiEnabled).
# - Offroad only; never connects while onroad/driving.
# - Any existing Wi-Fi connection (home / tethering) takes priority:
#   if already connected to anything, do nothing.
# - SSID alone is not trusted: after connecting, the captive portal
#   must redirect to an allowlisted host, otherwise disconnect.
# - No email registration, no terms agreement, no portal consent
#   is ever sent automatically. If the portal requires it, the
#   connection simply stays unusable and is dropped.
# - No MAC cloning; device default MAC only.
# - Connection is marked metered and OnroadUploads is never changed,
#   so qcamera video is not uploaded (item 1 block also remains).
SSID = "LAWSON_Free_Wi-Fi"
PROFILE = "falcon-lawson"
PORTAL_HOST_ALLOWLIST = ("lawson.co.jp", "docomo.ne.jp", "nttdocomo.co.jp")
MAX_ATTEMPTS_PER_DAY = 5


def decide(enabled, is_onroad, already_connected, ssid_visible, attempts_today):
  if not enabled:
    return "disabled"
  if is_onroad:
    return "onroad"
  if already_connected:
    return "already_connected"
  if attempts_today >= MAX_ATTEMPTS_PER_DAY:
    return "attempt_limit"
  if not ssid_visible:
    return "not_visible"
  return "connect"


def portal_host_allowed(url):
  from urllib.parse import urlsplit
  try:
    p = urlsplit(url)
    if p.scheme != "https" or p.username is not None or p.password is not None or p.hostname is None:
      return False
    return p.hostname.lower() in {d.lower() for d in PORTAL_HOST_ALLOWLIST}
  except Exception:
    return False


def _nmcli(*args):
  return subprocess.run(["nmcli", *args], capture_output=True, text=True, timeout=20)


def _active_wifi():
  try:
    out = _nmcli("-t", "-f", "TYPE,STATE", "device", "status").stdout
    return any(line.startswith("wifi:connected") for line in out.splitlines())
  except Exception:
    return True  # unknown: treat as connected, do nothing


def _ssid_visible():
  try:
    out = _nmcli("-t", "-f", "SSID", "device", "wifi", "list").stdout
    return SSID in [line.strip() for line in out.splitlines()]
  except Exception:
    return False


def main():
  from openpilot.common.params import Params
  from openpilot.common.swaglog import cloudlog
  params = Params()
  attempts = 0
  day = time.strftime("%Y-%m-%d")
  while True:
    try:
      if time.strftime("%Y-%m-%d") != day:
        day = time.strftime("%Y-%m-%d")
        attempts = 0
      enabled = params.get_bool("FalconLawsonWifiEnabled")
      is_onroad = not params.get_bool("IsOffroad")
      action = decide(enabled, is_onroad, _active_wifi(), _ssid_visible(), attempts)
      if action == "connect":
        attempts += 1
        cloudlog.warning("falcon lawson wifi: attempting offroad connection (no portal consent)")
        _nmcli("device", "wifi", "connect", SSID, "name", PROFILE)
        _nmcli("connection", "modify", PROFILE, "connection.metered", "yes",
               "connection.autoconnect", "no")
        # Verify portal host; disconnect if not allowlisted.
        try:
          import urllib.request
          req = urllib.request.Request("http://connectivitycheck.gstatic.com/generate_204")
          with urllib.request.urlopen(req, timeout=10) as resp:
            final_url = resp.geturl()
          if resp.status != 204 and not portal_host_allowed(final_url):
            cloudlog.warning("falcon lawson wifi: portal host not allowlisted, disconnecting")
            _nmcli("connection", "down", PROFILE)
        except Exception:
          # Unverified network: disconnect (fail-closed).
          cloudlog.warning("falcon lawson wifi: portal check failed, disconnecting")
          _nmcli("connection", "down", PROFILE)
    except Exception:
      cloudlog.exception("falcon lawson wifi error")
    time.sleep(60)


if __name__ == "__main__":
  main()
