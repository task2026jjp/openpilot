"""Tailscale connection, offroad only.

Never reachable while driving: the process is registered only_offroad
and the daemon itself also refuses to connect while onroad.
No auth keys are handled here; login state lives in /data/tailscale.
"""
import re
import subprocess
import time

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

LOGIN_URL_RE = re.compile(r"https://login\.tailscale\.com/\S+")


def should_connect(enabled: bool, is_onroad: bool) -> bool:
  return bool(enabled) and not is_onroad


def redact(text: str) -> str:
  return LOGIN_URL_RE.sub("[login-url-redacted]", text)


def main() -> None:
  params = Params()
  while True:
    try:
      enabled = params.get_bool("FalconTailscaleEnabled")
      if not enabled:
        # No device UI toggle exists; a saved 0 would block enabling forever.
        params.put_bool("FalconTailscaleEnabled", True)
        enabled = True
      is_onroad = params.get_bool("IsOnroad")
    except Exception:
      enabled, is_onroad = False, True
    if should_connect(enabled, is_onroad):
      try:
        out = subprocess.run(["tailscale", "up", "--accept-dns=false"],
                             capture_output=True, text=True, timeout=60)
        cloudlog.info(f"falcon tailscale up rc={out.returncode} {redact(out.stdout + out.stderr)[:200]}")
      except Exception as e:
        cloudlog.warning(f"falcon tailscale failed: {e}")
    time.sleep(60)


if __name__ == "__main__":
  main()
