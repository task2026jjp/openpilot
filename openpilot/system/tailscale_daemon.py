"""Tailscale connection, offroad only.

Never reachable while driving: the process is registered only_offroad
and the daemon itself also refuses to connect while onroad. Turning
FalconTailscaleEnabled OFF (or going onroad) actively runs
`tailscale down` for a connection this daemon brought up, instead of
leaving it connected. A connection the user brought up themselves is
not torn down by this daemon.
No auth keys are handled here; login state lives in /data/tailscale.
"""
import json
import re
import subprocess
import time

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

LOGIN_URL_RE = re.compile(r"https://login\.tailscale\.com/\S+")
# Auth keys / node keys must never reach the log either.
SECRET_RE = re.compile(r"(tskey-[A-Za-z0-9_-]+|nodekey:[0-9a-fA-F]+)")


def should_connect(enabled: bool, is_onroad: bool) -> bool:
  # Only explicit bools connect; unknown state fails closed.
  return enabled is True and is_onroad is False


def redact(text: str) -> str:
  text = LOGIN_URL_RE.sub("[login-url-redacted]", text)
  return SECRET_RE.sub("[secret-redacted]", text)


def _tailscale(*args, timeout=60):
  return subprocess.run(["tailscale", *args], capture_output=True, text=True, timeout=timeout)


def _is_running() -> bool | None:
  """True/False from `tailscale status`, None when unknown."""
  try:
    out = _tailscale("status", "--json", timeout=15)
    if out.returncode != 0:
      return None
    return json.loads(out.stdout).get("BackendState") == "Running"
  except Exception:
    return None


def main() -> None:
  params = Params()
  we_upped = False
  while True:
    try:
      enabled = params.get_bool("FalconTailscaleEnabled")
      # IsOnroad does not exist as a param; IsOffroad is the real one.
      # Missing/false IsOffroad means "treat as onroad" (fail closed).
      is_onroad = not params.get_bool("IsOffroad")
    except Exception:
      enabled, is_onroad = False, True
    if should_connect(enabled, is_onroad):
      if _is_running() is not True:
        try:
          out = _tailscale("up", "--accept-dns=false", "--accept-routes=false")
          we_upped = out.returncode == 0
          cloudlog.info(f"falcon tailscale up rc={out.returncode} {redact(out.stdout + out.stderr)[:200]}")
        except Exception as e:
          cloudlog.warning(f"falcon tailscale failed: {type(e).__name__}")
      # Already running without us: leave we_upped False so disabling
      # the Falcon toggle does not tear down the user's own connection.
    elif we_upped:
      # Disabled or onroad: actually disconnect, don't just stop
      # re-running `up` while the tunnel stays reachable.
      try:
        out = _tailscale("down", timeout=30)
        cloudlog.info(f"falcon tailscale down rc={out.returncode}")
        if out.returncode == 0:
          we_upped = False
      except Exception as e:
        cloudlog.warning(f"falcon tailscale down failed: {type(e).__name__}")
    time.sleep(60)


if __name__ == "__main__":
  main()
