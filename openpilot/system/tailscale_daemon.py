"""Tailscale connection, always on.

The process is registered always_run and the daemon keeps Tailscale
connected onroad and offroad alike; going onroad never disconnects.
If FalconTailscaleEnabled cannot be read (e.g. the key is missing
from the compiled params registry), the daemon treats it as enabled.
Only an explicit FalconTailscaleEnabled OFF actively runs
`tailscale down` for a connection this daemon brought up. A
connection the user brought up themselves is not torn down here.
No auth keys are handled here; login state lives in /data/tailscale.
"""
import json
import os
import re
import subprocess
import time

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

LOGIN_URL_RE = re.compile(r"https://login\.tailscale\.com/\S+")
# Auth keys / node keys must never reach the log either.
SECRET_RE = re.compile(r"(tskey-[A-Za-z0-9_-]+|nodekey:\s*[^\s,;]+|privkey:\s*[^\s,;]+)")


def should_connect(enabled: bool) -> bool:
  # Always connect unless explicitly disabled. Onroad/offroad state
  # is not consulted: the connection stays up while driving too.
  return enabled is True


def read_enabled(params) -> bool:
  # Unreadable FalconTailscaleEnabled (unknown key in the compiled
  # params registry) counts as enabled, matching the intended
  # always-on behaviour. Only a readable explicit False disables.
  try:
    return params.get_bool("FalconTailscaleEnabled") is not False
  except Exception:
    return True


def redact(text: str) -> str:
  text = LOGIN_URL_RE.sub("[login-url-redacted]", text)
  return SECRET_RE.sub("[secret-redacted]", text)


WE_UPPED_KEY = "FalconTailscaleWeUpped"
# FalconTailscaleWeUpped is not registered in params_keys.h, so the
# compiled params registry may reject it (UnknownKeyName). Persist via
# the param file directly as fallback, same as settings_sync does.
WE_UPPED_FILE = "/data/params/d/" + WE_UPPED_KEY


def load_we_upped(params, path=WE_UPPED_FILE) -> bool:
  try:
    if params.get_bool(WE_UPPED_KEY) is True:
      return True
  except Exception:
    pass
  try:
    with open(path) as f:
      return f.read().strip() in ("1", "true", "True")
  except Exception:
    return False


def store_we_upped(params, value: bool, path=WE_UPPED_FILE) -> None:
  try:
    params.put_bool(WE_UPPED_KEY, bool(value))
  except Exception:
    pass
  try:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w") as f:
      f.write("1" if value else "0")
  except Exception:
    pass


def _tailscale(*args, timeout=60):
  return subprocess.run(["tailscale", *args], capture_output=True, text=True, timeout=timeout)


def _backend_running(state) -> bool | None:
  """Map BackendState to True/False/None.

  Only "Running" is True and only "Stopped" is False. Transitional or
  attention states ("Starting", "NeedsLogin", "NeedsMachineAuth") and
  any unknown/missing/non-string state are None (unknown), so callers
  fail closed instead of running `tailscale up` into them.
  """
  if state == "Running":
    return True
  if state == "Stopped":
    return False
  return None


def should_attempt_up(enabled: bool, running: bool | None) -> bool:
  # Attempt `up` only from an explicitly stopped backend.
  # Running (True) needs nothing; unknown/transitional (None) must not
  # trigger `up`.
  return should_connect(enabled) and running is False


def _is_running() -> bool | None:
  """True/False from `tailscale status`, None when unknown."""
  try:
    out = _tailscale("status", "--json", timeout=15)
    if out.returncode != 0:
      return None
    status = json.loads(out.stdout)
    if not isinstance(status, dict):
      return None
    return _backend_running(status.get("BackendState"))
  except Exception:
    return None


def main() -> None:
  params = Params()
  we_upped = load_we_upped(params)
  while True:
    enabled = read_enabled(params)
    if should_connect(enabled):
      if should_attempt_up(enabled, _is_running()):
        try:
          out = _tailscale("up", "--accept-dns=false", "--accept-routes=false")
          we_upped = out.returncode == 0
          store_we_upped(params, we_upped)
          cloudlog.info(f"falcon tailscale up rc={out.returncode} {redact(out.stdout + out.stderr)[:200]}")
        except Exception as e:
          cloudlog.warning(f"falcon tailscale failed: {type(e).__name__}")
      # Already running without us: leave we_upped False so disabling
      # the Falcon toggle does not tear down the user's own connection.
    elif we_upped:
      # Explicitly disabled: actually disconnect, don't just stop
      # re-running `up` while the tunnel stays reachable. Going
      # onroad never reaches this branch.
      try:
        out = _tailscale("down", timeout=30)
        cloudlog.info(f"falcon tailscale down rc={out.returncode}")
        if out.returncode == 0:
          we_upped = False
          store_we_upped(params, we_upped)
      except Exception as e:
        cloudlog.warning(f"falcon tailscale down failed: {type(e).__name__}")
    time.sleep(60)


if __name__ == "__main__":
  main()
