"""Tailscale connection, always on.

The process is registered always_run and the daemon keeps Tailscale
connected onroad and offroad alike; going onroad never disconnects.
If FalconTailscaleEnabled cannot be read (e.g. the key is missing
from the compiled params registry), the daemon treats it as enabled.
Only an explicit FalconTailscaleEnabled OFF actively runs
`tailscale down` for a connection this daemon brought up. A
connection the user brought up themselves is not torn down here.
No auth keys are handled here; login state lives in /data/tailscale.

The device binaries live outside git at /data/tailscale/{tailscale,
tailscaled} with state/socket in the same directory; nothing else
starts tailscaled after a reboot, and the CLI is not on PATH with
the default socket. This daemon therefore starts tailscaled itself
(when the status socket is unreachable) and always talks to the
/data/tailscale socket. Without that, `tailscale status` fails,
the state reads unknown, and `up` is never attempted.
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


ENABLED_FILE = "/data/params/d/FalconTailscaleEnabled"


def read_enabled(params, path=ENABLED_FILE) -> bool:
  # Always-on unless explicitly turned OFF. The param file is the
  # explicit setting: params_keys.h defaults this key to "0" and
  # the compiled registry may not know it at all, so a bare
  # get_bool() False cannot tell "user turned it off" from
  # "never set". No param file -> enabled; a file containing
  # 0/false -> disabled.
  try:
    with open(path) as f:
      return f.read().strip() not in ("0", "false", "False")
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


TS_DIR = "/data/tailscale"
TS_BIN = TS_DIR + "/tailscale"
TSD_BIN = TS_DIR + "/tailscaled"
TS_STATE = TS_DIR + "/tailscaled.state"
TS_SOCKET = TS_DIR + "/tailscaled.sock"


def _cli_cmd(*args):
  # Device layout first: /data/tailscale/tailscale with its own
  # socket. Fall back to PATH/default socket only when the device
  # binary is absent (e.g. a stock install with system Tailscale).
  if os.path.exists(TS_BIN):
    return [TS_BIN, f"--socket={TS_SOCKET}", *args]
  return ["tailscale", *args]


def _tailscale(*args, timeout=60):
  return subprocess.run(_cli_cmd(*args), capture_output=True, text=True, timeout=timeout)


_tailscaled_child = None


def ensure_tailscaled() -> bool:
  """Start /data/tailscale/tailscaled if our child is not running.

  Returns True when a child is (now) running. Only called when the
  status socket is unreachable, so a tailscaled someone else
  started is left alone. The child is detached from this daemon's
  process group so a manager restart of the daemon does not kill
  the tunnel; the next daemon run sees the socket reachable and
  does not spawn a second one.
  """
  global _tailscaled_child
  if _tailscaled_child is not None and _tailscaled_child.poll() is None:
    return True
  if not os.path.exists(TSD_BIN):
    return False
  try:
    os.makedirs(TS_DIR, exist_ok=True)
    _tailscaled_child = subprocess.Popen(
      ["sudo", "-n", TSD_BIN, f"--state={TS_STATE}",
       f"--socket={TS_SOCKET}", "--port=41641"],
      stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
      start_new_session=True)
    cloudlog.info("falcon tailscale: started tailscaled")
    return True
  except Exception as e:
    cloudlog.warning(f"falcon tailscale: tailscaled start failed: {type(e).__name__}")
    return False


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


def _status() -> tuple[bool | None, bool, str | None]:
  """(running, reachable, BackendState) from `tailscale status`.

  reachable=False means the CLI could not talk to tailscaled at
  all (binary/socket missing, daemon down): the caller starts
  tailscaled instead of waiting forever on an unknown state.
  """
  try:
    out = _tailscale("status", "--json", timeout=15)
    if out.returncode != 0:
      return None, False, None
    status = json.loads(out.stdout)
    if not isinstance(status, dict):
      return None, False, None
    state = status.get("BackendState")
    return _backend_running(state), True, state if isinstance(state, str) else None
  except Exception:
    return None, False, None


def _is_running() -> bool | None:
  return _status()[0]


def main() -> None:
  params = Params()
  we_upped = load_we_upped(params)
  last_state = object()
  while True:
    running = None
    enabled = read_enabled(params)
    if should_connect(enabled):
      running, reachable, state = _status()
      if not reachable:
        # tailscaled is not answering (typical after reboot: the
        # binaries/state are in /data/tailscale and nothing else
        # starts the daemon). Start it, give it a moment, re-read.
        if ensure_tailscaled():
          time.sleep(3)
          running, reachable, state = _status()
      if state != last_state:
        cloudlog.info(f"falcon tailscale state={state} reachable={reachable}")
        last_state = state
      if should_attempt_up(enabled, running):
        try:
          # Pin routing/SSH prefs: plain sshd + GitHub key is the
          # SSH path, so Tailscale SSH (--ssh, check mode) stays
          # off; no exit node / advertised routes come back from
          # persisted prefs.
          out = _tailscale("up", "--accept-dns=false", "--accept-routes=false",
                           "--ssh=false", "--exit-node=",
                           "--advertise-routes=", "--advertise-exit-node=false")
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
    # Poll fast until Running (boot/login recovery), slow after.
    time.sleep(60 if running is True or not should_connect(enabled) else 10)


if __name__ == "__main__":
  main()
