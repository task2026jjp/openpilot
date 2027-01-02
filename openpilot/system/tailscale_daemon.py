"""Tailscale connection, always on.

Registered always_run in process_config.py as
PythonProcess("tailscale_daemon", "openpilot.system.tailscale_daemon",
always_run). Boss order: always connected, onroad and offroad alike.
There is no OFF switch anymore: FalconTailscaleEnabled defaults to
"0" in params_keys.h and a materialized param file containing "0"
silently disabled this daemon, so the file is logged but ignored.

Device layout (outside git): /data/tailscale/{tailscale,tailscaled,
tailscaled.state,tailscaled.sock}. Nothing else starts tailscaled
after a reboot, so this daemon starts it. tailscaled runs via
`sudo -n` (TUN device needs root), which makes its LocalAPI socket
root-owned: the CLI must therefore also run via `sudo -n`, or
`status` fails with permission denied, the state reads unknown, and
`up` is never attempted while the node stays offline. If sudo is
unavailable, plain (non-root) and userspace-networking fallbacks
are tried in rotation instead of failing silently forever.

Diagnostics (device-local, no secrets):
- cloudlog lines prefixed "falcon tailscale" (swaglog).
- /data/log/falcon_tailscale_status.txt heartbeat every loop.
- /data/tailscale/tailscaled.log tailscaled stdout/stderr.
- /data/tailscale/login_url.txt if login approval is needed.
The manager never restarts a crashed PythonProcess (start() returns
while proc is not None), so the main loop must never raise.
"""
import json
import os
import re
import shutil
import subprocess
import tarfile
import time
import urllib.request

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

LOGIN_URL_RE = re.compile(r"https://login\.tailscale\.com/\S+")
SECRET_RE = re.compile(r"(tskey-[A-Za-z0-9_-]+|nodekey:\s*[^\s,;]+|privkey:\s*[^\s,;]+)")

TS_DIR = "/data/tailscale"
TS_STATE = TS_DIR + "/tailscaled.state"
TS_SOCKET = TS_DIR + "/tailscaled.sock"
TSD_LOG = TS_DIR + "/tailscaled.log"
LOGIN_URL_FILE = TS_DIR + "/login_url.txt"
STATUS_FILE = "/data/log/falcon_tailscale_status.txt"
ENABLED_FILE = "/data/params/d/FalconTailscaleEnabled"

BIN_DIRS = (TS_DIR, TS_DIR + "/bin", "/usr/local/bin", "/usr/bin",
            "/usr/sbin", "/opt/tailscale", "/home/comma/tailscale")


def redact(text: str) -> str:
  text = LOGIN_URL_RE.sub("[login-url-redacted]", text)
  return SECRET_RE.sub("[secret-redacted]", text)


def find_binary(name: str):
  for d in BIN_DIRS:
    path = os.path.join(d, name)
    if os.path.isfile(path) and os.access(path, os.X_OK):
      return path
  return shutil.which(name)


def _cli_cmd(*args):
  binary = find_binary("tailscale") or "tailscale"
  cmd = [binary]
  if binary.startswith(TS_DIR + "/") or os.path.exists(TS_SOCKET):
    cmd.append(f"--socket={TS_SOCKET}")
  return cmd + list(args)


def _tailscale(*args, timeout=60):
  """Run the CLI via sudo first (root-owned socket), plain fallback.

  Returns the CompletedProcess of the last attempt. Raises only if
  every attempt raised (e.g. binary missing everywhere).
  """
  base = _cli_cmd(*args)
  attempts = [["sudo", "-n"] + base, base]
  last = None
  last_exc = None
  for cmd in attempts:
    try:
      out = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
    except Exception as e:
      last_exc = e
      continue
    last = out
    if out.returncode == 0:
      return out
    # Only fall through to the plain attempt when sudo itself was
    # the problem; a real tailscale error would repeat identically.
    err = (out.stderr or "").lower()
    if not any(s in err for s in ("sudo", "permission", "password", "not allowed")):
      return out
  if last is not None:
    return last
  raise last_exc


# Start modes tried in rotation when tailscaled keeps dying:
# (use_sudo, extra_args). TUN first (normal routing), then plain,
# then userspace networking (inbound TCP still forwards to
# localhost, so SSH to the tailnet IP reaches sshd).
_START_MODES = (
  (True, ()),
  (False, ()),
  (True, ("--tun=userspace-networking",
          "--socks5-server=localhost:1055",
          "--outbound-http-proxy-listen=localhost:1056")),
  (False, ("--tun=userspace-networking",
           "--socks5-server=localhost:1055",
           "--outbound-http-proxy-listen=localhost:1056")),
)
_tailscaled_child = None
_start_mode_idx = 0
_last_child_rc = None



def _download_binaries() -> bool:
  """Install static arm64 binaries if /data/tailscale was wiped."""
  try:
    os.makedirs(TS_DIR, exist_ok=True)
    url = "https://pkgs.tailscale.com/stable/tailscale_1.86.2_arm64.tgz"
    tmp = "/tmp/tailscale.tgz"
    urllib.request.urlretrieve(url, tmp)
    with tarfile.open(tmp) as tf:
      for m in tf.getmembers():
        base = os.path.basename(m.name)
        if base in ("tailscale", "tailscaled") and m.isfile():
          src = tf.extractfile(m)
          dst = os.path.join(TS_DIR, base)
          with open(dst, "wb") as f:
            f.write(src.read())
          os.chmod(dst, 0o755)
    cloudlog.warning("falcon tailscale: downloaded static binaries to " + TS_DIR)
    return find_binary("tailscaled") is not None
  except Exception as e:
    cloudlog.warning(f"falcon tailscale: binary download failed: {type(e).__name__}: {redact(str(e))[:200]}")
    return False


def ensure_tailscaled() -> bool:
  global _tailscaled_child, _start_mode_idx, _last_child_rc
  if _tailscaled_child is not None:
    rc = _tailscaled_child.poll()
    if rc is None:
      return True
    _last_child_rc = rc
    cloudlog.warning(f"falcon tailscale: tailscaled exited rc={rc} "
                     f"mode={_start_mode_idx} log={TSD_LOG}")
    _tailscaled_child = None
    _start_mode_idx = (_start_mode_idx + 1) % len(_START_MODES)
  tsd_bin = find_binary("tailscaled")
  if tsd_bin is None and _download_binaries():
    tsd_bin = find_binary("tailscaled")
  if tsd_bin is None:
    cloudlog.warning("falcon tailscale: tailscaled binary not found in "
                     + ", ".join(BIN_DIRS) + " or PATH")
    return False
  use_sudo, extra = _START_MODES[_start_mode_idx]
  cmd = (["sudo", "-n"] if use_sudo else []) + [
    tsd_bin, f"--state={TS_STATE}", f"--socket={TS_SOCKET}",
    "--port=41641", *extra]
  try:
    try:
      os.makedirs(TS_DIR, exist_ok=True)
      logf = open(TSD_LOG, "ab")
    except Exception:
      # /data/tailscale may be root-owned from manual sudo setup;
      # never let log permission stop tailscaled itself.
      try:
        logf = open("/data/log/falcon_tailscaled.log", "ab")
      except Exception:
        logf = subprocess.DEVNULL
    _tailscaled_child = subprocess.Popen(
      cmd, stdout=logf, stderr=logf, start_new_session=True)
    cloudlog.info(f"falcon tailscale: started tailscaled mode={_start_mode_idx} "
                  f"sudo={use_sudo} extra={extra} bin={tsd_bin}")
    return True
  except Exception as e:
    cloudlog.warning(f"falcon tailscale: tailscaled start failed: "
                     f"{type(e).__name__}: {redact(str(e))[:200]}")
    _start_mode_idx = (_start_mode_idx + 1) % len(_START_MODES)
    return False


def _backend_running(state):
  if state == "Running":
    return True
  if state == "Stopped":
    return False
  return None


def should_attempt_up(running) -> bool:
  # Always-on: attempt up whenever not confirmed Running.
  return running is not True


def _status():
  """(running, reachable, BackendState, error) from status --json."""
  try:
    out = _tailscale("status", "--json", timeout=15)
    if out.returncode != 0:
      err = redact((out.stdout + out.stderr).strip())[:200]
      return None, False, None, f"rc={out.returncode} {err}"
    status = json.loads(out.stdout)
    if not isinstance(status, dict):
      return None, False, None, "status not a dict"
    state = status.get("BackendState")
    return (_backend_running(state), True,
            state if isinstance(state, str) else None, "")
  except Exception as e:
    return None, False, None, f"{type(e).__name__}: {redact(str(e))[:200]}"


def _write_status(state, reachable, err, extra=""):
  try:
    os.makedirs(os.path.dirname(STATUS_FILE), exist_ok=True)
    with open(STATUS_FILE, "w") as f:
      f.write(f"time={time.strftime('%Y-%m-%d %H:%M:%S')} state={state} "
              f"reachable={reachable} child_rc={_last_child_rc} "
              f"mode={_start_mode_idx} err={err} {extra}\n")
  except Exception:
    pass


def _save_login_url(text):
  m = LOGIN_URL_RE.search(text or "")
  if not m:
    return False
  try:
    os.makedirs(TS_DIR, exist_ok=True)
    with open(LOGIN_URL_FILE, "w") as f:
      f.write(m.group(0) + "\n")
    cloudlog.warning(f"falcon tailscale: login approval needed, "
                     f"URL saved to {LOGIN_URL_FILE}")
    return True
  except Exception:
    return False


def _loop_once(params, last):
  # Always-on: log an explicit OFF file but do not obey it.
  try:
    with open(ENABLED_FILE) as f:
      val = f.read().strip()
    if val in ("0", "false", "False") and last.get("off_logged") != val:
      cloudlog.warning("falcon tailscale: FalconTailscaleEnabled=OFF "
                       "file present, ignored (always-on)")
      last["off_logged"] = val
  except Exception:
    pass

  running, reachable, state, err = _status()
  if not reachable:
    if ensure_tailscaled():
      # Give tailscaled time to create the socket and connect.
      for _ in range(8):
        time.sleep(1)
        running, reachable, state, err = _status()
        if reachable:
          break
    if not reachable:
      key = ("unreachable", err, _last_child_rc)
      if last.get("key") != key:
        cloudlog.warning(f"falcon tailscale: status unreachable err={err} "
                         f"child_rc={_last_child_rc} cli={_cli_cmd()}")
        last["key"] = key
      _write_status(state, reachable, err)
      return running

  if state != last.get("state"):
    cloudlog.info(f"falcon tailscale state={state} reachable={reachable}")
    last["state"] = state

  if should_attempt_up(running):
    try:
      out = _tailscale("up", "--accept-dns=false", "--accept-routes=false",
                       "--ssh=false", "--exit-node=",
                       "--advertise-routes=", "--advertise-exit-node=false",
                       timeout=30)
      _save_login_url(out.stdout + out.stderr)
      log = cloudlog.info if out.returncode == 0 else cloudlog.warning
      log(f"falcon tailscale up rc={out.returncode} state={state} "
          f"{redact(out.stdout + out.stderr)[:200]}")
      running, reachable, state, err = _status()
    except Exception as e:
      cloudlog.warning(f"falcon tailscale up failed: "
                       f"{type(e).__name__}: {redact(str(e))[:200]}")
  _write_status(state, reachable, err)
  return running


def main() -> None:
  cloudlog.info("falcon tailscale daemon start (always-on)")
  params = Params()
  last = {}
  while True:
    running = None
    try:
      running = _loop_once(params, last)
    except Exception:
      # Manager never restarts a dead PythonProcess; never die.
      cloudlog.exception("falcon tailscale loop crash (continuing)")
    time.sleep(60 if running is True else 10)


if __name__ == "__main__":
  main()
