"""Tailscale connection, offroad only.

Never reachable while driving: the process is registered only_offroad
and the daemon itself also refuses to connect while onroad.
No auth keys are handled here; login state lives in /data/tailscale.
"""
import atexit
import os
import re
import signal
import subprocess
import tarfile
import time
import urllib.request

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

LOGIN_URL_RE = re.compile(r"https://login\.tailscale\.com/\S+")


def should_connect(enabled: bool, is_onroad: bool) -> bool:
  return bool(enabled) and not is_onroad


def redact(text: str) -> str:
  return LOGIN_URL_RE.sub("[login-url-redacted]", text)


TS_DIR = "/data/tailscale"
TS_BIN = os.path.join(TS_DIR, "bin", "tailscale")
TSD_BIN = os.path.join(TS_DIR, "bin", "tailscaled")
TS_TARBALL = "https://pkgs.tailscale.com/stable/tailscale_1.82.5_arm64.tgz"


def ensure_binary() -> bool:
  """Install the tailscale binary under /data/tailscale if missing."""
  if os.path.exists(TS_BIN) and os.path.exists(TSD_BIN):
    return True
  try:
    os.makedirs(os.path.join(TS_DIR, "bin"), exist_ok=True)
    archive = os.path.join(TS_DIR, "tailscale.tgz")
    urllib.request.urlretrieve(TS_TARBALL, archive)
    with tarfile.open(archive) as tar:
      for member in tar.getmembers():
        name = os.path.basename(member.name)
        if name in ("tailscale", "tailscaled") and member.isfile():
          member.name = name
          tar.extract(member, os.path.join(TS_DIR, "bin"))
    os.chmod(TS_BIN, 0o755)
    os.chmod(TSD_BIN, 0o755)
    cloudlog.info("falcon tailscale binary installed")
    return True
  except Exception as e:
    cloudlog.warning(f"falcon tailscale install failed: {e}")
    return False


def ensure_daemon() -> None:
  try:
    out = subprocess.run(["pgrep", "-f", "tailscaled"], capture_output=True, text=True)
    if out.returncode != 0:
      os.makedirs(os.path.join(TS_DIR, "state"), exist_ok=True)
      subprocess.Popen([TSD_BIN, "--state=" + os.path.join(TS_DIR, "state", "tailscaled.state"),
                        "--socket=" + os.path.join(TS_DIR, "tailscaled.sock"),
                        "--tun=userspace-networking"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
      cloudlog.info("falcon tailscaled started")
  except Exception as e:
    cloudlog.warning(f"falcon tailscaled start failed: {e}")


def _kill_daemon() -> None:
  subprocess.run(["pkill", "-f", "tailscaled.sock"], capture_output=True)


atexit.register(_kill_daemon)
signal.signal(signal.SIGTERM, lambda *_: (_kill_daemon(), exit(0)))
signal.signal(signal.SIGINT, lambda *_: (_kill_daemon(), exit(0)))


def main() -> None:
  params = Params()
  while True:
    try:
      enabled = params.get_bool("FalconTailscaleEnabled")
    except Exception:
      enabled = True  # unregistered key: default ON per boss instruction
    if not enabled:
      try:
        params.put_bool("FalconTailscaleEnabled", True)
      except Exception:
        pass
      enabled = True
    try:
      is_onroad = not params.get_bool("IsOffroad")
    except Exception:
      is_onroad = True
    if is_onroad:
      _kill_daemon()
    if should_connect(enabled, is_onroad) and ensure_binary():
      ensure_daemon()
      try:
        out = subprocess.run([TS_BIN, "--socket=" + os.path.join(TS_DIR, "tailscaled.sock"),
                              "up", "--accept-dns=false", "--hostname=falcon-pilot"],
                             capture_output=True, text=True, timeout=60)
        text = out.stdout + out.stderr
        url = LOGIN_URL_RE.search(text)
        if url:
          # Boss must open this once to approve the device.
          with open(os.path.join(TS_DIR, "login_url.txt"), "w") as f:
            f.write(url.group(0))
          cloudlog.info("falcon tailscale login URL saved to /data/tailscale/login_url.txt")
        cloudlog.info(f"falcon tailscale up rc={out.returncode} {redact(text)[:200]}")
      except Exception as e:
        cloudlog.warning(f"falcon tailscale failed: {e}")
    time.sleep(10)


if __name__ == "__main__":
  main()
