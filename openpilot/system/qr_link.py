"""Device-side QR pairing path. App side is built separately, last.

Fail-closed: pairing is disabled unless the caller explicitly enables
it (FalconQrLinkEnabled, default OFF). Tokens are one-time, short-lived,
stored only as a hash, and revoked after a few failed attempts so the
token cannot be brute-forced through repeated redeem calls.
"""
import hashlib
import math
import re
import secrets
import threading
import time
import urllib.parse

TOKEN_TTL_S = 300.0
MAX_TTL_S = 600.0
MAX_FAILED_ATTEMPTS = 5
DEVICE_ID_RE = re.compile(r"[A-Za-z0-9_-]{1,64}")


class QrLink:
  def __init__(self, device_id: str, ttl_s: float = TOKEN_TTL_S, enabled: bool = False):
    if not isinstance(device_id, str) or not DEVICE_ID_RE.fullmatch(device_id):
      raise ValueError("invalid device_id")
    if isinstance(ttl_s, bool) or not isinstance(ttl_s, (int, float)) \
        or not math.isfinite(ttl_s) or not (0 < ttl_s <= MAX_TTL_S):
      raise ValueError("invalid ttl_s")
    self.device_id = device_id
    self.ttl_s = float(ttl_s)
    self.enabled = enabled is True
    self._token_hash: str | None = None
    self._expires_at = 0.0
    self._failed = 0
    self._lock = threading.Lock()

  def set_enabled(self, enabled: bool) -> None:
    with self._lock:
      self.enabled = enabled is True
      if not self.enabled:
        self._revoke_locked()

  def _revoke_locked(self) -> None:
    self._token_hash = None
    self._expires_at = 0.0
    self._failed = 0

  @staticmethod
  def _valid_now(now: float | None) -> float | None:
    now = time.time() if now is None else now
    if isinstance(now, bool) or not isinstance(now, (int, float)) or not math.isfinite(now):
      return None
    return float(now)

  def issue(self, now: float | None = None) -> str | None:
    """Return the pairing URL, or None when pairing is disabled."""
    now = self._valid_now(now)
    if now is None:
      return None
    with self._lock:
      if not self.enabled:
        return None
      token = secrets.token_urlsafe(32)
      self._token_hash = hashlib.sha256(token.encode()).hexdigest()
      self._expires_at = now + self.ttl_s
      self._failed = 0
      device = urllib.parse.quote(self.device_id, safe="")
      return f"falconpilot://pair?device={device}&token={token}"

  def redeem(self, token: str, now: float | None = None) -> bool:
    now = self._valid_now(now)
    if now is None or not isinstance(token, str) or not token:
      return False
    with self._lock:
      if not self.enabled or self._token_hash is None or now > self._expires_at:
        if self._token_hash is not None and now > self._expires_at:
          self._revoke_locked()
        return False
      ok = secrets.compare_digest(hashlib.sha256(token.encode()).hexdigest(), self._token_hash)
      if ok:
        self._revoke_locked()  # one-time use
        return True
      self._failed += 1
      if self._failed >= MAX_FAILED_ATTEMPTS:
        self._revoke_locked()
      return False

  def revoke(self) -> None:
    with self._lock:
      self._revoke_locked()
