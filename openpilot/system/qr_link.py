import hashlib
import secrets
import time

TOKEN_TTL_S = 300.0


class QrLink:
  """Device-side QR pairing path. App side is built separately, last."""

  def __init__(self, device_id: str, ttl_s: float = TOKEN_TTL_S):
    self.device_id = device_id
    self.ttl_s = ttl_s
    self._token_hash: str | None = None
    self._expires_at = 0.0

  def issue(self, now: float | None = None) -> str:
    now = time.time() if now is None else now
    token = secrets.token_urlsafe(32)
    self._token_hash = hashlib.sha256(token.encode()).hexdigest()
    self._expires_at = now + self.ttl_s
    return f"falconpilot://pair?device={self.device_id}&token={token}"

  def redeem(self, token: str, now: float | None = None) -> bool:
    now = time.time() if now is None else now
    if self._token_hash is None or now > self._expires_at:
      return False
    ok = secrets.compare_digest(hashlib.sha256(token.encode()).hexdigest(), self._token_hash)
    if ok:
      self._token_hash = None  # one-time use
    return ok

  def revoke(self) -> None:
    self._token_hash = None
    self._expires_at = 0.0
