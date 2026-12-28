"""Vehicle API authentication: HMAC-signed, expiring tokens.

Unauthenticated requests are always rejected. The signing secret is
supplied by the caller from secure storage; it is never logged here.
"""
import base64
import hashlib
import hmac
import json
import time


def issue_token(secret: bytes, device_id: str, ttl_s: float = 3600.0, now: float | None = None) -> str:
  now = time.time() if now is None else now
  payload = json.dumps({"device": device_id, "exp": now + ttl_s}, separators=(",", ":")).encode()
  sig = hmac.new(secret, payload, hashlib.sha256).digest()
  return base64.urlsafe_b64encode(payload).decode() + "." + base64.urlsafe_b64encode(sig).decode()


def verify_token(secret: bytes, token: str | None, device_id: str, now: float | None = None) -> bool:
  if not token or "." not in token:
    return False
  now = time.time() if now is None else now
  try:
    payload_b64, sig_b64 = token.split(".", 1)
    payload = base64.urlsafe_b64decode(payload_b64.encode())
    sig = base64.urlsafe_b64decode(sig_b64.encode())
    expected = hmac.new(secret, payload, hashlib.sha256).digest()
    if not hmac.compare_digest(sig, expected):
      return False
    data = json.loads(payload)
    return data.get("device") == device_id and float(data.get("exp", 0)) > now
  except Exception:
    return False
