"""Vehicle API authentication: HMAC-signed, expiring tokens.

Unauthenticated requests are always rejected. The signing secret is
supplied by the caller from secure storage; it is never logged here.
A missing/short secret fails closed on both issue and verify, so an
unprovisioned device cannot be impersonated with a known empty key.
"""
import base64
import binascii
import hashlib
import hmac
import json
import math
import time

MIN_SECRET_BYTES = 32
MAX_TTL_S = 86400.0
MAX_CLOCK_SKEW_S = 60.0


def _valid_secret(secret) -> bool:
  return isinstance(secret, (bytes, bytearray)) and len(secret) >= MIN_SECRET_BYTES


def _valid_now(now) -> float | None:
  now = time.time() if now is None else now
  if isinstance(now, bool) or not isinstance(now, (int, float)) or not math.isfinite(now):
    return None
  return float(now)


def _b64encode(raw: bytes) -> str:
  return base64.urlsafe_b64encode(raw).decode()


def _b64decode_canonical(text: str) -> bytes | None:
  try:
    raw = base64.b64decode(text.encode(), altchars=b"-_", validate=True)
  except (binascii.Error, ValueError):
    return None
  if _b64encode(raw) != text:  # reject non-canonical encodings
    return None
  return raw


def issue_token(secret: bytes, device_id: str, ttl_s: float = 3600.0, now: float | None = None) -> str:
  now = _valid_now(now)
  if not _valid_secret(secret):
    raise ValueError("secret must be at least 32 bytes")
  if not isinstance(device_id, str) or not device_id:
    raise ValueError("invalid device_id")
  if now is None or isinstance(ttl_s, bool) or not isinstance(ttl_s, (int, float)) \
      or not math.isfinite(ttl_s) or not (0 < ttl_s <= MAX_TTL_S):
    raise ValueError("invalid ttl_s/now")
  payload = json.dumps({"device": device_id, "iat": now, "exp": now + ttl_s},
                       separators=(",", ":")).encode()
  sig = hmac.new(bytes(secret), payload, hashlib.sha256).digest()
  return _b64encode(payload) + "." + _b64encode(sig)


def verify_token(secret: bytes, token: str | None, device_id: str, now: float | None = None) -> bool:
  now = _valid_now(now)
  if now is None or not _valid_secret(secret) or not isinstance(device_id, str) or not device_id:
    return False
  if not isinstance(token, str) or token.count(".") != 1:
    return False
  payload_b64, sig_b64 = token.split(".")
  payload = _b64decode_canonical(payload_b64)
  sig = _b64decode_canonical(sig_b64)
  if payload is None or sig is None:
    return False
  expected = hmac.new(bytes(secret), payload, hashlib.sha256).digest()
  if not hmac.compare_digest(sig, expected):
    return False
  try:
    data = json.loads(payload)
  except (ValueError, UnicodeDecodeError):
    return False
  if not isinstance(data, dict) or set(data) != {"device", "iat", "exp"}:
    return False
  iat, exp = data["iat"], data["exp"]
  for value in (iat, exp):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
      return False
  if not isinstance(data["device"], str) or not hmac.compare_digest(data["device"], device_id):
    return False
  return iat <= now + MAX_CLOCK_SKEW_S and exp > now and 0 < exp - iat <= MAX_TTL_S
