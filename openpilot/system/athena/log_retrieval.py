import base64
import hashlib
import os

# FalconPilot item 8: log-only retrieval for a phone.
# Only qlog/rlog are ever served; video files are never included.
# Serving requires Wi-Fi (not cellular / tethering) and returns
# size + SHA-256 so the phone can verify what it received.
ALLOWED_LOG_FILENAMES = {"qlog", "qlog.zst", "rlog", "rlog.zst"}
CHUNK_SIZE = 256 * 1024


def is_log_filename(fn: str) -> bool:
  return os.path.basename(fn) in ALLOWED_LOG_FILENAMES


def wifi_only(network_type_name: str, metered: bool) -> bool:
  return network_type_name == "wifi" and not metered


def _safe_log_path(root: str, fn: str) -> str | None:
  parts = fn.split("/")
  if len(parts) != 2 or not parts[0] or parts[0] in (".", "..") or not is_log_filename(parts[1]):
    return None
  path = os.path.join(root, parts[0], parts[1])
  if os.path.commonpath([os.path.abspath(path), os.path.abspath(root)]) != os.path.abspath(root):
    return None
  return path


def sha256_of_file(path: str) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as f:
    for chunk in iter(lambda: f.read(1024 * 1024), b""):
      h.update(chunk)
  return h.hexdigest()


def list_log_files(root: str) -> list[dict]:
  out = []
  if not os.path.isdir(root):
    return out
  for route in sorted(os.listdir(root)):
    route_dir = os.path.join(root, route)
    if not os.path.isdir(route_dir):
      continue
    try:
      names = os.listdir(route_dir)
    except OSError:
      continue
    if any(name.endswith(".lock") for name in names):
      continue
    for name in sorted(names):
      if name not in ALLOWED_LOG_FILENAMES:
        continue
      path = os.path.join(route_dir, name)
      try:
        out.append({"fn": f"{route}/{name}", "size": os.path.getsize(path), "sha256": sha256_of_file(path)})
      except OSError:
        continue
  return out


def read_log_chunk(root: str, fn: str, offset: int) -> dict | None:
  path = _safe_log_path(root, fn)
  if path is None or offset < 0 or not os.path.isfile(path):
    return None
  size = os.path.getsize(path)
  if offset > size:
    return None
  with open(path, "rb") as f:
    f.seek(offset)
    data = f.read(CHUNK_SIZE)
  return {"fn": fn, "offset": offset, "size": size,
          "chunk_sha256": hashlib.sha256(data).hexdigest(),
          "data": base64.b64encode(data).decode()}
