"""JARTIC data placement/update verification (device side).

Data source: JARTIC traffic regulation open data (attribution required,
processed data). Placement itself happens at real-device stage; this
module verifies a placed dataset before it is used and never mixes
generations: a dataset is accepted whole or refused whole.

stop.bin records are little-endian int32 pairs (lat*1e7, lon*1e7).
Every record must fall inside Japan's bounding box; one corrupt
record refuses the whole file (same rule as the loader). Symlinks
are refused so a placed link cannot silently point at other data.
"""
import hashlib
import os
import stat
import struct

EXPECTED = {"stop.bin": 8}  # filename -> record size bytes
LAT_RANGE = (20.0, 46.0)
LON_RANGE = (122.0, 154.0)


def _verify_stop_bin(fd: int, size: int) -> tuple[bool, str]:
  os.lseek(fd, 0, os.SEEK_SET)
  remaining = size
  while remaining > 0:
    chunk = os.read(fd, min(1 << 20, remaining))
    if not chunk:
      return False, "short read"
    remaining -= len(chunk)
    for lat_i, lon_i in struct.iter_unpack("<ii", chunk[:len(chunk) // 8 * 8]):
      lat, lon = lat_i / 1e7, lon_i / 1e7
      if not (LAT_RANGE[0] < lat < LAT_RANGE[1] and LON_RANGE[0] < lon < LON_RANGE[1]):
        return False, "record outside Japan bounding box"
  return True, "ok"


def verify_dataset(root: str) -> dict:
  result = {}
  if not isinstance(root, str) or not EXPECTED:
    return {"all_ok": False}
  for name, rec in EXPECTED.items():
    path = os.path.join(root, name)
    try:
      fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
    except OSError:
      result[name] = {"ok": False, "reason": "missing or symlink"}
      continue
    try:
      st = os.fstat(fd)
      if not stat.S_ISREG(st.st_mode):
        result[name] = {"ok": False, "reason": "not a regular file"}
        continue
      size = st.st_size
      if size == 0 or size % rec != 0:
        result[name] = {"ok": False, "reason": "bad size", "size": size}
        continue
      ok, reason = _verify_stop_bin(fd, size)
      if not ok:
        result[name] = {"ok": False, "reason": reason, "size": size}
        continue
      h = hashlib.sha256()
      os.lseek(fd, 0, os.SEEK_SET)
      while True:
        chunk = os.read(fd, 1 << 20)
        if not chunk:
          break
        h.update(chunk)
      result[name] = {"ok": True, "size": size, "records": size // rec, "sha256": h.hexdigest()}
    finally:
      os.close(fd)
  result["all_ok"] = bool(EXPECTED) and all(
    result.get(name, {}).get("ok") is True for name in EXPECTED)
  return result
