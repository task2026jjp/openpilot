"""JARTIC data placement/update verification (device side).

Data source: JARTIC traffic regulation open data (attribution required,
processed data). Placement itself happens at real-device stage; this
module verifies a placed dataset before it is used and never mixes
generations: a dataset is accepted whole or refused whole.
"""
import hashlib
import os

EXPECTED = {"stop.bin": 8}  # filename -> record size bytes


def verify_dataset(root: str) -> dict:
  result = {}
  for name, rec in EXPECTED.items():
    path = os.path.join(root, name)
    if not os.path.isfile(path):
      result[name] = {"ok": False, "reason": "missing"}
      continue
    size = os.path.getsize(path)
    if size == 0 or size % rec != 0:
      result[name] = {"ok": False, "reason": "bad size", "size": size}
      continue
    h = hashlib.sha256()
    with open(path, "rb") as f:
      for chunk in iter(lambda: f.read(1 << 20), b""):
        h.update(chunk)
    result[name] = {"ok": True, "size": size, "records": size // rec, "sha256": h.hexdigest()}
  result["all_ok"] = all(v["ok"] for k, v in result.items() if k != "all_ok")
  return result
