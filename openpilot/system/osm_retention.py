"""Japan OSM map retention check.

Verifies the offline map directory exists and is non-trivial, and
reports status. Never deletes or overwrites map data; updates are a
separate, explicitly instructed operation.
"""
import os

OSM_DIR = os.environ.get("FALCON_OSM_DIR", "/data/osm")
MIN_FILES = 100


def osm_status(root: str = OSM_DIR) -> dict:
  if not os.path.isdir(root):
    return {"present": False, "files": 0, "reason": "directory missing"}
  count = 0
  for _dirpath, _dirnames, filenames in os.walk(root):
    count += len(filenames)
    if count >= MIN_FILES:
      break
  return {"present": count >= MIN_FILES, "files": count,
          "reason": "ok" if count >= MIN_FILES else "too few files: map may be incomplete"}
