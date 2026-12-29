"""Japan OSM map retention check.

Verifies the offline map directory exists and is non-trivial, and
reports status. Never deletes or overwrites map data; updates are a
separate, explicitly instructed operation.

The device map root is /data/media/0/osm (Paths.mapd_root()); the
previous default /data/osm never exists on device, so the check
always reported "missing". Only regular files count: symlinks are
not followed, so a link farm cannot fake a present map.
"""
import os
import stat

OSM_DIR = os.environ.get("FALCON_OSM_DIR", "/data/media/0/osm")
MIN_FILES = 100


def osm_status(root: str = OSM_DIR) -> dict:
  if not isinstance(root, str) or not os.path.isdir(root) or os.path.islink(root):
    return {"present": False, "files": 0, "bytes": 0, "reason": "directory missing"}
  count = 0
  total_bytes = 0
  for dirpath, dirnames, filenames in os.walk(root, followlinks=False):
    dirnames[:] = [d for d in dirnames if not os.path.islink(os.path.join(dirpath, d))]
    for name in filenames:
      try:
        st = os.lstat(os.path.join(dirpath, name))
      except OSError:
        continue
      if not stat.S_ISREG(st.st_mode):
        continue
      count += 1
      total_bytes += st.st_size
      if count >= MIN_FILES:
        break
    if count >= MIN_FILES:
      break
  present = count >= MIN_FILES and total_bytes > 0
  return {"present": present, "files": count, "bytes": total_bytes,
          "reason": "ok" if present else "too few files: map may be incomplete"}
