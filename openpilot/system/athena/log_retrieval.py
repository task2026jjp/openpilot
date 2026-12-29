import base64
import hashlib
import os
import stat

# FalconPilot item 8: log-only retrieval for a phone.
# Only qlog/rlog are ever served; video files are never included.
# Serving requires Wi-Fi (not cellular / tethering) and returns
# size + SHA-256 so the phone can verify what it received.
#
# Symlinks are never followed: a route directory or a file named
# "qlog" that is a symlink (e.g. to fcamera.hevc or outside the log
# root) is refused. Files are opened with O_NOFOLLOW and the size /
# hash / chunk all come from that one file descriptor, so a path
# swapped between listing and reading cannot change what is served.
ALLOWED_LOG_FILENAMES = {"qlog", "qlog.zst", "rlog", "rlog.zst"}
CHUNK_SIZE = 256 * 1024


def is_log_filename(fn) -> bool:
  return isinstance(fn, str) and os.path.basename(fn) in ALLOWED_LOG_FILENAMES \
    and "\\" not in fn


def wifi_only(network_type_name, metered) -> bool:
  return network_type_name == "wifi" and metered is False


def _open_log_file(root: str, route: str, name: str) -> int | None:
  """Open root/route/name without following any symlink. fd or None."""
  if not isinstance(root, str) or not route or route in (".", "..") \
      or "/" in route or "\\" in route or "\x00" in route \
      or name not in ALLOWED_LOG_FILENAMES:
    return None
  try:
    root_fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
  except OSError:
    return None
  try:
    route_fd = os.open(route, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=root_fd)
  except OSError:
    os.close(root_fd)
    return None
  try:
    fd = os.open(name, os.O_RDONLY | os.O_NOFOLLOW, dir_fd=route_fd)
  except OSError:
    fd = None
  os.close(route_fd)
  os.close(root_fd)
  if fd is None:
    return None
  try:
    if not stat.S_ISREG(os.fstat(fd).st_mode):
      os.close(fd)
      return None
  except OSError:
    os.close(fd)
    return None
  return fd


def _hash_fd(fd: int) -> str:
  h = hashlib.sha256()
  os.lseek(fd, 0, os.SEEK_SET)
  while True:
    chunk = os.read(fd, 1024 * 1024)
    if not chunk:
      break
    h.update(chunk)
  return h.hexdigest()


def sha256_of_file(path: str) -> str:
  fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
  try:
    return _hash_fd(fd)
  finally:
    os.close(fd)


def list_log_files(root: str) -> list[dict]:
  out = []
  if not isinstance(root, str):
    return out
  try:
    root_fd = os.open(root, os.O_RDONLY | os.O_DIRECTORY)
  except OSError:
    return out
  try:
    routes = sorted(os.listdir(root_fd))
  except OSError:
    os.close(root_fd)
    return out
  for route in routes:
    try:
      route_fd = os.open(route, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=root_fd)
    except OSError:
      continue  # not a directory, or a symlink: never follow
    try:
      names = os.listdir(route_fd)
    except OSError:
      os.close(route_fd)
      continue
    if any(name.endswith(".lock") for name in names):
      os.close(route_fd)
      continue
    for name in sorted(names):
      if name not in ALLOWED_LOG_FILENAMES:
        continue
      fd = _open_log_file(root, route, name)
      if fd is None:
        continue
      try:
        out.append({"fn": f"{route}/{name}", "size": os.fstat(fd).st_size,
                    "sha256": _hash_fd(fd)})
      except OSError:
        continue
      finally:
        os.close(fd)
    os.close(route_fd)
  os.close(root_fd)
  return out


def read_log_chunk(root: str, fn: str, offset: int) -> dict | None:
  if not isinstance(fn, str) or isinstance(offset, bool) or not isinstance(offset, int) or offset < 0:
    return None
  parts = fn.split("/")
  if len(parts) != 2:
    return None
  fd = _open_log_file(root, parts[0], parts[1])
  if fd is None:
    return None
  try:
    size = os.fstat(fd).st_size
    if offset > size:
      return None
    data = os.pread(fd, CHUNK_SIZE, offset)
  except OSError:
    return None
  finally:
    os.close(fd)
  return {"fn": fn, "offset": offset, "size": size,
          "chunk_sha256": hashlib.sha256(data).hexdigest(),
          "data": base64.b64encode(data).decode()}
