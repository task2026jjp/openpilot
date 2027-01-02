"""FalconPilot item 1: video must never leave the device.

Allowlist, not blocklist: the only files any upload/retrieval path may
serve are qlog/rlog (optionally .zst). A renamed or hard-linked video
named "qlog" is refused by content checks (zstd magic for .zst, video
signatures for plain logs) and by refusing hard links (nlink != 1;
a real logger file has exactly one link). Symlinks are never followed.

Callers that stream file contents must use open_verified_log() and
stream from the returned fd, so the path cannot be swapped between
the check and the read (TOCTOU).
"""
import os
import stat

ALLOWED_LOG_BASENAMES = {"qlog", "qlog.zst", "rlog", "rlog.zst"}
VIDEO_FILENAMES = {"qcamera.ts", "fcamera.hevc", "dcamera.hevc", "ecamera.hevc"}
VIDEO_EXTENSIONS = (".ts", ".hevc", ".mp4", ".mov", ".mkv", ".avi", ".webm", ".m4v")
COMPRESSION_SUFFIXES = (".zst", ".bz2", ".gz", ".xz", ".lz4")
MAX_LOG_BYTES = 512 * 1024 * 1024
ZSTD_MAGIC = b"\x28\xb5\x2f\xfd"


def _strip_compression(base: str) -> str:
  changed = True
  while changed:
    changed = False
    for suffix in COMPRESSION_SUFFIXES:
      if base.endswith(suffix) and len(base) > len(suffix):
        base = base[:-len(suffix)]
        changed = True
  return base


def is_video_name(name) -> bool:
  if not isinstance(name, str):
    return True  # unknown name: fail closed
  base = _strip_compression(os.path.basename(name).lower())
  return base in VIDEO_FILENAMES or base.endswith(VIDEO_EXTENSIONS)


def is_allowed_log_name(name) -> bool:
  return isinstance(name, str) and os.path.basename(name) in ALLOWED_LOG_BASENAMES \
    and not is_video_name(name)


def _looks_like_video(head: bytes) -> bool:
  if len(head) >= 188 * 2 + 1 and head[0] == 0x47 and head[188] == 0x47 and head[376] == 0x47:
    return True  # MPEG-TS sync bytes
  if head[4:8] == b"ftyp":
    return True  # MP4/MOV box
  if head[:4] in (b"\x00\x00\x00\x01", b"\x1a\x45\xdf\xa3") or head[:3] == b"\x00\x00\x01":
    return True  # HEVC/H.264 start code, WebM/MKV EBML
  if head[:4] == b"RIFF" and head[8:12] == b"AVI ":
    return True
  return False


def fd_content_ok(fd: int, basename: str, size: int) -> bool:
  if size == 0:
    return True  # empty log: nothing to leak; uploader tags it done
  try:
    head = os.pread(fd, 512, 0)
  except OSError:
    return False
  if not head:
    return False
  if basename.endswith(".zst"):
    return head.startswith(ZSTD_MAGIC)
  return not _looks_like_video(head)


def open_verified_log(key, fn) -> int | None:
  """Open fn iff it is an allowlisted log file; return fd or None.

  key is the upload key / requested name, fn the filesystem path.
  Both basenames must be allowlisted logs.
  """
  if not is_allowed_log_name(key) or not is_allowed_log_name(fn):
    return None
  if os.path.islink(fn):
    return None
  parent = os.path.dirname(fn)
  if parent and os.path.islink(parent):
    return None
  try:
    fd = os.open(fn, os.O_RDONLY | os.O_NOFOLLOW)
  except OSError:
    return None
  try:
    st = os.fstat(fd)
    if not stat.S_ISREG(st.st_mode) or st.st_nlink != 1 or st.st_size > MAX_LOG_BYTES:
      os.close(fd)
      return None
    if not fd_content_ok(fd, os.path.basename(fn), st.st_size):
      os.close(fd)
      return None
  except OSError:
    os.close(fd)
    return None
  return fd


def upload_blocked(key, fn) -> bool:
  fd = open_verified_log(key, fn)
  if fd is None:
    return True
  os.close(fd)
  return False
