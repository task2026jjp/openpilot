import math
import os
import struct
from numbers import Real

def _ok(lat, lon, b):
  def ok(x):
    return isinstance(x, Real) and not isinstance(x, bool) and math.isfinite(x)
  return ok(lat) and ok(lon) and ok(b) and 20.0 < lat < 46.0 and 122.0 < lon < 154.0

# FalconPilot: JARTIC stop-sign data (stop.bin).
# Format: sequence of little-endian int32 pairs (lat*1e7, lon*1e7),
# 8 bytes per point, no entry-direction information.
# Placement on device: /data/jartic/stop.bin
# Missing or corrupt file: loader returns None, no announcement,
# and startup/driving is never blocked.
DEFAULT_PATH = "/data/jartic/stop.bin"
CELL_DEG = 0.002  # ~200 m grid cells
ANNOUNCE_DISTANCE_M = 80.0
MIN_DISTANCE_M = 25.0


class JarticStopData:
  def __init__(self, points):
    self._grid = {}
    for lat, lon in points:
      key = (int(lat / CELL_DEG), int(lon / CELL_DEG))
      self._grid.setdefault(key, []).append((lat, lon))
    self.count = len(points)

  @classmethod
  def load(cls, path=None):
    path = path or os.environ.get("FALCON_JARTIC_STOP_PATH", DEFAULT_PATH)
    try:
      with open(path, "rb") as f:
        raw = f.read()
    except OSError:
      return None
    if len(raw) == 0 or len(raw) % 8 != 0:
      return None
    points = []
    for lat_i, lon_i in struct.iter_unpack("<ii", raw):
      lat, lon = lat_i / 1e7, lon_i / 1e7
      if not (20.0 < lat < 46.0 and 122.0 < lon < 154.0):
        return None  # corrupt data: refuse whole file
      points.append((lat, lon))
    if not points:
      return None
    return cls(points)

  def nearest_ahead_distance_m(self, lat, lon, bearing_deg):
    """Distance to nearest stop point ahead within +-60 deg of heading.

    Entry direction is not in the data, so a stop sign for the
    opposite direction or a side road can also match. That is a
    known limitation; this is announcement only, never braking.
    """
    if not _ok(lat, lon, bearing_deg):
      return None
    if lat == 0.0 and lon == 0.0:
      return None
    best = None
    ci, cj = int(lat / CELL_DEG), int(lon / CELL_DEG)
    cos_lat = math.cos(math.radians(lat))
    for di in (-1, 0, 1):
      for dj in (-1, 0, 1):
        for plat, plon in self._grid.get((ci + di, cj + dj), ()):
          dy = (plat - lat) * 111320.0
          dx = (plon - lon) * 111320.0 * cos_lat
          dist = math.hypot(dx, dy)
          if dist < 1.0 or dist > 200.0:
            continue
          bearing_to = math.degrees(math.atan2(dx, dy)) % 360.0
          diff = abs((bearing_to - bearing_deg + 180.0) % 360.0 - 180.0)
          if diff <= 60.0 and (best is None or dist < best):
            best = dist
    return best

  def should_announce(self, lat, lon, bearing_deg):
    dist = self.nearest_ahead_distance_m(lat, lon, bearing_deg)
    return dist is not None and MIN_DISTANCE_M <= dist <= ANNOUNCE_DISTANCE_M
