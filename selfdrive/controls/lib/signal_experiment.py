"""FalconPilot signal detection experiment mode.

Log-only + notification chime event. This module never controls the
vehicle: it returns a judgment and a chime flag only. No braking,
no acceleration, no steering output exists in this file.

Layered judgment:
  1. JARTIC signal position gate (not OSM): detection is only
     considered near a known signal position, ahead of the vehicle.
  2. Position/size consistency: detection must be ahead, at a
     plausible height/distance, and tracked over time.
  3. Colour: red/yellow/green from the detection input; red wins
     over green when both are reported.
  4. Time series: a colour must persist for N consecutive frames
     before it is confirmed; loss of detection keeps the last
     confirmed state as "unknown" (never green).
  5. Frequency (auxiliary only): LED flicker/banding score may
     raise confidence but can never confirm a colour by itself.
"""
import math

# Gate / confirmation parameters (experiment defaults, unverified on device)
GATE_MAX_DIST_M = 120.0      # consider signals within this distance ahead
GATE_MIN_DIST_M = 3.0
GATE_MAX_BEARING_DEG = 45.0  # ahead cone
CONFIRM_FRAMES = 3           # consecutive frames to confirm a colour
LOST_FRAMES_UNKNOWN = 10     # frames without detection -> unknown
MIN_CONFIDENCE = 0.5
FREQ_AUX_BONUS = 0.1         # max confidence bonus from frequency score

RED = "red"
YELLOW = "yellow"
GREEN = "green"
UNKNOWN = "unknown"
NONE = "none"


def _num(v):
  if isinstance(v, bool):
    return None
  try:
    v = float(v)
  except (TypeError, ValueError, OverflowError):
    return None
  return v if math.isfinite(v) else None


def _haversine_m(lat1, lon1, lat2, lon2):
  r = 6371000.0
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dp = math.radians(lat2 - lat1)
  dl = math.radians(lon2 - lon1)
  a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
  return 2 * r * math.asin(min(1.0, math.sqrt(a)))


def _bearing_deg(lat1, lon1, lat2, lon2):
  p1, p2 = math.radians(lat1), math.radians(lat2)
  dl = math.radians(lon2 - lon1)
  y = math.sin(dl) * math.cos(p2)
  x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
  return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def _angle_diff_deg(a, b):
  d = abs(a - b) % 360.0
  return min(d, 360.0 - d)


class JarticSignalGate:
  """Known signal positions from JARTIC data (lat/lon pairs).

  JARTIC signal data itself is not bundled; the caller supplies
  positions loaded from the JARTIC dataset.
  """

  def __init__(self, positions):
    self.positions = []
    for p in positions or []:
      try:
        lat, lon = float(p[0]), float(p[1])
      except (TypeError, ValueError, IndexError):
        continue
      if math.isfinite(lat) and math.isfinite(lon):
        self.positions.append((lat, lon))

  def nearest_ahead(self, lat, lon, heading_deg):
    """Return (distance_m, bearing_diff_deg) of nearest signal ahead, or None."""
    lat, lon, heading_deg = _num(lat), _num(lon), _num(heading_deg)
    if lat is None or lon is None or heading_deg is None:
      return None
    best = None
    for slat, slon in self.positions:
      dist = _haversine_m(lat, lon, slat, slon)
      if not (GATE_MIN_DIST_M <= dist <= GATE_MAX_DIST_M):
        continue
      diff = _angle_diff_deg(_bearing_deg(lat, lon, slat, slon), heading_deg % 360.0)
      if diff > GATE_MAX_BEARING_DEG:
        continue
      if best is None or dist < best[0]:
        best = (dist, diff)
    return best


class SignalExperiment:
  """Stateful layered judgment. Feed one frame at a time.

  Frame input (dict):
    lat, lon, heading_deg      vehicle position/heading (GPS)
    detection                  None or dict with keys:
        colour                 "red"/"yellow"/"green" (or list for multi)
        confidence             0..1
        distance_m             estimated distance to the signal
        freq_score             optional 0..1 LED flicker/banding score
    t                          monotonic time seconds (for log)

  Output (dict): state, confirmed_colour, chime (bool, True only on
  a newly confirmed red), gate_distance_m, log record. The caller
  may play a notification sound when chime is True and must write
  the log record. There is no vehicle-control output.
  """

  def __init__(self, gate, log_sink=None):
    self.gate = gate
    self.log_sink = log_sink  # callable(dict) or None
    self.confirmed = UNKNOWN
    self._candidate = None
    self._candidate_frames = 0
    self._lost_frames = 0
    self._chimed_for_episode = False

  def _log(self, record):
    if self.log_sink is not None:
      try:
        self.log_sink(record)
      except Exception:
        pass  # logging must never break judgment

  def update(self, frame):
    frame = frame or {}
    gate_hit = self.gate.nearest_ahead(frame.get("lat"), frame.get("lon"),
                                       frame.get("heading_deg"))
    det = frame.get("detection")
    colour = None
    confidence = 0.0
    if gate_hit is not None and isinstance(det, dict):
      raw = det.get("colour")
      colours = raw if isinstance(raw, (list, tuple)) else [raw]
      colours = [c for c in colours if c in (RED, YELLOW, GREEN)]
      # Red wins over green/yellow when several are reported.
      for priority in (RED, YELLOW, GREEN):
        if priority in colours:
          colour = priority
          break
      conf = _num(det.get("confidence"))
      confidence = 0.0 if conf is None else max(0.0, min(1.0, conf))
      freq = _num(det.get("freq_score"))
      if freq is not None and colour is not None:
        # Auxiliary only: can raise confidence, never create a colour.
        confidence = min(1.0, confidence + FREQ_AUX_BONUS * max(0.0, min(1.0, freq)))
      dist = _num(det.get("distance_m"))
      if dist is not None and not (0.0 < dist <= GATE_MAX_DIST_M * 1.5):
        colour = None  # implausible distance: reject detection
      if confidence < MIN_CONFIDENCE:
        colour = None

    if colour is None:
      self._candidate = None
      self._candidate_frames = 0
      self._lost_frames += 1
      if self._lost_frames >= LOST_FRAMES_UNKNOWN:
        # Detection lost: unknown, never green. Episode ends.
        self.confirmed = UNKNOWN
        self._chimed_for_episode = False
    else:
      self._lost_frames = 0
      if colour == self._candidate:
        self._candidate_frames += 1
      else:
        self._candidate = colour
        self._candidate_frames = 1
      if self._candidate_frames >= CONFIRM_FRAMES:
        if colour != self.confirmed:
          self.confirmed = colour
          if colour != RED:
            self._chimed_for_episode = False
    chime = False
    if self.confirmed == RED and not self._chimed_for_episode:
      chime = True
      self._chimed_for_episode = True

    record = {
      "t": frame.get("t"),
      "gate_distance_m": None if gate_hit is None else round(gate_hit[0], 1),
      "detected_colour": colour,
      "confidence": round(confidence, 3),
      "confirmed_colour": self.confirmed,
      "chime": chime,
      "control_output": None,  # experiment mode: never controls the vehicle
    }
    self._log(record)
    return {
      "state": self.confirmed,
      "confirmed_colour": self.confirmed,
      "chime": chime,
      "gate_distance_m": record["gate_distance_m"],
      "log": record,
    }
