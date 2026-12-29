"""Real detector interface and log-only evaluation criteria.

The detectors themselves (signal / stop line / stop sign / pedestrian)
are NOT implemented in this tree. This module defines the interface and
the evaluation gate that must pass before any control connection:
brake-firing-equivalent false red must be 0 in the evaluation set.
The gate never returns pass=True by itself; a human safety judgment
is always still required.
"""
import math
from dataclasses import dataclass

DETECTORS_IMPLEMENTED = False
KINDS = ("traffic_light", "stop_line", "stop_sign", "pedestrian")


@dataclass(frozen=True)
class Detection:
  kind: str
  confidence: float  # 0..1
  distance_m: float  # >= 0, finite

  def __post_init__(self):
    if self.kind not in KINDS:
      raise ValueError(f"unknown detector kind: {self.kind!r}")
    if isinstance(self.confidence, bool) or not isinstance(self.confidence, (int, float)) \
        or not math.isfinite(self.confidence) or not (0.0 <= self.confidence <= 1.0):
      raise ValueError("confidence must be finite 0..1")
    if isinstance(self.distance_m, bool) or not isinstance(self.distance_m, (int, float)) \
        or not math.isfinite(self.distance_m) or self.distance_m < 0:
      raise ValueError("distance_m must be finite and >= 0")


def evaluation_gate(false_red: int, approaches: int) -> dict:
  for value in (false_red, approaches):
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
      return {"pass": False, "reason": "counts must be non-negative ints"}
  if not DETECTORS_IMPLEMENTED:
    return {"pass": False, "reason": "detectors not implemented"}
  if approaches <= 0:
    return {"pass": False, "reason": "no evaluation denominator"}
  if false_red > 0:
    return {"pass": False, "reason": "false red must be 0 before control connection"}
  return {"pass": False, "reason": "criteria met on counts; safety judgment still required"}
