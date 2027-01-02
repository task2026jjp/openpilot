"""Real detector interface and log-only evaluation criteria.

The detectors themselves (signal / stop line / stop sign / pedestrian)
are NOT implemented in this tree. This module defines the interface and
the evaluation gate that must pass before any control connection:
brake-firing-equivalent false red must be 0 in the evaluation set.
"""

DETECTORS_IMPLEMENTED = False


def evaluation_gate(false_red: int, approaches: int) -> dict:
  if type(false_red) is not int or type(approaches) is not int:
    return {"pass": False, "reason": "invalid evaluation count type"}
  if approaches <= 0:
    return {"pass": False, "reason": "no evaluation denominator"}
  if false_red < 0:
    return {"pass": False, "reason": "invalid false red count"}
  if false_red > 0:
    return {"pass": False, "reason": "false red must be 0 before control connection"}
  return {"pass": False, "reason": "criteria met on counts; safety judgment still required"}
