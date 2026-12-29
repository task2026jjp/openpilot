"""Counterexample tests for FalconPilot longitudinal control modules.

Each test encodes a failure mode from the Ergo review
(~/workspace/falcon-v6-push/ergo-2026-12-29/*.json) or the known
residual defects: fail-open on invalid input, NaN pass-through,
non-strict booleans, latch release on dropout/setting flip, cap
discontinuity, map-only braking, signal braking ON, and timeout
release of a stop hold.

Run: PYTHONPATH=. python3 -m pytest \
  openpilot/selfdrive/controls/lib/tests/test_falcon_control.py
(or plain unittest). Desk tests only: no device/driving verification.
"""
import ast
import math
import unittest
from pathlib import Path
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, clamp_curve_offset_kph
from openpilot.selfdrive.controls.lib.detection_warn import detection_warning
from openpilot.selfdrive.controls.lib.hill_hold import estimate_grade, hill_hold
from openpilot.selfdrive.controls.lib.lane_position import lane_position_warning, recommended_offset
from openpilot.selfdrive.controls.lib.narrow_road import narrow_road_assessment
from openpilot.selfdrive.controls.lib.residential_speed import residential_capped_v_cruise
from openpilot.selfdrive.controls.lib.signal_stop import SignalStopHold, signal_braking_allowed
from openpilot.selfdrive.controls.lib.speed_limit_link import speed_limit_capped_v_cruise
from openpilot.selfdrive.controls.lib.stop_sign import stop_sign_assessment
from openpilot.selfdrive.controls.lib.turn_speed import TurnSpeedCap, turn_capped_v_cruise

NAN, INF = float('nan'), float('inf')
KPH = 1000.0 / 3600.0
GARBAGE = [NAN, INF, -INF, None, 'x', True, 10**400]


def model(ts, vs, yaws):
  return SimpleNamespace(position=SimpleNamespace(t=ts),
                         velocity=SimpleNamespace(x=vs),
                         orientationRate=SimpleNamespace(z=yaws))


CURVE = model([0.0, 2.0, 4.0], [15.0, 15.0, 15.0], [0.0, 0.3, 0.3])   # lat 4.5 at t=2
STRAIGHT = model([0.0, 2.0, 4.0], [15.0, 15.0, 15.0], [0.0, 0.0, 0.0])


class TestCurveSpeed(unittest.TestCase):
  def test_offset_clamp(self):
    self.assertEqual(clamp_curve_offset_kph(-5), -5.0)
    self.assertEqual(clamp_curve_offset_kph(b'-7'), -7.0)      # Params bytes
    self.assertEqual(clamp_curve_offset_kph('-3'), -3.0)
    self.assertEqual(clamp_curve_offset_kph(-99), -10.0)
    self.assertEqual(clamp_curve_offset_kph(0), 0.0)
    # Abnormal positive must not silently disable the correction.
    for bad in (5, 0.1, NAN, INF, None, True, b'\xff', 'x'):
      self.assertEqual(clamp_curve_offset_kph(bad), -5.0, bad)

  def test_none_model_no_crash_no_offset(self):
    cs = CurveSpeed(0.05)
    self.assertEqual(cs.update(None, 0.0, offset_kph=-5), 0.0)
    self.assertIsNone(cs.v_target_cap)
    for bad in GARBAGE:
      self.assertTrue(math.isfinite(cs.update(bad, bad, offset_kph=-5)))

  def test_curve_cap_and_latch_across_dropout(self):
    cs = CurveSpeed(0.05)
    for _ in range(40):
      offset = cs.update(CURVE, 0.0, offset_kph=-5)
    self.assertLess(offset, 0.0)
    cap = cs.v_target_cap
    self.assertAlmostEqual(cap, 15.0 - 5 * KPH)
    # One-frame (and several-frame) model dropout: cap must not release.
    for _ in range(10):
      cs.update(None, NAN, offset_kph=-5)
      self.assertEqual(cs.v_target_cap, cap)
    # Straight road: cap holds briefly, then releases (no permanent cap).
    for _ in range(30):
      cs.update(STRAIGHT, 0.0, offset_kph=-5)
    self.assertIsNone(cs.v_target_cap)

  def test_cap_only_moves_down_while_latched(self):
    cs = CurveSpeed(0.05)
    cs.update(CURVE, 0.0, offset_kph=-10)
    low = cs.v_target_cap
    cs.update(model([0.0, 2.0], [20.0, 20.0], [0.0, 0.3]), 0.0, offset_kph=-5)
    self.assertEqual(cs.v_target_cap, low)

  def test_invalid_points_and_length_mismatch(self):
    cs = CurveSpeed(0.05)
    cs.update(CURVE, 0.0, offset_kph=-5)
    cap = cs.v_target_cap
    # All points invalid / truncated arrays: keep latched cap.
    cs.update(model([NAN], [NAN], [NAN]), NAN, offset_kph=-5)
    self.assertEqual(cs.v_target_cap, cap)
    cs.update(model([0.0, 2.0, 4.0], [15.0], [0.0]), 0.0, offset_kph=-5)
    self.assertEqual(cs.v_target_cap, cap)
    # Negative t / negative v / huge yaw are not curve evidence.
    cs2 = CurveSpeed(0.05)
    self.assertEqual(cs2.update(model([-1.0], [15.0], [0.3]), 0.0, offset_kph=-5), 0.0)
    self.assertIsNone(cs2.v_target_cap)

  def test_stock_offset_strict_bool(self):
    cs = CurveSpeed(0.05)
    for _ in range(40):
      offset = cs.update(CURVE, 0.0, offset_kph=0, stock_offset_enabled=1)
    self.assertEqual(offset, 0.0)  # 1 is not True: stock offset off, no cap at offset 0
    self.assertIsNone(cs.v_target_cap)


class TestTurnSpeed(unittest.TestCase):
  def test_function_fail_closed(self):
    self.assertAlmostEqual(turn_capped_v_cruise(15, 10, True, 2.0), 20 * KPH)
    for bad in GARBAGE:
      self.assertLessEqual(turn_capped_v_cruise(15, bad, True, 2.0), 20 * KPH)
      self.assertLessEqual(turn_capped_v_cruise(15, 10, True, bad), 20 * KPH)
    self.assertEqual(turn_capped_v_cruise(NAN, 10, True, 2.0), 0.0)
    self.assertEqual(turn_capped_v_cruise(15, 10, 1, 2.0), 15)       # strict blinker
    self.assertEqual(turn_capped_v_cruise(15, 10, True, 2.0, enabled=1), 15)
    self.assertEqual(turn_capped_v_cruise(15, 20, True, 2.0), 15)    # >60 km/h
    self.assertEqual(turn_capped_v_cruise(15, 10, True, 0.5), 15)    # no turn predicted
    self.assertEqual(turn_capped_v_cruise(5, 10, True, 2.0), 5)      # never raises

  def test_latch_no_mid_turn_release(self):
    cap = TurnSpeedCap(0.05)
    self.assertAlmostEqual(cap.update(15, 10, True, 2.0), 20 * KPH)
    # Blinker dropout / lat dropout / NaN for <2 s: still capped.
    for args in [(15, 10, False, 0.0), (15, NAN, True, NAN), (15, 10, True, 0.0)] * 5:
      self.assertAlmostEqual(cap.update(*args), 20 * KPH)
    # Sustained turn-over releases after RELEASE_S.
    out = None
    for _ in range(60):
      out = cap.update(15, 10, False, 0.0)
    self.assertEqual(out, 15)

  def test_latch_timeout_and_disable(self):
    cap = TurnSpeedCap(0.05)
    cap.update(15, 10, True, 2.0)
    out = None
    for _ in range(1300):  # >60 s stuck condition
      out = cap.update(15, 10, True, 2.0)
    self.assertEqual(out, 15)
    self.assertEqual(cap.update(15, 10, True, 2.0), 15)  # cooldown, no instant re-trigger
    cap.update(15, 10, False, 0.0)
    self.assertAlmostEqual(cap.update(15, 10, True, 2.0), 20 * KPH)
    self.assertEqual(cap.update(15, 10, True, 2.0, enabled=False), 15)


class TestMapCaps(unittest.TestCase):
  def test_residential(self):
    self.assertAlmostEqual(residential_capped_v_cruise(15, 30 * KPH, True), 30 * KPH)
    self.assertEqual(residential_capped_v_cruise(15, 40 * KPH, True), 15)  # not residential
    for bad in GARBAGE + [0.0, -3.0, 1.0]:  # valid flag + garbage value: fail closed
      self.assertLessEqual(residential_capped_v_cruise(15, bad, True), 30 * KPH, bad)
    self.assertEqual(residential_capped_v_cruise(15, 30 * KPH, 1), 15)     # strict valid
    self.assertEqual(residential_capped_v_cruise(15, 30 * KPH, True, enabled='yes'), 15)
    self.assertEqual(residential_capped_v_cruise(NAN, 30 * KPH, True), 0.0)
    self.assertEqual(residential_capped_v_cruise(5, 30 * KPH, True), 5)    # never raises

  def test_speed_limit_link(self):
    self.assertAlmostEqual(speed_limit_capped_v_cruise(20, 50 * KPH, True), 50 * KPH)
    for bad in GARBAGE + [0.0, -1.0, 100.0]:  # valid + garbage: 30 km/h fallback, not uncapped
      self.assertLessEqual(speed_limit_capped_v_cruise(20, bad, True), 30 * KPH, bad)
    self.assertEqual(speed_limit_capped_v_cruise(20, 50 * KPH, False), 20)
    self.assertEqual(speed_limit_capped_v_cruise(NAN, 50 * KPH, True), 0.0)


class TestHillHold(unittest.TestCase):
  def test_rollback_any_magnitude(self):
    for v in (-0.2, -1.5, -3.0):
      a, stop, active = hill_hold(0.5, False, v, False, 0.08)
      self.assertEqual((a, stop, active), (-1.0, True, True))

  def test_unknown_grade_keeps_stop_hold(self):
    for grade in (None, NAN, INF, 'x', True):
      a, stop, active = hill_hold(0.5, True, 0.0, True, grade)
      self.assertEqual((a, stop, active), (-0.5, True, True), grade)
      a, stop, _ = hill_hold(0.5, False, -0.5, False, grade)  # rollback, grade unknown
      self.assertEqual((a, stop), (-1.0, True), grade)

  def test_garbage_accel_brakes(self):
    for bad in GARBAGE:
      a, stop, _ = hill_hold(bad, False, 0.0, True, 0.08)
      self.assertTrue(math.isfinite(a) and a <= -0.5 and stop, bad)
      a, stop, _ = hill_hold(0.0, False, bad, True, 0.08)
      self.assertTrue(a <= -0.5 and stop, bad)

  def test_driver_override_strict(self):
    self.assertEqual(hill_hold(0.5, True, 0.0, True, 0.08, gas_pressed=True)[2], False)
    self.assertEqual(hill_hold(0.5, True, 0.0, True, 0.08, brake_pressed=True)[2], False)
    # Non-True gas does not release the hold.
    self.assertEqual(hill_hold(0.5, True, 0.0, True, 0.08, gas_pressed=1)[1], True)
    self.assertEqual(hill_hold(0.5, True, 0.0, True, 0.08, enabled=1)[2], False)

  def test_start_comp_only_when_intending_to_move(self):
    a, _, active = hill_hold(0.0, False, 0.0, True, 0.08)
    self.assertTrue(active and 0.0 < a <= 0.8)
    a, _, active = hill_hold(-1.0, False, 0.0, True, 0.08)  # planner braking: no launch
    self.assertEqual((a, active), (-1.0, False))

  def test_estimate_grade(self):
    self.assertAlmostEqual(estimate_grade([0, 10], [0, 0.8]), 0.08)
    self.assertAlmostEqual(estimate_grade([NAN, 0, 10], [NAN, 0, 0.8]), 0.08)
    for xs, zs in [(None, None), ([], []), ([0], [0]), ([0, 10], [0, NAN]),
                   ([0, 10], [0, 10]), ('x', 'y'), ([0, 10**400], [0, 1])]:
      self.assertIsNone(estimate_grade(xs, zs), (xs, zs))


class TestSignalStop(unittest.TestCase):
  def test_braking_never_allowed(self):
    for setting in (True, False, 1, 'on', None):
      for ped in (True, False, None, 1):
        self.assertFalse(signal_braking_allowed(setting, ped))

  def test_hold_no_timeout_release(self):
    hold = SignalStopHold()
    self.assertEqual(hold.update(True, False, False, False, False, True), (True, True))
    for _ in range(100000):  # no elapsed-time input exists; never releases
      self.assertEqual(hold.update(False, False, False, False, False, True), (True, True))
    # Green alone, green+pedestrian present, non-strict values: no release.
    self.assertEqual(hold.update(False, True, False, False, False, True), (True, True))
    self.assertEqual(hold.update(False, True, True, True, False, True), (True, True))
    self.assertEqual(hold.update(False, 1, 1, False, False, True), (True, True))
    self.assertEqual(hold.update(True, True, True, False, False, True), (True, True))
    # Green + pedestrian clear releases; driver start releases.
    self.assertEqual(hold.update(False, True, True, False, False, True), (False, False))
    hold.update(True, False, False, False, False, True)
    self.assertEqual(hold.update(True, False, False, True, True, True), (False, False))


class TestStopSign(unittest.TestCase):
  def test_latch_only_gas_releases(self):
    self.assertEqual(stop_sign_assessment(10, 0, True, False, True, False, False), (0.0, True, True, True))
    # Setting flip, model change, lead appearing, speed: hold stays.
    self.assertEqual(stop_sign_assessment(10, 5, False, True, False, False, True, enabled=False),
                     (0.0, True, True, True))
    for bad in GARBAGE:
      self.assertEqual(stop_sign_assessment(bad, bad, False, False, False, False, True),
                       (0.0, True, True, True), bad)
    self.assertEqual(stop_sign_assessment(10, 0, True, False, True, True, True)[1:], (False, False, False))
    self.assertEqual(stop_sign_assessment(10, 0, True, False, True, 1, True)[3], True)  # strict gas

  def test_approach_and_no_map_braking(self):
    v, warn, force, hold = stop_sign_assessment(15, 8, True, False, False, False, False)
    self.assertEqual((v, warn, force, hold), (8, True, False, False))  # never accelerate toward stop
    # Lead present or model not stopping: no action (no map input exists).
    self.assertEqual(stop_sign_assessment(15, 8, True, True, False, False, False), (15, False, False, False))
    self.assertEqual(stop_sign_assessment(15, 0, 1, False, True, False, False), (15, False, False, False))
    self.assertEqual(stop_sign_assessment(NAN, 8, True, False, False, False, False), (0.0, False, False, False))


class TestNarrowDetectionLane(unittest.TestCase):
  def test_narrow(self):
    self.assertEqual(narrow_road_assessment(15, 8, 3.5, False, 10), (20 * KPH, True, True))
    self.assertEqual(narrow_road_assessment(15, 8, 4.2, False, 10), (15, True, False))
    self.assertEqual(narrow_road_assessment(15, 8, 3.5, False, 10, gas_pressed=True), (15, True, False))
    for bad in GARBAGE:
      v, warn, slow = narrow_road_assessment(bad, bad, bad, bad, bad, enabled=bad)
      self.assertTrue(math.isfinite(v) and not slow, bad)
    self.assertEqual(narrow_road_assessment(15, 8, 3.5, 1, 10)[1:], (True, True))   # width alone
    self.assertEqual(narrow_road_assessment(15, 8, None, 1, 10), (15, False, False))  # strict parked
    self.assertEqual(narrow_road_assessment(15, 8, 3.5, False, 9), (15, False, False))

  def test_detection(self):
    self.assertEqual(detection_warning(10, True, 20, 0.0, -20, 0.9, 0.0, 10), 'wrong_way')
    self.assertEqual(detection_warning(10, True, 20, 1.5, -5, 0.9, 3.0, 10), 'bicycle')
    self.assertEqual(detection_warning(10, True, 10, 0.0, -2, 0.9, 8.0, 10), 'lead')
    self.assertIsNone(detection_warning(10, 1, 20, 0.0, -20, 0.9, 0.0, 10))       # strict lead
    self.assertIsNone(detection_warning(10, True, 20, 0.0, -20, 1.5, 0.0, 10))    # prob > 1
    for bad in GARBAGE:
      self.assertIsNone(detection_warning(bad, True, bad, bad, bad, bad, bad, bad), bad)

  def test_lane(self):
    self.assertTrue(lane_position_warning(True, False, 8, 1.0))
    self.assertFalse(lane_position_warning(True, False, 8, -1.0))
    self.assertTrue(lane_position_warning(False, True, 8, -1.0))
    for bad in GARBAGE:
      self.assertFalse(lane_position_warning(bad, False, bad, bad, enabled=bad), bad)
      self.assertIsNone(recommended_offset(bad, False, bad), bad)
    self.assertEqual(recommended_offset(True, False, 6.0), 1.0)
    self.assertIsNone(recommended_offset(True, False, INF))


class TestPlannerHelpers(unittest.TestCase):
  """longitudinal_planner needs capnp (absent on desk): extract and
  exec the pure helpers, and statically check the fail-open patterns
  Ergo flagged are gone. This is not a planner integration test."""

  @staticmethod
  def _extract(path, names, namespace):
    tree = ast.parse(Path(path).read_text())
    nodes = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name in names]
    assert {n.name for n in nodes} == set(names), names
    exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), namespace)
    return namespace

  def test_get_cruise_accel_nan_proof(self):
    import numpy as np
    lib = Path(__file__).parent.parent
    ns = self._extract(lib / 'longitudinal_planner.py', ['_finite', 'get_cruise_accel'],
                       {'math': math, 'np': np, 'ACCEL_MIN': -3.5, 'ACCEL_MAX': 2.0,
                        'A_CRUISE_MIN': -0.5, 'DT_MDL': 0.05,
                        'J_CRUISE_BP': [0., 10., 25., 40.], 'J_CRUISE_VALS': [1.6, 1.2, 0.8, 0.6]})
    for args in [(NAN, NAN, NAN, NAN, NAN), (INF, -INF, INF, INF, INF), (None, 'x', True, None, 0)]:
      self.assertTrue(math.isfinite(ns['get_cruise_accel'](*args)), args)
    # Repeated NaN frames do not contaminate the next frame.
    a = ns['get_cruise_accel'](NAN, 10, NAN, NAN, 0.05)
    self.assertTrue(math.isfinite(ns['get_cruise_accel'](15, 10, a, a, 0.05)))

  def test_no_fail_open_patterns(self):
    lib = Path(__file__).parent.parent
    planner = (lib / 'longitudinal_planner.py').read_text()
    # Settings read failure must not reset an enable flag to False.
    self.assertNotIn('except Exception:\n        self._residential30 = False', planner)
    self.assertNotIn('except Exception:\n          self._voice_enabled = {k: False', planner)
    # Signal braking gate stays forced OFF in the planner.
    self.assertIn('setting = False', planner)
    self.assertIn('signal_braking_allowed(setting)', planner)
    sp = (lib.parents[2] / 'sunnypilot/selfdrive/controls/lib/longitudinal_planner.py').read_text()
    self.assertIn('_finite(v_target, fallback=None)', sp)  # NaN target excluded from min()


if __name__ == '__main__':
  unittest.main()
