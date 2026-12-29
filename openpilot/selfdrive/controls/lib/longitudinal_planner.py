#!/usr/bin/env python3
import math

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.residential_speed import residential_capped_v_cruise
from openpilot.selfdrive.controls.lib.speed_limit_link import speed_limit_capped_v_cruise
from openpilot.selfdrive.controls.lib.turn_speed import TurnSpeedCap
from openpilot.selfdrive.controls.lib.hill_hold import estimate_grade, hill_hold
from openpilot.selfdrive.controls.lib.narrow_road import narrow_road_assessment
from openpilot.selfdrive.controls.lib.stop_sign import stop_sign_assessment
from openpilot.selfdrive.controls.lib.signal_stop import SignalStopHold, signal_braking_allowed
from openpilot.selfdrive.controls.lib.detection_warn import detection_warning
from openpilot.selfdrive.controls.lib.voice_announce import VoiceAnnouncer
from openpilot.selfdrive.controls.lib.jartic_stop import JarticStopData
from openpilot.selfdrive.controls.lib.lane_position import lane_position_warning
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

MAP_CAP_HOLD_FRAMES = 60
HILL_FALLBACK_ACCEL = -0.5  # 3 s at 20 Hz: map-validity flicker must not release a cap


def _finite(value, fallback=0.0):
  """Finite float or fallback; bool/NaN/inf/garbage never pass through."""
  if isinstance(value, bool):
    return fallback
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return fallback
  return value if math.isfinite(value) else fallback


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  # Sanitize every input: a single NaN here would otherwise poison
  # a_cruise_prev and contaminate every following frame.
  v_cruise = max(0.0, _finite(v_cruise))
  v_ego = _finite(v_ego)
  a_cruise_prev = float(np.clip(_finite(a_cruise_prev, fallback=A_CRUISE_MIN), ACCEL_MIN, ACCEL_MAX))
  a_target_prev = float(np.clip(_finite(a_target_prev, fallback=A_CRUISE_MIN), ACCEL_MIN, ACCEL_MAX))
  dt = _finite(dt, fallback=DT_MDL)
  dt = dt if 0.0 < dt <= 1.0 else DT_MDL
  a_min = _finite(a_min, fallback=A_CRUISE_MIN)
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))
  return _finite(target_accel, fallback=a_min)


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
    self._turn_cap = TurnSpeedCap(dt)
    self._map_cap = None
    self._map_cap_hold = 0
    self._plan_invalid = False
    self._residential30_counter = 0
    self._residential30 = False
    self._speed_limit_link_counter = 0
    self._speed_limit_link = False
    self._turn_speed_counter = 0
    self._turn_speed = False
    self._hill_hold_counter = 0
    self._hill_hold = False
    self._narrow_counter = 0
    self._narrow_enabled_counter = 0
    self._narrow_enabled = False
    self._narrow_warn_counter = 0
    self._stop_sign_counter = 0
    self._stop_sign_enabled_flag = False
    self._stop_hold_active = False
    self._stop_sign_force_stop = False
    self._signal_hold = SignalStopHold()
    self._detection_counter = 0
    self._detection_enabled_counter = 0
    self._lane_position_counter = 0
    self._lane_position_enabled_flag = False
    self._residential_voice_active = False
    self._residential_voice_cooldown = 0
    self._detection_enabled_flag = False
    self._voice = VoiceAnnouncer()
    self._voice_frame = 0
    self._voice_enabled = {k: False for k in ("stop","turn","speed_up","lane_change","lead")}
    self._prev_map_limit = 0.0
    self._jartic_stop = None
    self._jartic_stop_tried = False
    self._stop_chime_active = False
    self._stop_chime_last = -1e9
    self._stop_chime_enabled = True
    self._red_voice_active = False
    self._red_voice_last = -1e9
    self._red_voice_enabled = True
    self._params_snapshot = None
    self._setting_sound_enabled = True
    self._lead_sound_enabled = True
    self._lead_was_present = False
    self._lead_was_stopped = False
    self._lead_sound_last = -1e9
    self._setting_changed_pending = False
    self._signal_log_enabled = False
    self._signal_log_active = False

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _residential30_enabled(self):
    self._residential30_counter += 1
    if self._residential30_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get_bool("FalconResidential30Enabled")
        if value is True or value is False:
          self._residential30 = value
      except Exception:
        pass  # keep last known value; never fail open on a read error
    return self._residential30

  def _speed_limit_link_enabled(self):
    self._speed_limit_link_counter += 1
    if self._speed_limit_link_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get_bool("FalconSpeedLimitLinkEnabled")
        if value is True or value is False:
          self._speed_limit_link = value
      except Exception:
        pass  # keep last known value; never fail open on a read error
    return self._speed_limit_link

  def _turn_speed_enabled(self):
    self._turn_speed_counter += 1
    if self._turn_speed_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get_bool("FalconTurnSpeedEnabled")
        if value is True or value is False:
          self._turn_speed = value
      except Exception:
        pass  # keep last known value; never fail open on a read error
    return self._turn_speed

  def _hill_hold_enabled(self):
    self._hill_hold_counter += 1
    if self._hill_hold_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get_bool("FalconHillHoldEnabled")
        if value is True or value is False:
          self._hill_hold = value
      except Exception:
        pass  # keep last known value; never fail open on a read error
    return self._hill_hold

  def _narrow_road_enabled(self):
    self._narrow_enabled_counter += 1
    if self._narrow_enabled_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get_bool("FalconNarrowRoadEnabled")
        if value is True or value is False:
          self._narrow_enabled = value
      except Exception:
        pass  # keep last known value; never fail open on a read error
    return self._narrow_enabled

  def _stop_sign_enabled(self):
    self._stop_sign_counter += 1
    if self._stop_sign_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get_bool("FalconStopSignEnabled")
        if value is True or value is False:
          self._stop_sign_enabled_flag = value
      except Exception:
        pass  # keep last known value; never fail open on a read error
    return self._stop_sign_enabled_flag

  def _detection_enabled(self):
    self._detection_enabled_counter += 1
    if self._detection_enabled_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get_bool("FalconDetectionWarnEnabled")
        if value is True or value is False:
          self._detection_enabled_flag = value
      except Exception:
        pass  # keep last known value; never fail open on a read error
    return self._detection_enabled_flag

  def _lane_position_enabled(self):
    self._lane_position_counter += 1
    if self._lane_position_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        value = Params().get_bool("FalconLanePositionEnabled")
        if value is True or value is False:
          self._lane_position_enabled_flag = value
      except Exception:
        pass  # keep last known value; never fail open on a read error
    return self._lane_position_enabled_flag

  def _jartic_stop_announce(self, sm, cs):
    # JARTIC stop data: announce 80 m ahead. Missing/corrupt data or
    # no GPS: no announcement, never blocks driving.
    try:
      if _finite(cs.vEgo) < 5.0:
        return False
      if not self._jartic_stop_tried:
        self._jartic_stop_tried = True
        # Load in a background thread so planner never stalls.
        import threading
        def _load():
          self._jartic_stop = JarticStopData.load()
        threading.Thread(target=_load, daemon=True).start()
      if self._jartic_stop is None:
        return False
      gps = None
      for key in ("gpsLocationExternal", "gpsLocation"):
        try:
          gps = sm[key]
          break
        except Exception:
          continue
      if gps is None:
        return False
      accuracy = _finite(getattr(gps, "horizontalAccuracy", None), fallback=None)
      if accuracy is None or accuracy < 0.0 or accuracy > 30.0:
        return False
      lat = _finite(gps.latitude, fallback=None)
      lon = _finite(gps.longitude, fallback=None)
      bearing = _finite(gps.bearingDeg, fallback=None)
      if lat is None or lon is None or bearing is None:
        return False
      if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
        return False
      return self._jartic_stop.should_announce(lat, lon, bearing) is True
    except Exception:
      return False

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    # Sanitize ego/cruise inputs up front: NaN vCruise would pass
    # min() and poison a_cruise for every following frame.
    v_ego = float(np.clip(_finite(sm['carState'].vEgo), -10.0, 70.0))
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(max(_finite(sm['carState'].vCruise), 0.0), V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel is True:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = max(0.0, v_ego)
      self.output_a_target = float(np.clip(_finite(sm['carState'].aEgo), ACCEL_MIN, ACCEL_MAX))
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      # Falcon latches clear only on real disengagement, not on a
      # transient vCruise-unset frame while still engaged.
      if long_control_off or not sm['selfdriveState'].enabled:
        self._stop_hold_active = False
        self._stop_sign_force_stop = False
        self._signal_hold = SignalStopHold()
        self._turn_cap.reset()
        self._map_cap = None
        self._map_cap_hold = 0

    # Prevent divergence, smooth in current v_ego
    if _finite(self.v_desired_filter.x, fallback=None) is None:
      self.v_desired_filter.x = max(0.0, v_ego)
    self.v_desired_filter.x = max(0.0, _finite(self.v_desired_filter.update(v_ego), fallback=max(0.0, v_ego)))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill is True)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = _finite(self.output_a_target, fallback=A_CRUISE_MIN)  # the cruise law's lower bound, before update_targets reseeds it
    try:
      v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, prev_output_a_target, v_cruise)
    except Exception:
      # SCC/SLA failure must not kill the planner or fail open.
      v_cruise = min(v_cruise, max(0.0, v_ego))
      self.output_a_target = A_CRUISE_MIN
    v_cruise = max(0.0, _finite(v_cruise))
    self.output_a_target = float(np.clip(_finite(self.output_a_target, fallback=A_CRUISE_MIN), ACCEL_MIN, ACCEL_MAX))

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, float(np.clip(_finite(sm['carState'].aEgo), ACCEL_MIN, ACCEL_MAX)))
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)
    # A NaN/inf anywhere in the MPC solution invalidates the plan:
    # trajectories are sanitized for publication and publish() marks
    # the plan invalid instead of sending NaN as valid.
    self._plan_invalid = not (np.all(np.isfinite(self.v_desired_trajectory))
                              and np.all(np.isfinite(self.a_desired_trajectory))
                              and np.all(np.isfinite(self.j_desired_trajectory)))
    self.v_desired_trajectory = np.clip(np.nan_to_num(self.v_desired_trajectory, nan=0.0, posinf=70.0, neginf=0.0), 0.0, 70.0)
    self.a_desired_trajectory = np.clip(np.nan_to_num(self.a_desired_trajectory, nan=A_CRUISE_MIN, posinf=ACCEL_MAX, neginf=ACCEL_MIN), ACCEL_MIN, ACCEL_MAX)
    self.j_desired_trajectory = np.clip(np.nan_to_num(self.j_desired_trajectory, nan=0.0, posinf=10.0, neginf=-10.0), -10.0, 10.0)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and sm['carState'].standstill is not True
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    try:
      curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll,
                                             stock_offset_enabled=getattr(self, 'curve_stock_enabled', True) is True)
    except Exception:
      # Keep the latched cap; never fail open on a curve-module error.
      curve_offset = min(_finite(getattr(self.curve_speed, 'accel_offset', 0.0)), 0.0)
    curve_offset = min(_finite(curve_offset), 0.0)
    # FalconPilot item 3: cap the cruise target speed for the curve.
    curve_cap = _finite(getattr(self.curve_speed, 'v_target_cap', None), fallback=None)
    if curve_cap is not None:
      v_cruise = min(v_cruise, max(0.0, curve_cap))
    # FalconPilot item 5: residential road 30 km/h cap. Target speed
    # only; no braking is commanded from map data alone, and a lower
    # driver-set speed is never raised.
    v_before_map = v_cruise
    map_valid_now = False
    try:
      map_data = sm['liveMapDataSP']
      map_limit = _finite(map_data.speedLimit, fallback=None)
      map_valid_now = map_data.speedLimitValid is True and map_limit is not None and 5.0 / 3.6 <= map_limit <= 40.0
      v_cruise = residential_capped_v_cruise(v_cruise, map_data.speedLimit, map_data.speedLimitValid,
                                             enabled=self._residential30_enabled())
      residential_now = map_data.speedLimitValid is True and map_limit is not None and 0 < map_limit <= 30.0 / 3.6 + 0.1
      self._residential_voice_cooldown = max(0, self._residential_voice_cooldown - 1)
      if residential_now and not self._residential_voice_active and self._residential_voice_cooldown == 0:
        try:
          from openpilot.common.params import Params
          if Params().get_bool("FalconVoiceResidentialEnabled") is True:
            self.events_sp.add(custom.OnroadEventSP.EventName.voiceResidential)
            self._residential_voice_cooldown = 600
        except Exception:
          pass
      self._residential_voice_active = residential_now
      # FalconPilot item 6: cap target speed at the map speed limit.
      # Never raises a lower driver-set speed; no braking from map alone.
      v_cruise = speed_limit_capped_v_cruise(v_cruise, map_data.speedLimit, map_data.speedLimitValid,
                                             enabled=self._speed_limit_link_enabled())
    except Exception:
      pass
    # Latch the map cap: a validity flicker or a map-module exception
    # must not release the cap for a frame (cap discontinuity). A new
    # valid limit supersedes the latch immediately, even if higher.
    if v_cruise < v_before_map:
      self._map_cap = v_cruise
      self._map_cap_hold = MAP_CAP_HOLD_FRAMES
    elif map_valid_now:
      self._map_cap = None
      self._map_cap_hold = 0
    elif self._map_cap is not None and self._map_cap_hold > 0:
      v_cruise = min(v_cruise, self._map_cap)
      self._map_cap_hold -= 1
      if self._map_cap_hold == 0:
        self._map_cap = None
    # FalconPilot item 7: slow to about 20 km/h before a turn.
    # Target speed only; no braking from map data alone.
    try:
      cs = sm['carState']
      model = sm['modelV2']
      roll = _finite(sm['vehicleParameters'].roll)
      max_pred_lat = None  # no valid points -> unknown, fail closed in TurnSpeedCap
      for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
        t, v, yaw_rate = _finite(t, fallback=None), _finite(v, fallback=None), _finite(yaw_rate, fallback=None)
        if t is None or v is None or yaw_rate is None:
          continue
        if 0.0 <= t < 6.0 and 0.0 <= v <= 70.0 and abs(yaw_rate) <= 2.0:
          lat = abs(v * yaw_rate - 9.81 * roll)
          max_pred_lat = lat if max_pred_lat is None else max(max_pred_lat, lat)
      one_blinker = (cs.leftBlinker is True) != (cs.rightBlinker is True)
      v_cruise = self._turn_cap.update(v_cruise, v_ego, one_blinker,
                                       max_pred_lat, enabled=self._turn_speed_enabled())
    except Exception:
      if getattr(self._turn_cap, 'active', False):
        v_cruise = min(v_cruise, 20.0 / 3.6)
    # FalconPilot item 10: narrow road / parked vehicle warning + slow.
    try:
      cs = sm['carState']
      model = sm['modelV2']
      road_width = None
      if len(model.roadEdges) >= 2:
        left, right = model.roadEdges[0], model.roadEdges[1]
        for i, x in enumerate(left.x):
          if x >= 10.0 and i < len(left.y) and i < len(right.y):
            road_width = abs(right.y[i] - left.y[i])
            break
      parked = False
      for lead in model.leadsV3:
        prob = _finite(lead.prob, fallback=None)
        if prob is not None and 0.7 < prob <= 1.0 and len(lead.x) and len(lead.y) and len(lead.v):
          lx, ly, lv = _finite(lead.x[0], fallback=None), _finite(lead.y[0], fallback=None), _finite(lead.v[0], fallback=None)
          if None not in (lx, ly, lv) and 5.0 < lx < 30.0 and abs(ly) > 0.8 and lv < 1.0:
            parked = True
      road_width = _finite(road_width, fallback=None)
      narrow_now = parked or (road_width is not None and 0.0 < road_width < 4.5)
      # Decay instead of reset: a one-frame dropout must not drop the
      # warning/slowdown (cap discontinuity). Counter is capped so
      # the decay tail stays bounded (~0.5 s).
      self._narrow_counter = min(self._narrow_counter + 1, 20) if narrow_now else max(0, self._narrow_counter - 1)
      v_cruise, warn, _slow = narrow_road_assessment(v_cruise, v_ego, road_width, parked,
                                                     self._narrow_counter, gas_pressed=cs.gasPressed,
                                                     brake_pressed=cs.brakePressed,
                                                     enabled=self._narrow_road_enabled())
      self._narrow_warn_counter += 1
      if warn:
        # Driver-facing warning: UI alert + sound via selfdrived events.
        self.events_sp.add(custom.OnroadEventSP.EventName.narrowRoadWarning)
        if self._narrow_warn_counter % 200 == 1:
          cloudlog.warning(f"falcon narrow road warning width={road_width} parked={parked}")
    except Exception:
      pass
    # FalconPilot: lane position guidance before a turn (warning only).
    try:
      cs = sm['carState']
      model = sm['modelV2']
      center_offset = None
      if len(model.roadEdges) >= 2:
        left, right = model.roadEdges[0], model.roadEdges[1]
        for i, x in enumerate(left.x):
          if x >= 10.0 and i < len(left.y) and i < len(right.y):
            center_offset = (left.y[i] + right.y[i]) / 2.0
            break
      if lane_position_warning(cs.leftBlinker is True, cs.rightBlinker is True, v_ego, _finite(center_offset, fallback=None), enabled=self._lane_position_enabled()):
        self.events_sp.add(custom.OnroadEventSP.EventName.lanePositionWarning)
    except Exception:
      pass
    # FalconPilot item 11: stop sign warning / hold. No map-only braking;
    # hold a model-planned stop (no lead) until driver accelerator input.
    try:
      cs = sm['carState']
      lead_present = sm['radarState'].leadOne.present is True or sm['radarState'].leadTwo.present is True
      v_cruise, warn, force_stop, self._stop_hold_active = stop_sign_assessment(
        v_cruise, v_ego, sm['modelV2'].action.shouldStop is True, lead_present,
        cs.standstill is True, cs.gasPressed is True, self._stop_hold_active is True,
        enabled=self._stop_sign_enabled())
      self._stop_sign_force_stop = force_stop is True
      if warn:
        self.events_sp.add(custom.OnroadEventSP.EventName.stopSignWarning)
    except Exception:
      # An exception must never release a latched stop hold.
      if self._stop_hold_active is True:
        self._stop_sign_force_stop = True
        v_cruise = 0.0
    # FalconPilot item 12: stop-line / red-light handling.
    # Pedestrian confirmation is unimplemented, so signal braking is
    # forced OFF in code; warning only, no map-only braking, and a
    # red hold would never release on a timeout (see signal_stop.py).
    try:
      # Setting is read only to prove the gate: pedestrian check is
      # unimplemented, so signal_braking_allowed() is always False.
      setting = False
      if not signal_braking_allowed(setting):
        # Warning only when the model plans a stop with no lead.
        cs = sm['carState']
        lead_present = sm['radarState'].leadOne.present is True or sm['radarState'].leadTwo.present is True
        if sm['modelV2'].action.shouldStop is True and not lead_present and v_ego < 50.0 / 3.6:
          self.events_sp.add(custom.OnroadEventSP.EventName.trafficLightWarning)
    except Exception:
      pass
    # FalconPilot item 13: wrong-way / bicycle / lead warning only.
    # This never brakes.
    try:
      cs = sm['carState']
      lead = sm['radarState'].leadOne
      model_lead = sm['modelV2'].leadsV3[0] if len(sm['modelV2'].leadsV3) else None
      prob = model_lead.prob if model_lead is not None else 0.0
      v_abs = model_lead.v[0] if model_lead is not None and len(model_lead.v) else 0.0
      candidate = detection_warning(v_ego, lead.present is True, lead.dRel, lead.yRel, lead.vRel,
                                    prob, v_abs, 10,
                                    enabled=self._detection_enabled())
      self._detection_counter = min(self._detection_counter + 1, 20) if candidate else max(0, self._detection_counter - 1)
      kind = candidate if self._detection_counter >= 10 else None
      if kind:
        self.events_sp.add(custom.OnroadEventSP.EventName.detectionWarning)
        cloudlog.warning(f"falcon detection warning kind={kind}")
    except Exception:
      pass
    # FalconPilot voice announcements (5 kinds, individually ON/OFF,
    # default ON, settings kept on device). Announcement only.
    try:
      self._voice_frame += 1
      if self._voice_frame % 20 == 1:
        try:
          from openpilot.common.params import Params
          pp = Params()
          self._voice_enabled = {
            "stop": pp.get_bool("FalconVoiceStopEnabled"),
            "turn": pp.get_bool("FalconVoiceTurnEnabled"),
            "speed_up": pp.get_bool("FalconVoiceSpeedUpEnabled"),
            "lane_change": pp.get_bool("FalconVoiceLaneChangeEnabled"),
            "lead": pp.get_bool("FalconVoiceLeadEnabled"),
          }
          self._stop_chime_enabled = pp.get_bool("FalconStopChimeEnabled")
          self._red_voice_enabled = pp.get_bool("FalconVoiceRedLightEnabled")
          self._setting_sound_enabled = pp.get_bool("FalconSettingSoundEnabled")
          self._lead_sound_enabled = pp.get_bool("FalconLeadSoundEnabled")
          self._signal_log_enabled = pp.get_bool("FalconSignalLogEnabled")
          # Setting sound only when a read-back value actually changed.
          keys = ("FalconCurveSpeedOffsetKph", "FalconResidential30Enabled",
                  "FalconSpeedLimitLinkEnabled", "FalconTurnSpeedEnabled",
                  "FalconNarrowRoadEnabled", "FalconStopSignEnabled",
                  "FalconDetectionWarnEnabled", "FalconLawsonWifiEnabled")
          snapshot = tuple(pp.get(k) for k in keys)
          if self._params_snapshot is not None and snapshot != self._params_snapshot \
              and self._setting_sound_enabled:
            self._setting_changed_pending = True
          self._params_snapshot = snapshot
        except Exception:
          pass  # keep last known voice settings on a read failure
      cs = sm['carState']
      lead = sm['radarState'].leadOne
      map_limit = 0.0
      try:
        md = sm['liveMapDataSP']
        if md.speedLimitValid is True:
          map_limit = _finite(md.speedLimit)
          if not (5.0 / 3.6 <= map_limit <= 40.0):
            map_limit = 0.0
      except Exception:
        pass
      speed_up = map_limit > 0 and self._prev_map_limit > 0 and map_limit >= self._prev_map_limit + 5.0 / 3.6
      if map_limit > 0:
        self._prev_map_limit = map_limit
      one_blinker = (cs.leftBlinker is True) != (cs.rightBlinker is True)
      lead_d_rel = _finite(lead.dRel, fallback=None)
      conditions = {
        "stop": self._jartic_stop_announce(sm, cs),
        "turn": one_blinker and 20.0 / 3.6 < v_ego <= 60.0 / 3.6,
        "speed_up": speed_up,
        "lane_change": one_blinker and v_ego > 60.0 / 3.6,
        "lead": lead.present is True and lead_d_rel is not None and lead_d_rel < 60.0,
      }
      event_map = {
        "stop": custom.OnroadEventSP.EventName.voiceStop,
        "turn": custom.OnroadEventSP.EventName.voiceTurn,
        "speed_up": custom.OnroadEventSP.EventName.voiceSpeedUp,
        "lane_change": custom.OnroadEventSP.EventName.voiceLaneChange,
        "lead": custom.OnroadEventSP.EventName.voiceLead,
      }
      fired = self._voice.update(self._voice_frame / 20.0, conditions, self._voice_enabled)
      for kind in fired:
        self.events_sp.add(event_map[kind])
      # Stop chime: voice takes precedence. The chime sounds only
      # when the stop voice is OFF, once per episode, 30 s cooldown,
      # so voice and chime never overlap.
      now_s = self._voice_frame / 20.0
      if conditions["stop"] and not self._stop_chime_active and self._stop_chime_enabled \
          and not self._voice_enabled.get("stop", False) and now_s - self._stop_chime_last >= 30.0:
        self.events_sp.add(custom.OnroadEventSP.EventName.chimeStop)
        self._stop_chime_last = now_s
      self._stop_chime_active = conditions["stop"]
      # Red-light voice: no signal detector in this tree, so a model
      # planned stop with no lead at approach speed is the trigger.
      # Voice only; red hold/braking stays gated OFF (item 12).
      red_cond = sm['modelV2'].action.shouldStop is True and lead.present is not True and v_ego >= 5.0
      if red_cond and not self._red_voice_active and self._red_voice_enabled and now_s - self._red_voice_last >= 30.0:
        self.events_sp.add(custom.OnroadEventSP.EventName.voiceRedLight)
        self._red_voice_last = now_s
      self._red_voice_active = red_cond
      # Signal log-only (default OFF): record detection-proxy episode
      # transitions to cloudlog. Never connected to braking.
      if self._signal_log_enabled and red_cond != self._signal_log_active:
        cloudlog.warning(
          f"falcon signal log-only episode={'start' if red_cond else 'end'} "
          f"v_ego={v_ego:.2f} lead_present={lead.present is True}")
      self._signal_log_active = red_cond
      # Setting / lead sounds are lowest priority: suppressed in a
      # frame where a voice announcement fired.
      if getattr(self, "_setting_changed_pending", False):
        self._setting_changed_pending = False
        if not fired:
          self.events_sp.add(custom.OnroadEventSP.EventName.settingSound)
      lead_present_now = lead.present is True and lead_d_rel is not None and lead_d_rel < 80.0
      lead_v = _finite(lead.vLead) if lead_present_now else 0.0
      lead_event = (lead_present_now and not self._lead_was_present) or \
        (lead_present_now and self._lead_was_stopped and lead_v > 1.5 and v_ego < 2.0)
      if lead_event and self._lead_sound_enabled and not fired and now_s - self._lead_sound_last >= 10.0:
        self.events_sp.add(custom.OnroadEventSP.EventName.leadSound)
        self._lead_sound_last = now_s
      self._lead_was_present = lead_present_now
      self._lead_was_stopped = lead_present_now and lead_v < 0.5
    except Exception:
      pass
    desired_accel = _finite(sm['modelV2'].action.desiredAcceleration, fallback=None)
    output_a_target_e2e = None if desired_accel is None else desired_accel + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop is True

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    if output_a_target_e2e is not None:
      try:
        output_a_target_e2e = _finite(self.accel_boost.update(sm, output_a_target_e2e, curve_offset), fallback=None)
      except Exception:
        pass  # keep the un-boosted e2e accel

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc is True),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop is True),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]
    # Only finite accel candidates may be selected. NaN must never
    # reach the output (min/clip do not remove it), and a stop
    # request from any source - including a non-finite candidate -
    # still forces should_stop.
    finite_candidates = [(float(np.clip(_finite(a), ACCEL_MIN, ACCEL_MAX)), source, stop)
                         for a, source, stop in candidates if _finite(a, fallback=None) is not None]
    if finite_candidates:
      output_a_target, self.mpc.source, _ = min(finite_candidates, key=lambda c: c[0])
    else:
      output_a_target = -1.0  # no finite plan: brake, never send NaN as valid
    self.output_should_stop = (any(stop for _, _, stop in candidates)
                               or getattr(self, '_stop_sign_force_stop', False) is True
                               or not finite_candidates or self._plan_invalid)
    self.output_a_target = float(np.clip(_finite(output_a_target, fallback=-1.0), ACCEL_MIN, ACCEL_MAX))
    self.a_cruise = float(np.clip(_finite(self.a_cruise, fallback=A_CRUISE_MIN), ACCEL_MIN, ACCEL_MAX))

    # FalconPilot item 9: hill rollback prevention at stop / start.
    if self.CP.openpilotLongitudinalControl and not reset_state:
      try:
        cs = sm['carState']
        grade = estimate_grade(sm['modelV2'].position.x, sm['modelV2'].position.z)
        a_target, should_stop_hill, _ = hill_hold(float(self.output_a_target), self.output_should_stop is True,
                                                  v_ego, cs.standstill is True, grade,
                                                  brake_pressed=cs.brakePressed is True, gas_pressed=cs.gasPressed is True,
                                                  enabled=self._hill_hold_enabled())
        self.output_a_target = float(np.clip(_finite(a_target, fallback=HILL_FALLBACK_ACCEL), ACCEL_MIN, ACCEL_MAX))
        if should_stop_hill is True:
          self.output_should_stop = True
      except Exception:
        # A hill-hold failure must not release an existing stop hold
        # into a positive accel request.
        if self.output_should_stop is True:
          self.output_a_target = min(self.output_a_target, HILL_FALLBACK_ACCEL)

    dt = _finite(self.dt, fallback=DT_MDL)
    dt = dt if 0.0 < dt <= 1.0 else DT_MDL
    if _finite(self.v_desired_filter.x, fallback=None) is not None:
      self.v_desired_filter.x = max(0.0, _finite(self.v_desired_filter.x + dt * (self.output_a_target + a_prev) / 2.0,
                                                 fallback=max(0.0, v_ego)))
    else:
      self.v_desired_filter.x = max(0.0, v_ego)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks() is True and not getattr(self, '_plan_invalid', False)

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = [_finite(v) for v in np.asarray(self.v_desired_trajectory, dtype=float).tolist()]
    longitudinalPlan.accels = [_finite(a, fallback=A_CRUISE_MIN) for a in np.asarray(self.a_desired_trajectory, dtype=float).tolist()]
    longitudinalPlan.jerks = [_finite(j) for j in np.asarray(self.j_desired_trajectory, dtype=float).tolist()]

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present is True or sm['radarState'].leadTwo.present is True
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw is True

    longitudinalPlan.aTarget = float(np.clip(_finite(self.output_a_target, fallback=-1.0), ACCEL_MIN, ACCEL_MAX))
    longitudinalPlan.shouldStop = self.output_should_stop is True
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
