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
from openpilot.selfdrive.controls.lib.turn_speed import turn_capped_v_cruise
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


def _finite(x, fallback=0.0):
  try:
    x = float(x)
  except (TypeError, ValueError, OverflowError):
    return fallback
  return x if math.isfinite(x) else fallback


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  # NaN/inf must never persist in a_cruise (it would brake forever).
  v_cruise, v_ego = _finite(v_cruise), _finite(v_ego)
  a_cruise_prev, a_target_prev = _finite(a_cruise_prev), _finite(a_target_prev)
  dt = _finite(dt, DT_MDL) or DT_MDL
  a_min = _finite(a_min, A_CRUISE_MIN)
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


def _gear_is_drive(cs):
  # Fail-closed: only an explicit Drive gear allows voice announcements.
  try:
    return str(getattr(cs, 'gearShifter', '')).lower().endswith('drive')
  except Exception:
    return False


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)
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
    self._signal_hold = SignalStopHold()
    self._detection_counter = 0
    self._detection_kind = None
    self._detection_enabled_counter = 0
    self._lane_position_counter = 0
    self._lane_position_enabled_flag = False
    self._residential_voice_active = False
    self._residential_voice_cooldown = 0
    self._detection_enabled_flag = False
    self._voice = VoiceAnnouncer()
    self._voice_frame = 0
    self._voice_enabled = {}
    self._prev_map_limit = 0.0
    self._jartic_stop = None
    self._jartic_stop_tried = False
    self._stop_chime_active = False
    self._stop_chime_last = -1e9
    self._stop_chime_enabled = False
    self._red_voice_active = False
    self._red_voice_last = -1e9
    self._red_voice_enabled = False
    self._params_snapshot = None
    self._setting_sound_enabled = False
    self._lead_sound_enabled = False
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
        self._residential30 = Params().get_bool("FalconResidential30Enabled")
      except Exception:
        self._residential30 = False
    return self._residential30

  def _speed_limit_link_enabled(self):
    self._speed_limit_link_counter += 1
    if self._speed_limit_link_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        self._speed_limit_link = Params().get_bool("FalconSpeedLimitLinkEnabled")
      except Exception:
        self._speed_limit_link = False
    return self._speed_limit_link

  def _turn_speed_enabled(self):
    self._turn_speed_counter += 1
    if self._turn_speed_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        self._turn_speed = Params().get_bool("FalconTurnSpeedEnabled")
      except Exception:
        self._turn_speed = False
    return self._turn_speed

  def _hill_hold_enabled(self):
    self._hill_hold_counter += 1
    if self._hill_hold_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        self._hill_hold = Params().get_bool("FalconHillHoldEnabled")
      except Exception:
        self._hill_hold = False
    return self._hill_hold

  def _narrow_road_enabled(self):
    self._narrow_enabled_counter += 1
    if self._narrow_enabled_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        self._narrow_enabled = Params().get_bool("FalconNarrowRoadEnabled")
      except Exception:
        self._narrow_enabled = False
    return self._narrow_enabled

  def _stop_sign_enabled(self):
    self._stop_sign_counter += 1
    if self._stop_sign_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        self._stop_sign_enabled_flag = Params().get_bool("FalconStopSignEnabled")
      except Exception:
        self._stop_sign_enabled_flag = False
    return self._stop_sign_enabled_flag

  def _detection_enabled(self):
    self._detection_enabled_counter += 1
    if self._detection_enabled_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        self._detection_enabled_flag = Params().get_bool("FalconDetectionWarnEnabled")
      except Exception:
        self._detection_enabled_flag = False
    return self._detection_enabled_flag

  def _lane_position_enabled(self):
    self._lane_position_counter += 1
    if self._lane_position_counter % 20 == 1:
      try:
        from openpilot.common.params import Params
        self._lane_position_enabled_flag = Params().get_bool("FalconLanePositionEnabled")
      except Exception:
        self._lane_position_enabled_flag = False
    return self._lane_position_enabled_flag

  def _jartic_stop_announce(self, sm, cs):
    # JARTIC stop data: announce 80 m ahead. Missing/corrupt data or
    # no GPS: no announcement, never blocks driving.
    try:
      if cs.vEgo < 5.0:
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
      if getattr(gps, "horizontalAccuracy", 0.0) > 30.0:
        return False
      return self._jartic_stop.should_announce(gps.latitude, gps.longitude, gps.bearingDeg)
    except Exception:
      return False

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = _finite(sm['carState'].vEgo)
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(_finite(sm['carState'].vCruise, V_CRUISE_UNSET), V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self._stop_hold_active = False
      self._stop_sign_force_stop = False
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(_finite(sm['carState'].aEgo), ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll,
                                           stock_offset_enabled=getattr(self, 'curve_stock_enabled', True))
    # FalconPilot item 3: cap the cruise target speed for the curve.
    if getattr(self.curve_speed, 'v_target_cap', None) is not None:
      v_cruise = min(v_cruise, self.curve_speed.v_target_cap)
    # FalconPilot item 5: residential road 30 km/h cap. Target speed
    # only; no braking is commanded from map data alone, and a lower
    # driver-set speed is never raised.
    try:
      map_data = sm['liveMapDataSP']
      v_cruise = residential_capped_v_cruise(v_cruise, map_data.speedLimit, map_data.speedLimitValid,
                                             enabled=self._residential30_enabled())
      residential_now = bool(map_data.speedLimitValid) and 0 < map_data.speedLimit <= 30.0 / 3.6 + 0.1
      self._residential_voice_cooldown = max(0, self._residential_voice_cooldown - 1)
      if residential_now and self._residential30 and _gear_is_drive(sm['carState']) and not self._residential_voice_active and self._residential_voice_cooldown == 0:
        try:
          from openpilot.common.params import Params
          if Params().get_bool("FalconVoiceResidentialEnabled"):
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
    # FalconPilot item 7: slow to about 20 km/h before a turn.
    # Target speed only; no braking from map data alone.
    try:
      cs = sm['carState']
      model = sm['modelV2']
      roll = sm['vehicleParameters'].roll
      max_pred_lat = 0.0
      for t, v, yaw_rate in zip(model.position.t, model.velocity.x, model.orientationRate.z, strict=False):
        if t < 6.0:
          max_pred_lat = max(max_pred_lat, abs(v * yaw_rate - 9.81 * roll))
      v_cruise = turn_capped_v_cruise(v_cruise, cs.vEgo, cs.leftBlinker != cs.rightBlinker,
                                      max_pred_lat, enabled=self._turn_speed_enabled())
    except Exception:
      pass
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
        if lead.prob > 0.7 and len(lead.x) and len(lead.y) and len(lead.v):
          if 5.0 < lead.x[0] < 30.0 and abs(lead.y[0]) > 0.8 and lead.v[0] < 1.0:
            parked = True
      narrow_now = parked or (road_width is not None and road_width < 4.5)
      self._narrow_counter = self._narrow_counter + 1 if narrow_now else 0
      v_cruise, warn, _slow = narrow_road_assessment(v_cruise, cs.vEgo, road_width, parked,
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
      if lane_position_warning(cs.leftBlinker, cs.rightBlinker, cs.vEgo, center_offset, enabled=self._lane_position_enabled()):
        self.events_sp.add(custom.OnroadEventSP.EventName.lanePositionWarning)
    except Exception:
      pass
    # FalconPilot item 11: stop sign warning / hold. No map-only braking;
    # hold a model-planned stop (no lead) until driver accelerator input.
    _prev_force_stop = getattr(self, '_stop_sign_force_stop', False)
    try:
      cs = sm['carState']
      lead_present = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
      v_cruise, warn, force_stop, self._stop_hold_active = stop_sign_assessment(
        v_cruise, cs.vEgo, sm['modelV2'].action.shouldStop, lead_present,
        cs.standstill, cs.gasPressed, self._stop_hold_active,
        enabled=self._stop_sign_enabled())
      self._stop_sign_force_stop = force_stop
      if warn:
        self.events_sp.add(custom.OnroadEventSP.EventName.stopSignWarning)
    except Exception:
      self._stop_sign_force_stop = _prev_force_stop  # never drop a hold on a glitch frame
      cloudlog.warning("falcon stop_sign assessment failed; keeping previous hold")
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
        lead_present = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
        if sm['modelV2'].action.shouldStop and not lead_present and cs.vEgo < 50.0 / 3.6:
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
      candidate = detection_warning(cs.vEgo, lead.present, lead.dRel, lead.yRel, lead.vRel,
                                    prob, v_abs, 10,
                                    enabled=self._detection_enabled())
      if candidate and candidate == self._detection_kind:
        self._detection_counter += 1
      elif candidate:
        self._detection_kind, self._detection_counter = candidate, 1
      else:
        self._detection_kind, self._detection_counter = None, 0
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
          pass  # keep previous voice settings
      cs = sm['carState']
      lead = sm['radarState'].leadOne
      map_limit = 0.0
      try:
        md = sm['liveMapDataSP']
        if md.speedLimitValid:
          map_limit = md.speedLimit
      except Exception:
        pass
      speed_up = map_limit > 0 and self._prev_map_limit > 0 and map_limit >= self._prev_map_limit + 5.0 / 3.6
      if map_limit > 0:
        self._prev_map_limit = map_limit
      one_blinker = bool(cs.leftBlinker) != bool(cs.rightBlinker)
      conditions = {
        "stop": self._jartic_stop_announce(sm, cs),
        "turn": one_blinker and 20.0 / 3.6 < cs.vEgo <= 60.0 / 3.6,
        "speed_up": speed_up,
        "lane_change": one_blinker and cs.vEgo > 60.0 / 3.6,
        "lead": bool(lead.present) and lead.dRel < 60.0,
      }
      event_map = {
        "stop": custom.OnroadEventSP.EventName.voiceStop,
        "turn": custom.OnroadEventSP.EventName.voiceTurn,
        "speed_up": custom.OnroadEventSP.EventName.voiceSpeedUp,
        "lane_change": custom.OnroadEventSP.EventName.voiceLaneChange,
        "lead": custom.OnroadEventSP.EventName.voiceLead,
      }
      gear_ok = _gear_is_drive(cs)
      if not gear_ok:
        conditions = {k: False for k in conditions}
      fired = self._voice.update(self._voice_frame / 20.0, conditions, self._voice_enabled) if gear_ok else []
      for kind in fired:
        self.events_sp.add(event_map[kind])
      # Stop chime: voice takes precedence. The chime sounds only
      # when the stop voice is OFF, once per episode, 30 s cooldown,
      # so voice and chime never overlap.
      now_s = self._voice_frame / 20.0
      if conditions["stop"] and not self._stop_chime_active and self._stop_chime_enabled \
          and not self._voice_enabled.get("stop", True) and now_s - self._stop_chime_last >= 30.0:
        self.events_sp.add(custom.OnroadEventSP.EventName.chimeStop)
        self._stop_chime_last = now_s
      self._stop_chime_active = conditions["stop"]
      # Red-light voice: no signal detector in this tree, so a model
      # planned stop with no lead at approach speed is the trigger.
      # Voice only; red hold/braking stays gated OFF (item 12).
      red_cond = gear_ok and bool(sm['modelV2'].action.shouldStop) and not lead.present and cs.vEgo >= 5.0
      if red_cond and not self._red_voice_active and self._red_voice_enabled and now_s - self._red_voice_last >= 30.0:
        self.events_sp.add(custom.OnroadEventSP.EventName.voiceRedLight)
        self._red_voice_last = now_s
      self._red_voice_active = red_cond
      # Signal log-only (default OFF): record detection-proxy episode
      # transitions to cloudlog. Never connected to braking.
      if self._signal_log_enabled and red_cond != self._signal_log_active:
        cloudlog.warning(
          f"falcon signal log-only episode={'start' if red_cond else 'end'} "
          f"v_ego={cs.vEgo:.2f} lead_present={bool(lead.present)}")
      self._signal_log_active = red_cond
      # Setting / lead sounds are lowest priority: suppressed in a
      # frame where a voice announcement fired.
      if gear_ok and getattr(self, "_setting_changed_pending", False):
        self._setting_changed_pending = False
        if not fired:
          self.events_sp.add(custom.OnroadEventSP.EventName.settingSound)
      lead_present_now = bool(lead.present) and lead.dRel < 80.0
      lead_v = lead.vLead if lead_present_now else 0.0
      lead_event = (lead_present_now and not self._lead_was_present) or \
        (lead_present_now and self._lead_was_stopped and lead_v > 1.5 and cs.vEgo < 2.0)
      if gear_ok and lead_event and self._lead_sound_enabled and not fired and now_s - self._lead_sound_last >= 10.0:
        self.events_sp.add(custom.OnroadEventSP.EventName.leadSound)
        self._lead_sound_last = now_s
      self._lead_was_present = lead_present_now
      self._lead_was_stopped = lead_present_now and lead_v < 0.5
    except Exception:
      pass
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    if not math.isfinite(self.a_cruise):
      self.a_cruise = 0.0
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]
    candidates = [(a if np.isfinite(a) else -0.5, src, stop or not np.isfinite(a))
                  for a, src, stop in candidates]
    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates) or getattr(self, '_stop_sign_force_stop', False)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    # FalconPilot item 9: hill rollback prevention at stop / start.
    if self.CP.openpilotLongitudinalControl and not reset_state:
      try:
        cs = sm['carState']
        grade = estimate_grade(sm['modelV2'].position.x, sm['modelV2'].position.z)
        a_target, should_stop_hill, _ = hill_hold(float(self.output_a_target), bool(self.output_should_stop),
                                                  v_ego, cs.standstill, grade,
                                                  brake_pressed=cs.brakePressed, gas_pressed=cs.gasPressed,
                                                  enabled=self._hill_hold_enabled() and _gear_is_drive(cs))
        self.output_a_target = float(np.clip(a_target, ACCEL_MIN, ACCEL_MAX))
        if should_stop_hill:
          self.output_should_stop = True
      except Exception:
        pass

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
