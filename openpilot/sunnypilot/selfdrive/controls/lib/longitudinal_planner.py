"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import math

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


class NoCurveSpeed:
  v_target_cap = None

  def reset(self):
    pass

  def update(self, model, roll, **kwargs) -> float:
    return 0.0


def _finite(value, fallback=0.0):
  """Finite float or fallback; bool/NaN/inf/garbage never pass through."""
  if isinstance(value, bool):
    return fallback
  try:
    value = float(value)
  except (TypeError, ValueError, OverflowError):
    return fallback
  return value if math.isfinite(value) else fallback


class LongitudinalPlannerSP:
  dt: float

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.events_sp = EventsSP()
    self.resolver = SpeedLimitResolver()
    self.scc = SmartCruiseControl()
    self.resolver = SpeedLimitResolver()
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper()
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl

    self.output_v_target = 0.
    self.output_a_target = 0.
    self.stop_hold = StopHold()

  # LongitudinalPlanner assigns this every frame: a release shorter than the debounce keeps the stop
  @property
  def output_should_stop(self) -> bool:
    return self.stop_hold.should_stop

  @output_should_stop.setter
  def output_should_stop(self, should_stop: bool) -> None:
    self.stop_hold.update(should_stop)

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(max(_finite(CS.vCruiseCluster), 0.0), V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    self.scc.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)

    # A non-finite v_target must never win (or poison) the min()
    # selection: NaN comparisons are all False, so an unsanitized
    # NaN could be selected and published as the cruise target.
    # Invalid targets are excluded; if none is valid, fail closed
    # to a stopped target with braking accel.
    raw_targets = {
      LongitudinalPlanSource.cruise: (v_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (self.scc.vision.output_v_target, self.scc.vision.output_a_target),
      LongitudinalPlanSource.sccMap: (self.scc.map.output_v_target, self.scc.map.output_a_target),
      LongitudinalPlanSource.speedLimitAssist: (self.sla.output_v_target, self.sla.output_a_target),
    }
    targets = {}
    for source, (v_target, a_target) in raw_targets.items():
      v_target = _finite(v_target, fallback=None)
      if v_target is not None:
        targets[source] = (max(0.0, v_target), _finite(a_target, fallback=-0.5))
    if not targets:
      self.source = LongitudinalPlanSource.cruise
      self.output_v_target, self.output_a_target = 0.0, -0.5
      return self.output_v_target, self.output_a_target
    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    return self.output_v_target, self.output_a_target

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, stock curve slowdown is its job,
    # but the FalconPilot curve correction (item 3) stays connected.
    scc_curves = self.scc.vision.enabled is True and self.openpilot_longitudinal is True
    self.curve_stock_enabled = not scc_curves
    if isinstance(getattr(self, 'curve_speed', None), NoCurveSpeed):
      self.curve_speed = CurveSpeed(self.dt)

  def update(self, sm: messaging.SubMaster) -> None:
    self._update_curve_speed()

    self.events_sp.clear()
    self.e2e_alerts_helper.update(sm, self.events_sp)

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = _finite(self.output_v_target)
    longitudinalPlanSP.aTarget = _finite(self.output_a_target, fallback=-0.5)
    longitudinalPlanSP.events = self.events_sp.to_msg()

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = _finite(self.scc.vision.output_v_target)
    sccVision.aTarget = _finite(self.scc.vision.output_a_target, fallback=-0.5)
    sccVision.currentLateralAccel = _finite(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = _finite(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled is True
    sccVision.active = self.scc.vision.is_active is True
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = _finite(self.scc.map.output_v_target)
    sccMap.aTarget = _finite(self.scc.map.output_a_target, fallback=-0.5)
    sccMap.enabled = self.scc.map.is_enabled is True
    sccMap.active = self.scc.map.is_active is True

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = _finite(self.resolver.speed_limit)
    resolver.speedLimitLast = _finite(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = _finite(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = _finite(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid is True
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid is True
    resolver.speedLimitOffset = _finite(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = _finite(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled is True
    assist.active = self.sla.is_active is True
    assist.vTarget = _finite(self.sla.output_v_target)
    assist.aTarget = _finite(self.sla.output_a_target, fallback=-0.5)

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert is True
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert is True

    pm.send('longitudinalPlanSP', plan_sp_send)
