"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time

import cereal.messaging as messaging
from cereal import log, custom

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.modeld_v2.modeld_base import ModelStateBase
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import CurveExitPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.lat_nudge_yield import LatNudgeYield
from openpilot.sunnypilot.selfdrive.controls.lib.sharp_turn_pause_lateral import SharpTurnPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.latcontrol_torque_v0 import LatControlTorque as LatControlTorqueV0


class ControlsExt(ModelStateBase):
  def __init__(self, CP: structs.CarParams, params: Params):
    ModelStateBase.__init__(self)
    self.CP = CP
    self.params = params
    self._param_update_time: float = 0.0
    self.blinker_pause_lateral = BlinkerPauseLateral()
    self.curve_exit_pause_lateral = CurveExitPauseLateral()
    self.sharp_turn_pause_lateral = SharpTurnPauseLateral()

    # LatNudgeMode (see curve_exit_pause_lateral.py). The plan angle is what the PID tracked on the
    # previous cycle; it is only a plan while lateral was active (controlsd pins it to the wheel otherwise).
    self.lat_nudge_yield = LatNudgeYield()
    self.lat_plan_angle_deg: float = 0.0
    self.lat_plan_valid: bool = False
    self.lat_paused_by: str = 'none'      # reason behind this cycle's CC.latActive (first get_lat_active call of the cycle)
    self.lat_mode_used: int = 0           # LatNudgeMode in effect for that decision
    self._lat_reason_frame: int = -1
    self.lat_torque_before_yield: float = 0.0

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    self.sm_services_ext = ['radarState', 'selfdriveStateSP']
    self.pm_services_ext = ['carControlSP']

  def initialize_lateral_control(self, lac, CI, dt):
    enforce_torque_control = self.params.get_bool("EnforceTorqueControl")
    torque_versions = self.params.get("TorqueControlTune")
    if not enforce_torque_control:
      if self.CP.lateralTuning.which() == 'torque':
        return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)  # FIXME-SP: revert when upstream fixes tuning issues with v1
      return lac

    if torque_versions == 0.0:  # v0
      return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    else:
      return lac

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()
      self.curve_exit_pause_lateral.get_params()
      self.sharp_turn_pause_lateral.get_params()
      self.lat_nudge_yield.get_params()

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["liveDelay"].lateralDelay)

      self._param_update_time = time.monotonic()

  def set_lat_plan(self, lac_log, angle_offset_deg: float, lat_active: bool) -> None:
    """Remember the angle the PID was asked to hold this cycle, offset-free, for next cycle's pause logic."""
    desired = getattr(lac_log, 'steeringAngleDesiredDeg', None) if self.CP.lateralTuning.which() == 'pid' else None
    if lat_active and desired is not None and math.isfinite(desired) and math.isfinite(angle_offset_deg):
      self.lat_plan_angle_deg = float(desired - angle_offset_deg)
      self.lat_plan_valid = True
    else:
      self.lat_plan_angle_deg = 0.0
      self.lat_plan_valid = False

  def lat_model_angle_deg(self, sm: messaging.SubMaster) -> float | None:
    """The model's own desired steering angle (offset-free), before controlsd's curvature rate limit and
    regardless of whether lateral is active. None when it cannot be computed."""
    VM = getattr(self, 'VM', None)
    if VM is None or not sm.valid['modelV2']:
      return None
    try:
      angle = math.degrees(VM.get_steer_from_curvature(-sm['modelV2'].action.desiredCurvature, sm['carState'].vEgo, sm['liveParameters'].roll))
    except Exception:
      return None
    return float(angle) if math.isfinite(angle) else None

  def lat_integrator_hold(self) -> bool:
    """Freeze the lateral integrator while the yield is taking command away, so it cannot wind up against the driver.
    It rides on the controller's steer_limited_by_safety input, so the steer-saturated timer is paused too
    (the yield only exists below 18 m/s with the driver's hands pushing the wheel)."""
    return self.lat_nudge_yield.y > 0.0

  def apply_lat_nudge_yield(self, sm: messaging.SubMaster, lat_active: bool, steer: float) -> float:
    CS = sm['carState']
    self.lat_torque_before_yield = float(steer)
    pause = self.curve_exit_pause_lateral
    mode = pause.mode if pause.enabled else 0
    return self.lat_nudge_yield.update(mode, lat_active, pause.label, steer,
                                       CS.steeringAngleDeg - sm['liveParameters'].angleOffsetDeg, CS.steeringTorque, CS.vEgo)

  def _note_lat_reason(self, sm: messaging.SubMaster, reason: str) -> None:
    # get_lat_active runs again in publish(); log what the FIRST call (the one behind CC.latActive) decided
    frame = sm.logMonoTime['carState']
    if frame != self._lat_reason_frame:
      self._lat_reason_frame = frame
      self.lat_paused_by = reason
      pause = self.curve_exit_pause_lateral
      self.lat_mode_used = pause.mode if pause.enabled else 0

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    if self.blinker_pause_lateral.update(sm['carState']):
      self._note_lat_reason(sm, 'blinker')
      self.curve_exit_pause_lateral.note_skipped()
      return False

    if self.curve_exit_pause_lateral.update(sm['carState'], sm['liveParameters'].angleOffsetDeg, sm.logMonoTime['carState'],
                                            self.lat_plan_angle_deg, self.lat_plan_valid, self.lat_model_angle_deg(sm)):
      self._note_lat_reason(sm, 'earlyRelease' if self.curve_exit_pause_lateral.entered_by == 'earlyRelease' else 'curveExit')
      return False

    if self.sharp_turn_pause_lateral.update(sm['carState'], sm.logMonoTime['carState']):
      self._note_lat_reason(sm, 'sharpTurn')
      return False

    self._note_lat_reason(sm, 'none')
    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lead_data(ld: log.RadarState.LeadData) -> dict:
    return {
      "dRel": ld.dRel,
      "yRel": ld.yRel,
      "vRel": ld.vRel,
      "aRel": ld.aRel,
      "vLead": ld.vLead,
      "dPath": ld.dPath,
      "vLat": ld.vLat,
      "vLeadK": ld.vLeadK,
      "aLeadK": ld.aLeadK,
      "fcw": ld.fcw,
      "status": ld.status,
      "aLeadTau": ld.aLeadTau,
      "modelProb": ld.modelProb,
      "radar": ld.radar,
      "radarTrackId": ld.radarTrackId,
    }

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    CC_SP = custom.CarControlSP.new_message()

    CC_SP.leadOne = self.get_lead_data(sm['radarState'].leadOne)
    CC_SP.leadTwo = self.get_lead_data(sm['radarState'].leadTwo)

    # MADS state
    CC_SP.mads = sm['selfdriveStateSP'].mads

    CC_SP.intelligentCruiseButtonManagement = sm['selfdriveStateSP'].intelligentCruiseButtonManagement

    pause = self.curve_exit_pause_lateral
    ln = CC_SP.latNudge
    ln.mode = self.lat_mode_used   # the mode behind this cycle's decision (0 when the curve-exit pause is disabled)
    ln.label = pause.label
    ln.armTimer = pause.entry_timer
    ln.releaseTimer = pause.release_timer
    ln.pausedBy = self.lat_paused_by
    ln.yieldFrac = self.lat_nudge_yield.y
    ln.yieldViolations = min(self.lat_nudge_yield.violations, 0xFFFFFFFF)
    ln.planAngleDeg = self.lat_plan_angle_deg
    ln.planValid = self.lat_plan_valid
    ln.torqueBeforeYield = self.lat_torque_before_yield

    return CC_SP

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    self.publish_ext(CC_SP, sm, pm)
