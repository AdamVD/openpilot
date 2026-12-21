"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log, custom

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.livedelay.helpers import get_lat_delay
from openpilot.sunnypilot.models.helpers import get_active_model_runner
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
    # BlinkerPauseMode's alignment resume trusts modelV2.action.desiredCurvature while lateral is off; only the stock
    # runner with LAT_SMOOTH_SECONDS == 0 publishes it unsmoothed (op1/blinker/DESIGN.md Note 5). Read once: controlsd
    # restarts every drive.
    self.blinker_pause_lateral.align_allowed = self._alignment_resume_allowed(params)
    align = 'allowed' if self.blinker_pause_lateral.align_allowed else 'off'
    cloudlog.info(f"blinker pause: alignment resume {align} (stock model runner, LAT_SMOOTH_SECONDS={LAT_SMOOTH_SECONDS})")
    self.curve_exit_pause_lateral = CurveExitPauseLateral()
    self.sharp_turn_pause_lateral = SharpTurnPauseLateral()
    self.lat_active = False
    self._lead_frame = -1
    self._leads: tuple[dict, dict] = ({}, {})

    # LatNudgeMode (see curve_exit_pause_lateral.py). The plan angle is what the PID tracked on the
    # previous cycle; it is only a plan while lateral was active (controlsd pins it to the wheel otherwise).
    self.lat_nudge_yield = LatNudgeYield()
    self.lat_plan_angle_deg: float = 0.0
    self.lat_plan_valid: bool = False
    self.lat_paused_by: str = 'none'      # reason behind this cycle's CC.latActive
    self.lat_mode_used: int = 0           # LatNudgeMode in effect for that decision
    self.lat_torque_before_yield: float = 0.0

    cloudlog.info("controlsd_ext is waiting for CarParamsSP")
    self.CP_SP = messaging.log_from_bytes(params.get("CarParamsSP", block=True), custom.CarParamsSP)
    cloudlog.info("controlsd_ext got CarParamsSP")

    self.sm_services_ext = ['radarState', 'selfdriveStateSP']
    self.pm_services_ext = ['carControlSP']

  def initialize_lateral_control(self, lac, CI, dt):
    if self.CP.lateralTuning.which() == 'torque' and self.params.get("TorqueControlTune") == 0.0:
      return LatControlTorqueV0(self.CP, self.CP_SP, CI, dt)
    return lac

  def get_params_sp(self, sm: messaging.SubMaster) -> None:
    if time.monotonic() - self._param_update_time > PARAMS_UPDATE_PERIOD:
      self.blinker_pause_lateral.get_params()
      self.curve_exit_pause_lateral.get_params()
      self.sharp_turn_pause_lateral.get_params()
      self.lat_nudge_yield.get_params()

      if self.CP.lateralTuning.which() == 'torque':
        self.lat_delay = get_lat_delay(self.params, sm["lateralDelay"].lateralDelay)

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
      angle = math.degrees(VM.get_steer_from_curvature(-sm['modelV2'].action.desiredCurvature, sm['carState'].vEgo,
                                                       sm['vehicleParameters'].roll))
    except Exception:
      return None
    return float(angle) if math.isfinite(angle) else None

  @staticmethod
  def _stock_model_runner(params: Params) -> bool:
    """The runner the manager starts onroad (process_config.is_stock_model with started=True). False if unknown."""
    try:
      return bool(get_active_model_runner(params, False) == custom.ModelManagerSP.Runner.stock)
    except Exception:
      cloudlog.exception("blinker pause: model runner unknown, alignment resume off")
      return False

  @staticmethod
  def _alignment_resume_allowed(params: Params) -> bool:
    """DESIGN Note 5: the stock runner AND modeld's lateral action unsmoothed (LAT_SMOOTH_SECONDS == 0)."""
    return ControlsExt._stock_model_runner(params) and LAT_SMOOTH_SECONDS == 0.0

  @staticmethod
  def _lane_change_active(sm: messaging.SubMaster) -> bool:
    """A lane change is under way (as controlsd reads it for the blinkers: the last modelV2 received)."""
    return sm['modelV2'].meta.laneChangeState not in (log.LaneChangeState.off, log.LaneChangeState.preLaneChange)

  def _step_blinker_pause(self, sm: messaging.SubMaster, model_angle_deg: float | None) -> bool:
    bp = self.blinker_pause_lateral
    new_modes = bp.enabled and bp.mode in (1, 2)
    prev_state, prev_cause = bp.state, bp.hold_cause
    if new_modes and not (sm.valid['modelV2'] and sm.alive['modelV2']):
      # DESIGN Note 6: a stalled modeld keeps its last (valid) message; only alive drops. Applied here, not in
      # lat_model_angle_deg, so the curve-exit pause gets today's input (and mode 0 reads no new field).
      model_angle_deg = None
    paused = bp.update(sm['carState'], frame_time=sm.logMonoTime['carState'],
                       angle_offset_deg=sm['vehicleParameters'].angleOffsetDeg, model_angle_deg=model_angle_deg,
                       lane_change_active=self._lane_change_active(sm) if new_modes else False)
    if bp.state != prev_state:
      CS = sm['carState']
      if bp.state == 'hold':
        cloudlog.event("blinker_pause_hold", cause=bp.hold_cause, mode=bp.mode, vEgo=CS.vEgo, torque=CS.steeringTorque,
                       wheel=CS.steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg, model=model_angle_deg)
      else:
        cloudlog.event("blinker_pause_resume", reason=bp.last_end, cause=prev_cause, mode=bp.mode, since_c_end=bp.since_c_end)
    return paused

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
                                       CS.steeringAngleDeg - sm['vehicleParameters'].angleOffsetDeg, CS.steeringTorque, CS.vEgo)

  def _note_lat_reason(self, reason: str) -> None:
    # get_lat_active runs once per cycle in this tree (controlsd caches it in self.lat_active for publish()),
    # so the Odyssey fork's first-call-of-the-frame guard is not needed
    self.lat_paused_by = reason
    pause = self.curve_exit_pause_lateral
    self.lat_mode_used = pause.mode if pause.enabled else 0

  def get_lat_active(self, sm: messaging.SubMaster) -> bool:
    self.lat_active = self._get_lat_active(sm)
    return self.lat_active

  def _get_lat_active(self, sm: messaging.SubMaster) -> bool:
    model_angle_deg = self.lat_model_angle_deg(sm)   # once per cycle, shared by the blinker and curve-exit pauses

    if self._step_blinker_pause(sm, model_angle_deg):
      self._note_lat_reason('blinker')
      self.curve_exit_pause_lateral.note_skipped()
      return False

    if self.curve_exit_pause_lateral.update(sm['carState'], sm['vehicleParameters'].angleOffsetDeg, sm.logMonoTime['carState'],
                                            self.lat_plan_angle_deg, self.lat_plan_valid, model_angle_deg):
      self._note_lat_reason('earlyRelease' if self.curve_exit_pause_lateral.entered_by == 'earlyRelease' else 'curveExit')
      return False

    if self.sharp_turn_pause_lateral.update(sm['carState'], sm.logMonoTime['carState']):
      self._note_lat_reason('sharpTurn')
      return False

    self._note_lat_reason('none')
    ss_sp = sm['selfdriveStateSP']
    if ss_sp.mads.available:
      return bool(ss_sp.mads.active)

    # MADS not available, use stock state to engage
    return bool(sm['selfdriveState'].active)

  @staticmethod
  def get_lead_data(src: log.RadarState.LeadData) -> dict:
    return {
      'dRel': src.dRel,
      'yRel': src.yRel,
      'vRel': src.vRel,
      'aRel': src.deprecated.aRel,
      'vLead': src.vLead,
      'dPath': src.deprecated.dPath,
      'vLat': src.deprecated.vLat,
      'vLeadK': src.vLeadK,
      'aLeadK': src.aLeadK,
      'fcw': src.deprecated.fcw,
      'status': src.present,
      'aLeadTau': src.aLeadTau,
      'modelProb': src.modelProb,
      'radar': src.radar,
      'radarTrackId': src.radarTrackId,
    }

  def state_control_ext(self, sm: messaging.SubMaster) -> custom.CarControlSP:
    if sm.recv_frame['radarState'] != self._lead_frame:
      self._lead_frame = sm.recv_frame['radarState']
      self._leads = (self.get_lead_data(sm['radarState'].leadOne), self.get_lead_data(sm['radarState'].leadTwo))

    # MADS state
    mads_src = sm['selfdriveStateSP'].mads
    mads = {
      'state': mads_src.state,
      'enabled': mads_src.enabled,
      'active': mads_src.active,
      'available': mads_src.available,
    }

    # ICBM state
    icbm_src = sm['selfdriveStateSP'].intelligentCruiseButtonManagement
    icbm = {
      'state': icbm_src.state,
      'sendButton': icbm_src.sendButton,
      'vTarget': icbm_src.vTarget,
    }

    pause = self.curve_exit_pause_lateral
    lat_nudge = {
      'mode': self.lat_mode_used,   # the mode behind this cycle's decision (0 when the curve-exit pause is disabled)
      'label': pause.label,
      'armTimer': pause.entry_timer,
      'releaseTimer': pause.release_timer,
      'pausedBy': self.lat_paused_by,
      'yieldFrac': self.lat_nudge_yield.y,
      'yieldViolations': min(self.lat_nudge_yield.violations, 0xFFFFFFFF),
      'planAngleDeg': self.lat_plan_angle_deg,
      'planValid': self.lat_plan_valid,
      'torqueBeforeYield': self.lat_torque_before_yield,
    }

    return custom.CarControlSP.new_message(leadOne=self._leads[0], leadTwo=self._leads[1], mads=mads,
                                           intelligentCruiseButtonManagement=icbm, latNudge=lat_nudge)

  @staticmethod
  def publish_ext(CC_SP: custom.CarControlSP, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    cc_sp_send = messaging.new_message('carControlSP')
    cc_sp_send.valid = sm['carState'].canValid
    cc_sp_send.carControlSP = CC_SP

    pm.send('carControlSP', cc_sp_send)

  def run_ext(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    CC_SP = self.state_control_ext(sm)
    self.publish_ext(CC_SP, sm, pm)
