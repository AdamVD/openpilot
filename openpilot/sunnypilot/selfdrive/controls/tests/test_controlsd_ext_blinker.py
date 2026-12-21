"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Wiring of BlinkerPauseMode (op1/blinker/DESIGN.md) into ControlsExt: the inputs the hook passes, the pause reason,
the shared model angle, the lane-change state, the transition log, and the stock-runner gate. The class tests
(lib/tests/test_blinker_pause_modes.py) pass with the hook deleted; these do not.
"""
import math
from types import SimpleNamespace

from openpilot.cereal import custom, log
import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.helpers import convert_to_capnp
import openpilot.sunnypilot.selfdrive.controls.controlsd_ext as controlsd_ext
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral, ALIGN_TIME, FAST_TIME
from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import CurveExitPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.lat_nudge_yield import LatNudgeYield
from openpilot.sunnypilot.selfdrive.controls.lib.sharp_turn_pause_lateral import SharpTurnPauseLateral

LCS = log.LaneChangeState
SLOW = 5.0


class _VM:
  """Stand-in vehicle model: steer angle (rad) = 10 * curvature, so a model angle is easy to script."""
  def get_steer_from_curvature(self, curv, v, roll):
    return 10.0 * curv


class _SM(dict):
  def __init__(self):
    super().__init__()
    self['carState'] = car.CarState.new_message()
    self['vehicleParameters'] = SimpleNamespace(angleOffsetDeg=0.0, roll=0.0)
    self['selfdriveStateSP'] = SimpleNamespace(mads=SimpleNamespace(available=True, active=True))
    self['selfdriveState'] = SimpleNamespace(active=True)
    self['modelV2'] = messaging.new_message('modelV2').modelV2
    self.valid = {'modelV2': True}
    self.alive = {'modelV2': True}
    self.logMonoTime = {'carState': 0}

  def set_model_angle(self, deg):
    # lat_model_angle_deg = degrees(VM.get_steer_from_curvature(-desiredCurvature, ...))
    self['modelV2'].action.desiredCurvature = -math.radians(deg) / 10.0


def make_ext(mode, align_allowed=True):
  ext = ControlsExt.__new__(ControlsExt)
  ext.blinker_pause_lateral = BlinkerPauseLateral()
  b = ext.blinker_pause_lateral
  b.enabled, b.is_metric, b.min_speed, b.reengage_delay, b.mode, b.align_allowed = True, False, 20, 3, mode, align_allowed
  ext.curve_exit_pause_lateral = CurveExitPauseLateral()
  ext.curve_exit_pause_lateral.enabled = True
  ext.sharp_turn_pause_lateral = SharpTurnPauseLateral()
  ext.sharp_turn_pause_lateral.enabled = True
  ext.lat_active = False
  ext.lat_nudge_yield = LatNudgeYield()
  ext.lat_plan_angle_deg = 0.0
  ext.lat_plan_valid = False
  ext.lat_paused_by = 'none'
  ext.lat_mode_used = 0
  ext.lat_torque_before_yield = 0.0
  ext.VM = _VM()
  return ext


class Cycle:
  def __init__(self, ext, sm=None):
    self.ext, self.sm, self.t = ext, sm or _SM(), 0

  def step(self, v=SLOW, left=False, tq=0.0, wheel=0.0, model=0.0, lcs=LCS.off):
    self.t += 1
    sm = self.sm
    sm.logMonoTime['carState'] = self.t * 10_000_000
    cs = sm['carState']
    cs.vEgo, cs.leftBlinker, cs.steeringTorque, cs.steeringAngleDeg = v, left, tq, wheel + sm['vehicleParameters'].angleOffsetDeg
    sm.set_model_angle(model)
    sm['modelV2'].meta.laneChangeState = lcs
    return self.ext.get_lat_active(sm)


def spy(monkeypatch, obj, name):
  calls = []
  orig = getattr(obj, name)

  def wrapper(*a, **kw):
    out = orig(*a, **kw)
    calls.append((a, kw, out))
    return out
  monkeypatch.setattr(obj, name, wrapper)
  return calls


class TestBlinkerHook(OpenpilotTestCase):
  def test_hook_passes_the_real_inputs(self, monkeypatch):
    ext = make_ext(2)
    c = Cycle(ext)
    c.sm['vehicleParameters'].angleOffsetDeg = 1.5
    calls = spy(monkeypatch, ext.blinker_pause_lateral, 'update')
    c.step(left=True, wheel=3.0, model=4.0, lcs=LCS.laneChangeStarting)
    (a, kw, out), = calls
    assert a[0] is c.sm['carState']
    assert kw['frame_time'] == c.sm.logMonoTime['carState'] == 10_000_000
    assert kw['angle_offset_deg'] == 1.5
    assert abs(kw['model_angle_deg'] - 4.0) < 1e-6 and abs(kw['model_angle_deg'] - ext.lat_model_angle_deg(c.sm)) < 1e-12
    assert kw['lane_change_active'] is True and out is True

  def test_model_invalid_reads_as_none(self, monkeypatch):
    ext = make_ext(2)
    c = Cycle(ext)
    c.sm.valid['modelV2'] = False
    calls = spy(monkeypatch, ext.blinker_pause_lateral, 'update')
    assert c.step(left=True) is False                               # mode 2: no model angle -> plan cause -> paused
    assert calls[0][1]['model_angle_deg'] is None and ext.blinker_pause_lateral.hold_cause == 'plan'

  def test_model_dead_reads_as_none_for_the_blinker_pause_only(self, monkeypatch):
    # DESIGN Note 6 / R2 m2: a stalled modeld keeps `valid`; only `alive` drops. The curve-exit pause keeps today's input.
    ext = make_ext(2)
    c = Cycle(ext)
    c.sm.alive['modelV2'] = False
    bp_calls = spy(monkeypatch, ext.blinker_pause_lateral, 'update')
    ce_calls = spy(monkeypatch, ext.curve_exit_pause_lateral, 'update')
    assert c.step(left=True, model=4.0) is False and ext.blinker_pause_lateral.hold_cause == 'plan'
    assert bp_calls[0][1]['model_angle_deg'] is None
    c.step(v=SLOW, model=4.0)                                       # C off: the pause still holds, curve exit not stepped
    c2 = Cycle(make_ext(0))
    c2.sm.alive['modelV2'] = False
    ce2 = spy(monkeypatch, c2.ext.curve_exit_pause_lateral, 'update')
    c2.step(model=4.0)
    assert abs(ce2[0][0][5] - 4.0) < 1e-6                           # curve exit still gets the model angle
    assert ce_calls == []

  def test_model_alive_and_valid_passes_the_angle(self, monkeypatch):
    ext = make_ext(2)
    c = Cycle(ext)
    calls = spy(monkeypatch, ext.blinker_pause_lateral, 'update')
    c.step(left=True, model=4.0)
    assert abs(calls[0][1]['model_angle_deg'] - 4.0) < 1e-6

  def test_lane_change_state_mapping(self):
    want = {LCS.off: False, LCS.preLaneChange: False, LCS.laneChangeStarting: True, LCS.laneChangeFinishing: True}
    assert set(want) == set(LCS.schema.enumerants.values())
    for state, active in want.items():
      ext = make_ext(2)
      sm = _SM()
      sm['modelV2'].meta.laneChangeState = state
      assert ext._lane_change_active(sm) is active, state
      c = Cycle(ext)
      assert c.step(left=True, lcs=state) is (not active), state    # quiet, lane keeping: only a lane change pauses

  def test_model_angle_computed_once_and_shared(self, monkeypatch):
    ext = make_ext(2)
    c = Cycle(ext)
    angle_calls = spy(monkeypatch, ext, 'lat_model_angle_deg')
    ce_calls = spy(monkeypatch, ext.curve_exit_pause_lateral, 'update')
    for i in range(5):
      assert c.step(left=True, model=3.0 + i) is True               # lane keeping with the signal on: lateral stays on
      assert len(angle_calls) == i + 1
      assert ce_calls[-1][0][5] == angle_calls[-1][2] and abs(angle_calls[-1][2] - (3.0 + i)) < 1e-6

  def test_pause_reason_and_note_skipped(self, monkeypatch):
    ext = make_ext(2)
    c = Cycle(ext)
    skipped = spy(monkeypatch, ext.curve_exit_pause_lateral, 'note_skipped')
    ce_calls = spy(monkeypatch, ext.curve_exit_pause_lateral, 'update')
    assert c.step(left=True) is True and ext.lat_paused_by == 'none'
    for _ in range(round(FAST_TIME / 0.01)):
      out = c.step(left=True, tq=2000)
    assert out is False and ext.lat_paused_by == 'blinker'
    assert len(skipped) == 1 and len(ce_calls) == round(FAST_TIME / 0.01)   # curve exit not stepped on the paused frame

  def test_mode0_hook_does_not_need_model(self):
    ext = make_ext(0)
    ext.VM = None
    sm = _SM()
    del sm['modelV2']                                                # mode 0 never reads modelV2
    cs = sm['carState']
    cs.vEgo, cs.leftBlinker = SLOW, True
    sm.logMonoTime['carState'] = 1
    assert ext.get_lat_active(sm) is False and ext.lat_paused_by == 'blinker'

  def test_one_event_per_transition(self, monkeypatch):
    events = []
    monkeypatch.setattr(controlsd_ext.cloudlog, 'event', lambda name, **kw: events.append((name, kw)))
    ext = make_ext(2)
    c = Cycle(ext)
    for _ in range(50):
      c.step(left=True)                                             # lane keeping: no transition
    assert events == []
    for _ in range(100):
      c.step(left=True, tq=2000)
    assert [e[0] for e in events] == ['blinker_pause_hold']
    assert events[0][1]['cause'] == 'steer' and events[0][1]['mode'] == 2
    for _ in range(100):
      c.step()
    assert [e[0] for e in events] == ['blinker_pause_hold', 'blinker_pause_resume']
    kw = events[1][1]
    assert kw['reason'] == 'aligned' and abs(kw['since_c_end'] - ALIGN_TIME) < 1e-6 and kw['cause'] == 'steer'

  def test_no_events_in_mode0(self, monkeypatch):
    events = []
    monkeypatch.setattr(controlsd_ext.cloudlog, 'event', lambda name, **kw: events.append((name, kw)))
    c = Cycle(make_ext(0))
    for _ in range(50):
      c.step(left=True)
    for _ in range(400):
      c.step()
    assert events == []


class TestRunnerGate(OpenpilotTestCase):
  def test_stock_runner_default(self):
    assert ControlsExt._stock_model_runner(Params()) is True
    assert ControlsExt._alignment_resume_allowed(Params()) is True
    assert controlsd_ext.LAT_SMOOTH_SECONDS == 0.0

  def test_lat_smoothing_turns_alignment_off(self, monkeypatch):
    # DESIGN Note 5 / R2 m3: the property the gate stands for, not only the runner's identity
    monkeypatch.setattr(controlsd_ext, 'LAT_SMOOTH_SECONDS', 0.1)
    assert ControlsExt._stock_model_runner(Params()) is True
    assert ControlsExt._alignment_resume_allowed(Params()) is False

  def test_other_runner_turns_alignment_off(self):
    params = Params()
    params.put("ModelRunnerTypeCache", int(custom.ModelManagerSP.Runner.tinygrad), block=True)
    assert ControlsExt._alignment_resume_allowed(params) is False

  def test_other_runner(self):
    params = Params()
    params.put("ModelRunnerTypeCache", int(custom.ModelManagerSP.Runner.tinygrad), block=True)
    assert ControlsExt._stock_model_runner(params) is False

  def test_failure_is_not_stock(self, monkeypatch):
    def boom(*a, **kw):
      raise RuntimeError("no")
    monkeypatch.setattr(controlsd_ext, 'get_active_model_runner', boom)
    assert ControlsExt._stock_model_runner(Params()) is False


# --- a real Controls (2018 Odyssey), only the SubMaster faked; as test_controlsd_lat_nudge.py ---
SERVICES = ['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState', 'extrinsicsCalibration', 'deviceMotion',
            'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput', 'driverMonitoringState', 'onroadEvents',
            'driverAssistance', 'radarState', 'selfdriveStateSP']


class FakeSM:
  def __init__(self):
    self.data = {}
    for s in SERVICES:
      m = messaging.new_message(s, 0) if s == 'onroadEvents' else messaging.new_message(s)
      self.data[s] = getattr(m, s)
    self.valid = dict.fromkeys(SERVICES, True)
    self.valid['lateralManeuverPlan'] = False
    self.alive = dict.fromkeys(SERVICES, True)
    self.updated = dict.fromkeys(SERVICES, False)
    self.logMonoTime = dict.fromkeys(SERVICES, 0)
    self.recv_frame = dict.fromkeys(SERVICES, 0)
    self.frame = 0

  def __getitem__(self, s):
    return self.data[s]

  def all_checks(self, service_list=None):
    return True

  def update(self, timeout=0):
    pass


class FakePM:
  def __init__(self):
    self.sent = {}

  def send(self, s, dat):
    self.sent[s] = dat


def make_controls(blinker_mode: int, runner_cache: int | None = None, lane_turn_desire: bool = False):
  from openpilot.selfdrive.controls.controlsd import Controls
  params = Params()
  CarInterface = interfaces[HONDA.HONDA_ODYSSEY]
  CP = CarInterface.get_non_essential_params(HONDA.HONDA_ODYSSEY)
  CP_SP = CarInterface.get_non_essential_params_sp(CP, HONDA.HONDA_ODYSSEY)
  params.put("CarParams", CP.to_bytes(), block=True)
  params.put("CarParamsSP", convert_to_capnp(CP_SP).to_bytes(), block=True)
  params.put("BlinkerPauseLateralControl", 1, block=True)
  params.put("BlinkerMinLateralControlSpeed", 20, block=True)
  params.put("BlinkerLateralReengageDelay", 3, block=True)
  params.put("BlinkerPauseMode", blinker_mode, block=True)
  params.put_bool("LaneTurnDesire", lane_turn_desire, block=True)
  if runner_cache is not None:
    params.put("ModelRunnerTypeCache", runner_cache, block=True)
  c = Controls()
  c.sm = FakeSM()
  c.pm = FakePM()
  c.blinker_pause_lateral.get_params()       # get_params_sp is rate-limited; read the params now
  sm = c.sm
  sm['vehicleParameters'].stiffnessFactor = 1.0
  sm['vehicleParameters'].steerRatio = CP.steerRatio
  sm['selfdriveStateSP'].mads.available = True
  sm['selfdriveStateSP'].mads.active = True
  sm['selfdriveState'].enabled = True
  return c


class TestRealControls(OpenpilotTestCase):
  def _step(self, c, t, v=SLOW, left=False, tq=0.0, wheel=0.0, plan=0.0):
    sm = c.sm
    sm.logMonoTime['carState'] = t * 10_000_000
    CS = sm['carState']
    CS.vEgo, CS.steeringAngleDeg, CS.steeringTorque, CS.leftBlinker, CS.canValid = v, wheel, tq, left, True
    sm['modelV2'].action.desiredCurvature = -c.VM.calc_curvature(math.radians(plan), v, 0.0)
    CC, lac_log = c.state_control()
    sm['carOutput'].actuatorsOutput.torque = CC.actuators.torque
    c.publish(CC, lac_log)
    c.run_ext(sm, c.pm)
    return CC.latActive, str(c.pm.sent['carControlSP'].carControlSP.latNudge.pausedBy)

  def test_runner_gate_read_at_init(self):
    assert make_controls(1).blinker_pause_lateral.align_allowed is True
    assert make_controls(1, int(custom.ModelManagerSP.Runner.tinygrad)).blinker_pause_lateral.align_allowed is False

  def test_mode2_end_to_end(self):
    c = make_controls(2)
    assert c.blinker_pause_lateral.mode == 2 and c.blinker_pause_lateral.enabled
    t = 0
    for _ in range(100):
      t += 1
      lat, why = self._step(c, t, left=True, wheel=2.0, plan=2.0)
    assert lat and why == 'none'                                    # signal on below 20 mph, lane keeping: lateral on
    for _ in range(5):
      t += 1
      lat, why = self._step(c, t, left=True, tq=2000, wheel=2.0, plan=2.0)
    assert not lat and why == 'blinker'                             # the driver takes the wheel
    for _ in range(100):
      t += 1
      lat, why = self._step(c, t, left=True, wheel=60.0, plan=2.0)
    assert not lat                                                  # held through the turn
    res = []
    for _ in range(400):
      t += 1
      res.append(self._step(c, t, wheel=2.0, plan=2.0)[0])
    assert res.index(True) == round(ALIGN_TIME / 0.01) - 1          # back on the path: resumes after ALIGN_TIME

  def test_lat_smoothing_read_at_init(self, monkeypatch):
    monkeypatch.setattr(controlsd_ext, 'LAT_SMOOTH_SECONDS', 0.1)
    assert make_controls(1).blinker_pause_lateral.align_allowed is False

  def test_lane_turn_desire_end_to_end(self):
    c = make_controls(2, lane_turn_desire=True)
    assert c.blinker_pause_lateral.mode == 2 and c.blinker_pause_lateral.lane_turn_desire
    lat, why = self._step(c, 1, left=True, wheel=2.0, plan=2.0)
    assert not lat and why == 'blinker'                             # mode 2 runs as mode 1: paused at once

  def test_mode0_end_to_end_unchanged(self):
    c = make_controls(0)
    t = 0
    for _ in range(50):
      t += 1
      lat, why = self._step(c, t, left=True, wheel=2.0, plan=2.0)
    assert not lat and why == 'blinker'
    res = []
    for _ in range(400):
      t += 1
      res.append(self._step(c, t, wheel=2.0, plan=2.0)[0])
    assert res.index(True) == 300                                   # today's 3 s (301 frames of float countdown)
