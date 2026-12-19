"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

End-to-end check of the LatNudgeMode wiring: a real Controls (2018 Odyssey, PID lateral) stepped
through state_control()/publish()/run_ext() on a scripted carState, with only the SubMaster faked.

Ported from the Odyssey fork (e70e02f9c2, sunnypilot/selfdrive/controls/tests/test_controlsd_lat_nudge.py),
converted from pytest to OpenpilotTestCase. Service renames in this tree: liveParameters -> vehicleParameters,
liveDelay -> lateralDelay, liveTorqueParameters -> lateralTorqueParameters, liveCalibration -> extrinsicsCalibration,
livePose -> deviceMotion. test_card_can_still_convert_carControlSP is replaced by test_car_interface_accepts_carControlSP:
card here hands the capnp reader straight to CarInterface.apply (no convert_carControlSP dataclass step exists).
"""
import builtins
import math

import numpy as np

from openpilot.cereal import custom
import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from opendbc.car.car_helpers import interfaces
from opendbc.car.honda.values import CAR as HONDA
from openpilot.common.params import Params
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.helpers import convert_to_capnp
from openpilot.selfdrive.controls.controlsd import Controls
from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import ENTRY_TIME
import itertools

SERVICES = ['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState', 'extrinsicsCalibration', 'deviceMotion',
            'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput', 'driverMonitoringState', 'onroadEvents',
            'driverAssistance', 'radarState', 'selfdriveStateSP']
SIDES = parameterized.expand([1, -1], names=["s"], ids=lambda s: "left" if s > 0 else "right")


class FakeSM:
  def __init__(self):
    self.data = {}
    for s in SERVICES:
      m = messaging.new_message(s, 0) if s == 'onroadEvents' else messaging.new_message(s)
      self.data[s] = getattr(m, s)
    self.valid = dict.fromkeys(SERVICES, True)
    self.valid['lateralManeuverPlan'] = False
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


class Rig:
  def __init__(self, mode: int):
    params = Params()
    car_name = HONDA.HONDA_ODYSSEY
    CarInterface = interfaces[car_name]
    CP = CarInterface.get_non_essential_params(car_name)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, car_name)
    assert CP.lateralTuning.which() == 'pid'
    params.put("CarParams", CP.to_bytes(), block=True)
    params.put("CarParamsSP", convert_to_capnp(CP_SP).to_bytes(), block=True)
    params.put("LatNudgeMode", mode, block=True)
    params.put("CurveExitPauseLateralControl", 1, block=True)
    self.CP, self.CP_SP = CP, CP_SP

    self.c = Controls()
    self.c.sm = FakeSM()
    self.c.pm = FakePM()
    assert self.c.curve_exit_pause_lateral.mode == mode
    self.VM = self.c.VM
    sm = self.c.sm
    sm['vehicleParameters'].stiffnessFactor = 1.0
    sm['vehicleParameters'].steerRatio = CP.steerRatio
    sm['selfdriveStateSP'].mads.available = True
    sm['selfdriveStateSP'].mads.active = True
    sm['selfdriveState'].enabled = True
    self.t = 0
    self.log = []

  def curvature_for(self, angle_deg: float, v: float) -> float:
    return -self.VM.calc_curvature(math.radians(angle_deg), v, 0.0)

  def step(self, angle, torque, plan_angle, v=10.0, rate=0.0, pressed=False, blinker=False):
    sm = self.c.sm
    self.t += 1
    sm.logMonoTime['carState'] = self.t * 10_000_000
    CS = sm['carState']
    CS.vEgo = v
    CS.steeringAngleDeg = angle
    CS.steeringTorque = torque
    CS.steeringRateDeg = rate
    CS.steeringPressed = pressed
    CS.leftBlinker = blinker
    CS.canValid = True
    sm['modelV2'].action.desiredCurvature = self.curvature_for(plan_angle, v)
    CC, lac_log = self.c.state_control()
    # carOutput echoes the command, as card does when nothing limits it
    sm['carOutput'].actuatorsOutput.torque = CC.actuators.torque
    self.c.publish(CC, lac_log)
    self.c.run_ext(sm, self.c.pm)
    ln = self.c.pm.sent['carControlSP'].carControlSP.latNudge
    rec = {'lat': CC.latActive, 'u': CC.actuators.torque, 'pid': lac_log.output, 'i': lac_log.i, 'des': lac_log.steeringAngleDesiredDeg,
               'mode': ln.mode, 'label': ln.label, 'pausedBy': str(ln.pausedBy), 'y': ln.yieldFrac, 'viol': ln.yieldViolations,
               'plan': ln.planAngleDeg, 'planValid': ln.planValid, 'before': ln.torqueBeforeYield}
    self.log.append(rec)
    return rec

  def settle_plan(self, angle, plan, n=300):
    """Hold a wheel angle until controlsd's curvature rate limit has let the plan reach `plan`."""
    r = None
    for _ in range(n):
      r = self.step(angle, 0.0, plan)
    return r


class approx:
  """Stand-in for pytest.approx(expected, abs=tol): this tree's runner has no pytest."""
  def __init__(self, expected, abs=1e-12):  # noqa: A002
    self.expected, self.tol = expected, abs

  def __eq__(self, other):
    return builtins.abs(other - self.expected) <= self.tol

  def __repr__(self):
    return f"{self.expected} +- {self.tol}"


NUDGE = {'torque': -1500.0, 'rate': -20.0}   # push toward centre on a (reported) unwinding wheel: the shipped pause's trigger


class TestControlsLatNudge(OpenpilotTestCase):
  @SIDES
  def test_plan_reaches_pause_logic_in_wheel_frame(self, s):
    r = Rig(1)
    rec = r.settle_plan(30.0 * s, 35.0 * s)
    assert rec['lat'] and rec['planValid']
    assert rec['plan'] == approx(35.0 * s, abs=0.5)
    assert rec['label']
    assert rec['u'] * s > 0.5          # PID is pushing into the turn (sign convention check)

  @SIDES
  def test_mode0_nudge_drops_lateral_like_shipped(self, s):
    r = Rig(0)
    r.settle_plan(30.0 * s, 35.0 * s)
    recs = [r.step(30.0 * s, NUDGE['torque'] * s, 35.0 * s, rate=NUDGE['rate'] * s) for _ in range(int(ENTRY_TIME / 0.01) + 2)]
    assert not recs[-1]['lat'] and recs[-1]['pausedBy'] == 'curveExit'
    assert all(x['y'] == 0.0 and x['u'] == x['before'] and not x['label'] and x['mode'] == 0 for x in r.log)

  @SIDES
  def test_mode1_nudge_keeps_lateral_and_torque(self, s):
    r = Rig(1)
    r.settle_plan(30.0 * s, 35.0 * s)
    recs = [r.step(30.0 * s, NUDGE['torque'] * s, 35.0 * s, rate=NUDGE['rate'] * s) for _ in range(100)]
    assert all(x['lat'] and x['pausedBy'] == 'none' for x in recs)
    assert all(x['u'] == x['before'] for x in recs)      # no yield below mode 3
    assert recs[-1]['u'] * s > 0.5

  @SIDES
  def test_mode3_nudge_yields_without_dropping(self, s):
    r = Rig(3)
    base = r.settle_plan(30.0 * s, 35.0 * s)
    recs = [r.step(30.0 * s, NUDGE['torque'] * s, 35.0 * s, rate=NUDGE['rate'] * s) for _ in range(110)]
    assert all(x['lat'] for x in recs)
    want_y = (1500 - 450) / 1500
    assert recs[-1]['y'] == approx(want_y, abs=0.02)
    assert recs[-1]['u'] * s == approx(recs[-1]['before'] * s - want_y, abs=0.03)
    assert all(abs(x['u']) <= abs(x['before']) + 1e-6 and x['u'] * x['before'] >= 0 for x in r.log)
    assert all(x['viol'] == 0 for x in r.log)
    # integrator is held while yielding (driver torque here is below the steeringPressed threshold on purpose)
    i_vals = [x['i'] for x in recs[30:]]
    assert max(i_vals) - min(i_vals) < 1e-6
    assert abs(recs[-1]['i'] - base['i']) < 0.05
    # driver lets go: the command comes back over ~1 s, not in one step
    back = [r.step(30.0 * s, 0.0, 35.0 * s) for _ in range(140)]
    du = np.abs(np.diff([x['u'] for x in [recs[-1]] + back]))
    assert du.max() < 0.02
    assert back[-1]['y'] == 0.0 and back[-1]['u'] == back[-1]['before']

  @SIDES
  def test_mode2_early_release_and_plan_goes_invalid(self, s):
    r = Rig(2)
    r.settle_plan(40.0 * s, 40.0 * s)
    # the model straightens out over 1 s; driver still holding the wheel at 40 deg with light into-turn torque
    recs = [r.step(40.0 * s, 300.0 * s, max(40.0 - 0.4 * k, 0.0) * s) for k in range(200)]
    first_off = next(i for i, x in enumerate(recs) if not x['lat'])
    assert recs[first_off]['pausedBy'] == 'earlyRelease'
    assert first_off >= 20                         # needed model + tracked plan history and the 0.1 s sustain
    nxt = recs[first_off + 1]
    assert not nxt['planValid'] and nxt['u'] == 0.0
    # driver keeps holding lightly into the turn (< RESUME_TORQUE): one release, grace, one resume -- no chatter
    lat = [x['lat'] for x in recs]
    assert sum(a != b for a, b in itertools.pairwise(lat)) == 2

  @SIDES
  def test_mode1_no_early_release(self, s):
    r = Rig(1)
    r.settle_plan(40.0 * s, 40.0 * s)
    assert all(r.step(40.0 * s, 300.0 * s, max(40.0 - 0.4 * k, 0.0) * s)['lat'] for k in range(200))

  @SIDES
  def test_mode2_reengage_in_a_curve_does_not_cycle(self, s):
    # control-safety review F1: wheel held at 35 deg at 15 m/s, model steady at straight, driver holding lightly.
    # Lateral is cycled off and on (the gesture, a blinker): the tracked plan slews from the wheel to the model
    # for well over 0.5 s at this speed. That slew must not release the rack again and again.
    r = Rig(2)
    for _ in range(100):
      r.step(35.0 * s, 250.0 * s, 0.0, v=15.0)
    r.c.sm['selfdriveStateSP'].mads.active = False
    for _ in range(50):
      r.step(35.0 * s, 250.0 * s, 0.0, v=15.0)
    r.c.sm['selfdriveStateSP'].mads.active = True
    recs = [r.step(35.0 * s, 250.0 * s, 0.0, v=15.0) for _ in range(1500)]
    lat = [x['lat'] for x in recs]
    assert sum(a != b for a, b in itertools.pairwise(lat)) == 0 and all(lat)
    assert not any(x['pausedBy'] == 'earlyRelease' for x in recs)

  def test_modes_0_and_1_identical_without_driver_torque(self):
    # a hands-off drive through a curve and back must not depend on the mode at all
    outs = []
    for mode in (0, 1, 2, 3):
      r = Rig(mode)
      seq = []
      for k in range(600):
        plan = 35.0 * math.sin(k / 600 * math.pi)
        wheel = 33.0 * math.sin(max(k - 15, 0) / 600 * math.pi)
        rec = r.step(wheel, 0.0, plan)
        seq.append((rec['lat'], rec['u']))
      outs.append(seq)
    assert outs[0] == outs[1] == outs[2] == outs[3]

  def test_mode0_wiring_is_inert(self):
    # random hands-on driving at mode 0: the yield passes the PID output through untouched, the integrator
    # hold is never asserted, no label, and the only pause reasons are the shipped ones
    rng = np.random.default_rng(7)
    r = Rig(0)
    angle, plan, tq = 0.0, 0.0, 0.0
    seen = set()
    for k in range(6000):
      if k % 200 == 0:
        tgt = rng.uniform(-60, 60)
        push = rng.choice([0.0, 0.0, -1.0, 1.0]) * rng.uniform(300, 2500)
      plan += float(np.clip(tgt - plan, -0.4, 0.4))
      tq = push * np.sign(angle if angle else 1.0) * -1.0 if push else 0.0
      angle += float(np.clip(plan - angle, -0.3, 0.3)) - (0.25 * np.sign(angle) if push > 0 else 0.0)
      rate = -20.0 * np.sign(angle) if push > 0 else 0.0
      rec = r.step(float(angle), float(tq), float(plan), rate=float(rate))
      assert rec['u'] == rec['before'] and rec['y'] == 0.0 and not rec['label'] and rec['mode'] == 0
      assert not r.c.lat_integrator_hold()
      assert rec['pausedBy'] in ('none', 'curveExit', 'sharpTurn', 'blinker')
      seen.add(rec['pausedBy'])
    assert 'curveExit' in seen and 'none' in seen      # the scenario actually exercised the pause

  def test_car_interface_accepts_carControlSP(self):
    # card hands every published carControlSP (as read off the socket) to CarInterface.apply; a log-only field
    # the car interface does not know must not break that (it would take card down on every drive)
    r = Rig(3)
    r.settle_plan(30.0, 35.0, n=50)
    dat = r.c.pm.sent['carControlSP']
    cc_sp = messaging.log_from_bytes(dat.to_bytes()).carControlSP
    assert cc_sp.latNudge.mode == 3
    CI = interfaces[HONDA.HONDA_ODYSSEY](r.CP, r.CP_SP)
    CI.update([])                       # one (empty) CAN pass so CarState has its fields, as card does before any apply
    CC = car.CarControl.new_message(latActive=True, enabled=True)
    CC.actuators.torque = 0.5
    _, can_sends = CI.apply(CC.as_reader(), cc_sp, 0)
    assert len(can_sends) > 0

  def test_logged_mode_is_zero_when_pause_disabled(self):
    r = Rig(3)
    r.c.curve_exit_pause_lateral.enabled = False
    recs = [r.step(30.0, -1500.0, 35.0, rate=-20.0) for _ in range(100)]
    assert all(x['mode'] == 0 and x['y'] == 0.0 and x['u'] == x['before'] and x['lat'] for x in recs)

  @SIDES
  def test_integrator_is_held_while_yielding(self, s):
    # unsaturated PID (0.5 deg of error), driver pushing above the yield onset but below steeringPressed (1200)
    def run(hold: bool):
      r = Rig(3)
      if not hold:
        r.c.lat_integrator_hold = lambda: False
      r.settle_plan(30.0 * s, 30.5 * s, n=100)
      i0 = r.log[-1]['i']
      for _ in range(200):
        rec = r.step(30.0 * s, -1000.0 * s, 30.5 * s)
      assert rec['y'] > 0.2 and abs(rec['before']) < 0.99
      return abs(rec['i'] - i0)
    assert run(True) < 1e-3         # one cycle of integration: the hold uses the previous cycle's yield
    assert run(False) > 0.05        # without the hold the integrator winds against the driver

  @SIDES
  def test_plan_is_in_the_offset_free_frame(self, s):
    r = Rig(1)
    r.c.sm['vehicleParameters'].angleOffsetDeg = 3.0
    for _ in range(300):
      rec = r.step(30.0 * s + 3.0, 0.0, 35.0 * s)      # raw wheel reads 3 deg high; true angle 30
    assert rec['plan'] == approx(rec['des'] - 3.0, abs=1e-4)
    assert rec['plan'] == approx(35.0 * s, abs=0.5) and rec['label']

  def test_blinker_pause_is_logged_and_clears_history(self):
    r = Rig(2)
    r.c.blinker_pause_lateral.enabled = True
    r.c.blinker_pause_lateral.min_speed = 100.0
    r.settle_plan(30.0, 30.0, n=100)
    assert len(r.c.curve_exit_pause_lateral._torque_hist) > 0
    rec = r.step(30.0, 0.0, 30.0, blinker=True)
    assert not rec['lat'] and rec['pausedBy'] == 'blinker'      # the reason behind THIS cycle's latActive
    assert len(r.c.curve_exit_pause_lateral._torque_hist) == 0 and r.c.curve_exit_pause_lateral.plan_active_time == 0.0

  def test_log_roundtrip(self):
    r = Rig(3)
    r.settle_plan(30.0, 35.0, n=50)
    dat = r.c.pm.sent['carControlSP']
    back = messaging.log_from_bytes(dat.to_bytes()).carControlSP.latNudge
    assert back.mode == 3 and back.planValid and back.pausedBy == custom.CarControlSP.LatNudge.PausedBy.none
