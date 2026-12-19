"""
SteerSaturatedMinSpeed (Odyssey fork a258e6cfb6, steering part only): below this speed (mph, or km/h when metric) the
"Take Control" steer-saturation warning is not raised. Run on a real SelfdriveD.
"""
import copy
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase

EventName = log.OnroadEvent.EventName


def _selfdrived(min_speed=None, metric=False):
  from openpilot.selfdrive.car.helpers import convert_to_capnp
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

  CarInterface = interfaces['HONDA_ODYSSEY']
  fingerprint = gen_empty_fingerprint()
  fingerprint[0][0x1a3] = 8
  CP = CarInterface.get_params('HONDA_ODYSSEY', fingerprint, [], False, False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, 'HONDA_ODYSSEY', fingerprint, [], False, False, docs=False)
  params = Params()
  params.put("CarParams", CP.to_bytes(), block=True)
  params.put("CarParamsSP", convert_to_capnp(copy.deepcopy(CP_SP)).to_bytes(), block=True)
  params.put_bool("IsMetric", metric, block=True)
  if min_speed is not None:
    params.put("SteerSaturatedMinSpeed", min_speed, block=True)
  sd = SelfdriveD()
  sd.initialized = True
  sd.last_steering_pressed_frame = -10**6    # else "steering pressed in the last 2 s" holds the warning off for frames < 200
  return sd


def _saturated_at(sd, v_ego):
  pm = messaging.PubMaster(['controlsState', 'modelV2'])
  seen = None
  for _ in range(30):
    cs_msg = messaging.new_message('controlsState')
    cs_msg.controlsState.curvature = 0.0
    pid = cs_msg.controlsState.lateralControlState.init('pidState')
    pid.active = True
    pid.saturated = True
    md = messaging.new_message('modelV2')
    md.modelV2.action.desiredCurvature = 0.01   # 2-6 m/s^2 desired at these speeds, none delivered
    pm.send('controlsState', cs_msg)
    pm.send('modelV2', md)
    time.sleep(0.01)
    sd.sm.update(0)
    if sd.sm['controlsState'].lateralControlState.which() != 'pidState' or not sd.sm['controlsState'].lateralControlState.pidState.active:
      continue
    sd.update_events(car.CarState.new_message(vEgo=v_ego, canValid=True).as_reader())
    seen = sd.events.has(EventName.steerSaturated)
  assert seen is not None, "controlsState never arrived"
  return seen


class TestSteerSaturatedMinSpeed(OpenpilotTestCase):
  def test_default_is_50_mph(self):
    assert Params().get_default_value("SteerSaturatedMinSpeed") == 50

  def test_suppressed_below_default(self):
    sd = _selfdrived()
    assert _saturated_at(sd, 45 * CV.MPH_TO_MS) is False

  def test_raised_above_default(self):
    sd = _selfdrived()
    assert _saturated_at(sd, 55 * CV.MPH_TO_MS) is True

  def test_param_moves_the_threshold(self):
    sd = _selfdrived(min_speed=30)
    assert _saturated_at(sd, 35 * CV.MPH_TO_MS) is True

  def test_metric_units(self):
    sd = _selfdrived(min_speed=50, metric=True)       # 50 km/h
    assert _saturated_at(sd, 45 * CV.KPH_TO_MS) is False
    assert _saturated_at(sd, 55 * CV.KPH_TO_MS) is True

  def test_zero_is_the_base_behaviour(self):
    sd = _selfdrived(min_speed=0)                     # off: vEgo >= 0 always holds, so the base condition alone decides
    assert _saturated_at(sd, 12.0) is True             # 27 mph: suppressed at the default 50, raised with 0 as on base
