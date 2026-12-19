"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The LatNudgeGesture line in selfdrived.py, on a real SelfdriveD. test_lat_nudge_gesture.py (ported from the Odyssey
fork) tests the module alone and passes with that line deleted; the fork had no wiring test for it.
"""
import copy
import time

from opendbc.car import gen_empty_fingerprint
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase

EventNameSP = custom.OnroadEventSP.EventName
ButtonType = car.CarState.ButtonEvent.Type


def _selfdrived():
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
  params.put("LatNudgeMode", 1, block=True)
  sd = SelfdriveD()
  sd.initialized = True
  return sd, params


def _lkas_press():
  CS = car.CarState.new_message(vEgo=20., canValid=True)
  be = CS.init('buttonEvents', 1)[0]
  be.type = ButtonType.lkas
  be.pressed = True
  return CS.as_reader()


class TestLatNudgeGestureInSelfdrived(OpenpilotTestCase):
  def test_four_lkas_presses_step_the_mode(self):
    sd, params = _selfdrived()
    seen = []
    for _ in range(4):
      sd.sm.update(0)
      sd.update_events(_lkas_press())
      seen.append(EventNameSP.latNudgeMode2 in sd.events_sp.names)
    assert seen == [False, False, False, True]
    for _ in range(200):                       # Params.put is asynchronous
      if params.get("LatNudgeMode", return_default=True) == 2:
        break
      time.sleep(0.01)
    assert params.get("LatNudgeMode", return_default=True) == 2
