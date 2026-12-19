"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Lateral-only (MADS) engagement below the longitudinal minimum engage speed (Odyssey fork 09c981f33f).

belowEngageSpeed is the ACC engage floor (Honda Nidec pcmCruise: minEnableSpeed 25.51 mph, added by
selfdrive/car/car_events.py for Honda whenever vEgo < minEnableSpeed). It must not veto an LKAS-button
lateral engagement, but it must still block a longitudinal (pcmEnable / buttonEnable) engagement.
"""
from openpilot.cereal import log, custom
from opendbc.car import structs
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName
ButtonType = structs.CarState.ButtonEvent.Type
SafetyModel = structs.CarParams.SafetyModel

V_BELOW_ENGAGE = 8.0  # m/s (~18 mph), under the Nidec 25.51 mph floor


def _cs(lkas=False, v_ego=V_BELOW_ENGAGE):
  cs = structs.CarState()
  cs.vEgo = v_ego
  cs.cruiseState.available = True
  if lkas:
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=ButtonType.lkas, pressed=True)]
  return cs


def _mads(mocker):
  sd = mocker.MagicMock()
  sd.CP = structs.CarParams()
  sd.CP.brand = "honda"
  sd.CP.pcmCruise = True
  sd.CP_SP = structs.CarParamsSP()
  sd.params = mocker.MagicMock()
  sd.params.get_bool = mocker.MagicMock(side_effect=lambda k: {
    "Mads": True, "MadsMainCruiseAllowed": False, "DisengageOnAccelerator": True, "MadsUnifiedEngagementMode": True,
  }.get(k, False))
  sd.params.get = mocker.MagicMock(return_value=MadsSteeringModeOnBrake.REMAIN_ACTIVE)
  sd.events = Events()
  sd.events_sp = EventsSP()
  sd.enabled = False
  sd.enabled_prev = False
  sd.initialized = True
  sd.CS_prev = _cs()
  ps = mocker.MagicMock()
  ps.controlsAllowedLateral = True
  ps.safetyModel = SafetyModel.hondaNidec
  sd.sm = {'pandaStates': [ps]}
  sd.state_machine = mocker.MagicMock()
  sd.state_machine.current_alert_types = []
  mads = ModularAssistiveDrivingSystem(sd)
  mads.enabled_toggle = True
  return mads, sd


class TestMadsLowSpeedEngage(OpenpilotTestCase):
  def test_lkas_engages_below_engage_speed(self, mocker):
    mads, sd = _mads(mocker)
    sd.events.add(EventName.belowEngageSpeed)  # what car_events adds for a Nidec Honda below 25.51 mph
    mads.update(_cs(lkas=True))
    assert mads.enabled
    assert mads.state_machine.state != State.disabled

  def test_lkas_engages_above_engage_speed(self, mocker):
    # control arm: same path without the event
    mads, _sd = _mads(mocker)
    mads.update(_cs(lkas=True, v_ego=20.0))
    assert mads.enabled

  def test_below_engage_speed_still_blocks_a_longitudinal_enable(self, mocker):
    mads, sd = _mads(mocker)
    sd.events.add(EventName.belowEngageSpeed)
    sd.events.add(EventName.pcmEnable)
    mads.update(_cs())
    assert sd.events.has(EventName.belowEngageSpeed)
