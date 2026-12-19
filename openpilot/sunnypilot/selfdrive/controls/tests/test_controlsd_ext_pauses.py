"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Wiring of the Odyssey fork's lateral pauses into ControlsExt.get_lat_active (the module tests exercise the pause
classes alone and pass with the hook deleted).
"""
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import ControlsExt
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import CurveExitPauseLateral, ENTRY_TIME
from openpilot.sunnypilot.selfdrive.controls.lib.lat_nudge_yield import LatNudgeYield
from openpilot.sunnypilot.selfdrive.controls.lib.sharp_turn_pause_lateral import SharpTurnPauseLateral
from openpilot.sunnypilot.selfdrive.controls.lib.sharp_turn_pause_lateral import ENTRY_TIME as SHARP_ENTRY_TIME


class _SM(dict):
  def __init__(self, cs, mads_active=True):
    super().__init__()
    self['carState'] = cs
    self['vehicleParameters'] = SimpleNamespace(angleOffsetDeg=0.0)
    self['selfdriveStateSP'] = SimpleNamespace(mads=SimpleNamespace(available=True, active=mads_active))
    self['selfdriveState'] = SimpleNamespace(active=mads_active)
    self.logMonoTime = {'carState': 0}


def make_ext(curve_exit=True, sharp_turn=True):
  ext = ControlsExt.__new__(ControlsExt)
  ext.blinker_pause_lateral = BlinkerPauseLateral()
  ext.blinker_pause_lateral.enabled = False
  ext.curve_exit_pause_lateral = CurveExitPauseLateral()
  ext.curve_exit_pause_lateral.enabled = curve_exit
  ext.sharp_turn_pause_lateral = SharpTurnPauseLateral()
  ext.sharp_turn_pause_lateral.enabled = sharp_turn
  ext.lat_active = False
  # state ControlsExt.__init__ sets for LatNudgeMode (no VM here, so the model-angle input reads as unavailable)
  ext.lat_nudge_yield = LatNudgeYield()
  ext.lat_plan_angle_deg = 0.0
  ext.lat_plan_valid = False
  ext.lat_paused_by = 'none'
  ext.lat_mode_used = 0
  ext.lat_torque_before_yield = 0.0
  return ext


def exit_fight_cs():
  cs = car.CarState.new_message()
  cs.vEgo = 10.0
  cs.steeringAngleDeg = 30.0
  cs.steeringTorque = -1500
  cs.steeringRateDeg = -20.0
  return cs


class TestControlsExtCurveExitPause(OpenpilotTestCase):
  def _run(self, ext, cs, n):
    sm = _SM(cs)
    out = None
    for i in range(n):
      sm.logMonoTime['carState'] = i + 1
      out = ext.get_lat_active(sm)
    return out

  def test_curve_exit_drops_lateral(self):
    ext = make_ext()
    assert self._run(ext, exit_fight_cs(), int(ENTRY_TIME / 0.01) + 2) is False
    assert ext.lat_active is False

  def test_disabled_pause_leaves_mads_in_charge(self):
    ext = make_ext(curve_exit=False, sharp_turn=False)
    assert self._run(ext, exit_fight_cs(), 100) is True

  def test_no_trigger_leaves_mads_in_charge(self):
    ext = make_ext()
    cs = car.CarState.new_message()
    cs.vEgo = 10.0
    assert self._run(ext, cs, 100) is True


def parking_cs():
  cs = car.CarState.new_message()
  cs.vEgo = 3.0
  cs.steeringAngleDeg = 300.0
  cs.steeringTorque = 1200
  return cs


class TestControlsExtSharpTurnPause(OpenpilotTestCase):
  def _run(self, ext, cs, n):
    sm = _SM(cs)
    out = None
    for i in range(n):
      sm.logMonoTime['carState'] = i + 1
      out = ext.get_lat_active(sm)
    return out

  def test_sharp_turn_drops_lateral(self):
    ext = make_ext()
    assert self._run(ext, parking_cs(), int(SHARP_ENTRY_TIME / 0.01) + 2) is False

  def test_disabled_pause_leaves_mads_in_charge(self):
    ext = make_ext(curve_exit=False, sharp_turn=False)
    assert self._run(ext, parking_cs(), 100) is True
