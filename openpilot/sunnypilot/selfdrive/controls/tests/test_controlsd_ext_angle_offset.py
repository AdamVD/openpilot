"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The curve-exit pause and the LatNudgeMode yield work on the OFFSET-CORRECTED wheel angle
(carState.steeringAngleDeg - vehicleParameters.angleOffsetDeg). Every other test feeds angleOffsetDeg = 0, so replacing
the offset by 0 in either path (a wrong-producer mutation) went undetected. These tests feed a non-zero offset whose
presence changes the outcome.
"""
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import ENTRY_ANGLE, ENTRY_TIME, KEEP_ANGLE
from openpilot.sunnypilot.selfdrive.controls.tests.test_controlsd_ext_pauses import _SM, make_ext


def fight_cs(angle_deg: float, torque: float, rate: float) -> car.CarState:
  cs = car.CarState.new_message()
  cs.vEgo = 10.0
  cs.steeringAngleDeg = angle_deg
  cs.steeringTorque = torque
  cs.steeringRateDeg = rate
  return cs


class TestCurveExitUsesAngleOffset(OpenpilotTestCase):
  def _run(self, cs, offset, n=int(ENTRY_TIME / 0.01) + 20):
    ext = make_ext(sharp_turn=False)
    sm = _SM(cs)
    sm['vehicleParameters'] = SimpleNamespace(angleOffsetDeg=offset)
    out = None
    for i in range(n):
      sm.logMonoTime['carState'] = i + 1
      out = ext.get_lat_active(sm)
    return out, ext

  def test_offset_is_passed_to_the_pause(self):
    ext = make_ext(sharp_turn=False)
    seen = []
    orig = ext.curve_exit_pause_lateral.update
    ext.curve_exit_pause_lateral.update = lambda CS, off, *a, **k: seen.append(off) or orig(CS, off, *a, **k)
    sm = _SM(fight_cs(30.0, -1500, -20.0))
    sm['vehicleParameters'] = SimpleNamespace(angleOffsetDeg=7.25)
    ext.get_lat_active(sm)
    assert seen == [7.25]

  def test_raw_angle_past_entry_but_wheel_frame_below_does_not_pause(self):
    # raw 30 deg, offset 25 -> 5 deg offset-corrected: below ENTRY_ANGLE, no exit fight, lateral stays on
    assert 30.0 - 25.0 < ENTRY_ANGLE < 30.0
    out, ext = self._run(fight_cs(30.0, -1500, -20.0), 25.0)
    assert out is True
    assert ext.curve_exit_pause_lateral.paused is False

  def test_raw_angle_below_entry_but_wheel_frame_past_does_pause(self):
    # raw 8 deg, offset -6 -> 14 deg offset-corrected: an exit fight, lateral drops
    assert 8.0 < ENTRY_ANGLE < 8.0 + 6.0
    out, ext = self._run(fight_cs(8.0, -1500, -20.0), -6.0)
    assert out is False
    assert ext.curve_exit_pause_lateral.paused is True


class TestNudgeYieldUsesAngleOffset(OpenpilotTestCase):
  def _ext(self):
    ext = make_ext(sharp_turn=False)
    pause = ext.curve_exit_pause_lateral
    pause.mode = 3
    pause.label = True   # the plan still wants the turn: an outward push is a nudge, the mode-3 yield applies
    return ext

  def _sm(self, angle, torque, offset):
    sm = _SM(fight_cs(angle, torque, 0.0))
    sm['vehicleParameters'] = SimpleNamespace(angleOffsetDeg=offset)
    return sm

  def test_offset_corrected_angle_is_passed_to_the_yield(self):
    ext = self._ext()
    seen = []
    orig = ext.lat_nudge_yield.update
    ext.lat_nudge_yield.update = lambda mode, la, label, u, angle, *a: seen.append(angle) or orig(mode, la, label, u, angle, *a)
    ext.apply_lat_nudge_yield(self._sm(20.0, 0.0, 7.25), True, 0.3)
    assert seen == [20.0 - 7.25]

  def test_yield_follows_the_wheel_frame_side(self):
    # raw +3 deg, offset +13 -> wheel at -10 deg (a right turn); command -0.5 is into that turn; the driver pushes left
    # (+2000), i.e. toward centre, so the yield must thin the command. With the raw angle (+3, left of centre and under
    # KEEP_ANGLE) there is no yield at all.
    assert abs(3.0) < KEEP_ANGLE < abs(3.0 - 13.0)
    ext = self._ext()
    sm = self._sm(3.0, 2000.0, 13.0)
    out = None
    for _ in range(100):
      out = ext.apply_lat_nudge_yield(sm, True, -0.5)
    assert ext.lat_nudge_yield.y > 0.5
    assert -0.5 < out <= 0.0   # the into-turn command is thinned (fully removed once y reaches it)
