"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import pytest

from cereal import car

from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import (
  CurveExitPauseLateral, sanitize_mode, ENTRY_TIME, RELEASE_GRACE, KEEP_ANGLE, PLAN_RATE_WINDOW)

DT = 0.01
SIDES = pytest.mark.parametrize("s", [1, -1], ids=["left", "right"])


class Rig:
  def __init__(self, mode: int):
    self.p = CurveExitPauseLateral(dt=DT)
    self.p.enabled = True
    self.p.mode = mode
    self.frame = 0
    self.CS = car.CarState.new_message()

  def step(self, angle, torque, rate=0.0, plan=0.0, plan_valid=True, n=1, v=10.0, d_angle=0.0, d_plan=0.0):
    """n control cycles. d_angle / d_plan are deg/s ramps applied each cycle (for backward-difference rates).
    Returns (last decision, True if paused at any cycle, final angle, final plan)."""
    out, ever = False, False
    for _ in range(n):
      self.frame += 1
      self.CS.vEgo = v
      self.CS.steeringAngleDeg = angle
      self.CS.steeringTorque = torque
      self.CS.steeringRateDeg = rate if d_angle == 0.0 else d_angle
      out = self.p.update(self.CS, 0.0, self.frame, plan, plan_valid)
      ever = ever or out
      angle += d_angle * DT
      plan += d_plan * DT
    return out, ever, angle, plan

  def pause_by_exit(self, s):
    """Driver-forced pause with no plan (shipped path)."""
    out, *_ = self.step(30.0 * s, -1500 * s, -20.0 * s, plan_valid=False, n=int(ENTRY_TIME / DT) + 2)
    assert out
    return out


def arm_frames():
  return int(ENTRY_TIME / DT) + 2


class TestLabelAndArming:
  @SIDES
  def test_mode0_ignores_plan(self, s):
    r = Rig(0)
    # shipped firing input; plan 3 deg further into the turn and steady (a nudge by the label)
    out, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, n=arm_frames())
    assert out
    assert not r.p.label

  @SIDES
  def test_mode1_nudge_does_not_pause(self, s):
    r = Rig(1)
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, n=300)
    assert not ever
    assert r.p.label

  @SIDES
  def test_mode1_real_exit_still_pauses(self, s):
    r = Rig(1)
    # plan 8 deg inside the wheel and running to centre at 40 deg/s: a real exit
    _, ever, *_ = r.step(40.0 * s, -1500 * s, -20.0 * s, plan=32.0 * s, d_plan=-40.0 * s, n=arm_frames() + 25)
    assert ever
    assert r.p.entered_by == 'curveExit'

  @SIDES
  def test_mode1_plan_ahead_but_unwinding_fast_still_pauses(self, s):
    r = Rig(1)
    # plan is beyond the wheel but leaving the turn quickly -> not a nudge
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=45.0 * s, d_plan=-30.0 * s, n=arm_frames() + 25)
    assert ever

  @SIDES
  def test_mode1_plan_invalid_is_shipped(self, s):
    r = Rig(1)
    out, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, plan_valid=False, n=int(ENTRY_TIME / DT) - 1)
    assert not out
    out, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, plan_valid=False, n=1)
    assert out          # exactly the shipped frame count (ENTRY_TIME / DT cycles)
    assert not r.p.label

  @SIDES
  def test_label_needs_full_plan_history(self, s):
    r = Rig(1)
    r.step(30.0 * s, 0, plan=33.0 * s, n=int(PLAN_RATE_WINDOW / DT))
    assert not r.p.label
    r.step(30.0 * s, 0, plan=33.0 * s, n=1)
    assert r.p.label
    r.step(30.0 * s, 0, plan=33.0 * s, plan_valid=False, n=1)   # lateral dropped: history is discarded
    assert not r.p.label
    r.step(30.0 * s, 0, plan=33.0 * s, n=int(PLAN_RATE_WINDOW / DT))
    assert not r.p.label


class TestResume:
  @SIDES
  def test_mode0_resume_is_instant(self, s):
    r = Rig(0)
    r.pause_by_exit(s)
    out, *_ = r.step(25.0 * s, 600 * s)
    assert not out

  @SIDES
  def test_mode1_resume_needs_sustain(self, s):
    r = Rig(1)
    r.pause_by_exit(s)
    out, *_ = r.step(25.0 * s, 600 * s, n=14)
    assert out
    out, *_ = r.step(25.0 * s, 600 * s, n=2)
    assert not out

  @SIDES
  def test_mode1_resume_sustain_resets_on_dip(self, s):
    r = Rig(1)
    r.pause_by_exit(s)
    for _ in range(5):
      out, *_ = r.step(25.0 * s, 600 * s, n=10)
      assert out
      out, *_ = r.step(25.0 * s, 300 * s, n=1)   # dips under RESUME_TORQUE: timer restarts
      assert out

  @SIDES
  def test_mode1_no_resume_while_unwinding(self, s):
    r = Rig(1)
    r.pause_by_exit(s)
    # driver retards a free return: into-turn torque on a wheel unwinding at 30 deg/s
    _, _, angle, _ = r.step(60.0 * s, 600 * s, d_angle=-30.0 * s, n=50)
    assert r.p.paused
    # the wheel stops and the driver still holds into the turn -> they want the curve back
    out, *_ = r.step(angle, 600 * s, n=30)
    assert not out

  @SIDES
  def test_mode1_grace_still_ends_pause(self, s):
    r = Rig(1)
    r.pause_by_exit(s)
    out, *_ = r.step(20.0 * s, 0, n=int(RELEASE_GRACE / DT) - 2)
    assert out
    out, *_ = r.step(20.0 * s, 0, n=5)
    assert not out


class TestEarlyRelease:
  def _release_case(self, r, s, torque, n=60):
    # wheel held at 40 deg by the driver, plan 10 deg inside and leaving the turn at 40 deg/s
    return r.step(40.0 * s, torque * s, plan=30.0 * s, d_plan=-40.0 * s, n=n)

  @SIDES
  def test_mode2_early_release_fires(self, s):
    r = Rig(2)
    _, ever, *_ = self._release_case(r, s, 300, n=35)
    assert ever
    assert r.p.entered_by == 'earlyRelease'

  @SIDES
  def test_mode2_release_needs_plan_history_and_sustain(self, s):
    r = Rig(2)
    _, ever, *_ = self._release_case(r, s, 300, n=29)
    assert not ever
    _, ever, *_ = self._release_case(Rig(2), s, 300, n=31)
    assert ever

  @SIDES
  def test_mode2_hands_off_never_releases(self, s):
    r = Rig(2)
    _, ever, *_ = self._release_case(r, s, 50, n=60)
    assert not ever

  @SIDES
  def test_mode1_does_not_early_release(self, s):
    r = Rig(1)
    _, ever, *_ = self._release_case(r, s, 300, n=60)
    assert not ever

  @SIDES
  def test_mode2_no_release_small_angle_or_fast(self, s):
    r = Rig(2)
    _, ever, *_ = r.step(25.0 * s, 300 * s, plan=15.0 * s, d_plan=-40.0 * s, n=30)
    assert not ever
    r = Rig(2)
    _, ever, *_ = r.step(40.0 * s, 300 * s, plan=30.0 * s, d_plan=-40.0 * s, n=60, v=20.0)
    assert not ever

  @SIDES
  def test_mode2_no_release_when_plan_holds_turn(self, s):
    r = Rig(2)
    _, ever, *_ = r.step(40.0 * s, 300 * s, plan=30.0 * s, n=100)   # plan inside the wheel but steady
    assert not ever

  @SIDES
  def test_mode2_no_release_when_plan_invalid(self, s):
    r = Rig(2)
    _, ever, *_ = r.step(40.0 * s, 300 * s, plan=30.0 * s, d_plan=-40.0 * s, plan_valid=False, n=60)
    assert not ever

  @SIDES
  def test_mode2_release_then_hold_resumes(self, s):
    r = Rig(2)
    self._release_case(r, s, 300, n=35)
    assert r.p.paused
    # plan is invalid while paused; driver keeps holding the wheel still, into the turn, > RESUME_TORQUE
    out, *_ = r.step(40.0 * s, 600 * s, plan_valid=False, n=20)
    assert not out

  @SIDES
  def test_mode2_release_free_return_ends_by_grace(self, s):
    r = Rig(2)
    self._release_case(r, s, 300, n=35)
    assert r.p.paused
    # hands light, wheel self-returns at 30 deg/s (40 -> ~5 deg); pause lasts the grace, then lateral comes back
    out, _, angle, _ = r.step(40.0 * s, 150 * s, plan_valid=False, d_angle=-30.0 * s, n=int(RELEASE_GRACE / DT) - 10)
    assert out
    out, *_ = r.step(angle, 0, plan_valid=False, n=12)
    assert not out


class TestRobustness:
  def test_sanitize_mode(self):
    for raw, want in [(None, 0), ("7", 0), (-1, 0), (4, 0), ("x", 0), (b"2", 2), ("3", 3), (2.0, 2), (2.5, 0),
                      (True, 0), (0, 0), (1, 1), (3, 3), ("", 0), ([1], 0), (b"\xff", 0)]:
      assert sanitize_mode(raw) == want, raw

  @SIDES
  def test_mode_switch_mid_pause(self, s):
    r = Rig(2)
    r.step(40.0 * s, 300 * s, plan=30.0 * s, d_plan=-40.0 * s, n=35)
    assert r.p.paused
    r.p.mode = 0
    out, *_ = r.step(40.0 * s, 0, plan_valid=False, n=int(RELEASE_GRACE / DT) + 2)
    assert not out
    assert r.p.entered_by == 'none'
    # and mode 0 into-turn resume is instant again
    r.pause_by_exit(s)
    out, *_ = r.step(25.0 * s, 600 * s)
    assert not out

  @SIDES
  def test_mode_switch_up_mid_pause(self, s):
    r = Rig(0)
    r.pause_by_exit(s)
    r.p.mode = 3
    out, *_ = r.step(20.0 * s, 0, plan_valid=False, n=int(RELEASE_GRACE / DT) + 2)
    assert not out

  @SIDES
  def test_zero_crossing_while_paused(self, s):
    r = Rig(2)
    r.pause_by_exit(s)
    # wheel runs through centre to the other side with the driver's torque following it
    _, _, angle, _ = r.step(15.0 * s, -400 * s, plan_valid=False, d_angle=-50.0 * s, n=40)
    assert abs(angle) < KEEP_ANGLE + 2
    out, *_ = r.step(angle, -400 * s, plan_valid=False, n=int(RELEASE_GRACE / DT) + 30)
    assert not out

  @SIDES
  def test_disable_clears_everything(self, s):
    r = Rig(2)
    r.step(40.0 * s, 300 * s, plan=30.0 * s, d_plan=-40.0 * s, n=35)
    assert r.p.paused
    r.p.enabled = False
    out, *_ = r.step(40.0 * s, 300 * s, plan=30.0 * s)
    assert not out and r.p.entered_by == 'none' and r.p.release_timer == 0.0 and not r.p.label

  @SIDES
  def test_same_frame_double_call(self, s):
    r = Rig(2)
    for i in range(60):
      r.frame += 1
      r.CS.vEgo = 10.0
      r.CS.steeringAngleDeg = 40.0 * s
      r.CS.steeringTorque = 300 * s
      plan = (30.0 - 0.4 * i) * s
      a = r.p.update(r.CS, 0.0, r.frame, plan, True)
      t = (r.p.release_timer, r.p.entry_timer, len(r.p._plan_hist))
      b = r.p.update(r.CS, 0.0, r.frame, plan, True)
      assert a == b and t == (r.p.release_timer, r.p.entry_timer, len(r.p._plan_hist))
    assert r.p.paused

  def test_params_garbage_reads_as_mode0(self):
    p = CurveExitPauseLateral(dt=DT)

    class Boom:
      def get_bool(self, k):
        return True

      def get(self, k, **kw):
        raise RuntimeError("no such key")
    p.params = Boom()
    p.mode = 3
    p.get_params()
    assert p.mode == 0 and p.enabled
