"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ported from the Odyssey fork (e70e02f9c2, sunnypilot/selfdrive/controls/lib/tests/test_lat_nudge_modes.py),
converted from pytest to OpenpilotTestCase.
"""
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase

from opendbc.car.structs import car

from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import (
  CurveExitPauseLateral, sanitize_mode, ENTRY_TIME, RELEASE_GRACE, KEEP_ANGLE, PLAN_RATE_WINDOW, RELEASE_MIN_ACTIVE, RELEASE_TIME, LABEL_MAX_GAP,
  LABEL_MAX_HOLD, HANDS_ON_WINDOW, CATCH_MIN_TIME, RELEASE_REARM, RESUME_TIME)

DT = 0.01
SIDES = parameterized.expand([1, -1], names=["s"], ids=lambda s: "left" if s > 0 else "right")


class Rig:
  def __init__(self, mode: int):
    self.p = CurveExitPauseLateral(dt=DT)
    self.p.enabled = True
    self.p.mode = mode
    self.frame = 0
    self.CS = car.CarState.new_message()

  def step(self, angle, torque, rate=0.0, plan=0.0, plan_valid=True, n=1, v=10.0, d_angle=0.0, d_plan=0.0, model='plan'):
    """n control cycles. d_angle / d_plan are deg/s ramps applied each cycle (for backward-difference rates).
    model: the model's own (unslewed) angle; by default it equals the tracked plan. None = not available.
    Returns (last decision, True if paused at any cycle, final angle, final plan)."""
    out, ever = False, False
    for _ in range(n):
      self.frame += 1
      self.CS.vEgo = v
      self.CS.steeringAngleDeg = angle
      self.CS.steeringTorque = torque
      self.CS.steeringRateDeg = rate if d_angle == 0.0 else d_angle
      out = self.p.update(self.CS, 0.0, self.frame, plan, plan_valid, plan if model == 'plan' else model)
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


class TestLabelAndArming(OpenpilotTestCase):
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
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, n=100)
    assert not ever
    assert r.p.label

  @SIDES
  def test_mode1_veto_is_time_bounded(self, s):
    # a push the shipped rule calls an exit, sustained without a break: vetoed for LABEL_MAX_HOLD, then honoured
    r = Rig(1)
    n_hold = int((ENTRY_TIME + LABEL_MAX_HOLD) / DT)
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, n=n_hold - 2)
    assert not ever
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, n=5)
    assert ever and r.p.entered_by == 'curveExit'

  @SIDES
  def test_mode1_repeated_nudges_never_pause(self, s):
    # the complaint: nudge, relax, nudge again. Each one gets the full veto; mode 0 drops out on every one.
    r1, r0 = Rig(1), Rig(0)
    ever1 = drops0 = 0
    for _ in range(8):
      for r in (r1, r0):
        _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, n=80)
        if r is r1:
          ever1 += ever
        else:
          drops0 += ever
      for r in (r1, r0):
        r.step(30.0 * s, 0, 0.0, plan=33.0 * s, plan_valid=not r.p.paused, n=int(RELEASE_GRACE / DT) + 30)
    assert ever1 == 0 and drops0 == 8

  @SIDES
  def test_mode1_label_flicker_does_not_drop(self, s):
    r = Rig(1)
    r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, n=50)
    # plan dips just inside the wheel for 5 frames (label false), then back
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=29.5 * s, n=5)
    assert not ever
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=33.0 * s, n=30)
    assert not ever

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
  def test_mode1_driver_far_outside_plan_is_an_exit(self, s):
    # ramp fork: the model keeps the turn, the driver steers out of it. Once the wheel is more than
    # LABEL_MAX_GAP outside the plan the push is no longer a nudge and the shipped pause applies again.
    r = Rig(1)
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=(30.0 + LABEL_MAX_GAP - 1.0) * s, n=60)
    assert not ever and r.p.label
    # the shipped timer has been armed all along, so the pause comes as soon as the veto's linger runs out
    _, ever, *_ = r.step(30.0 * s, -1500 * s, -20.0 * s, plan=(30.0 + LABEL_MAX_GAP + 1.0) * s, n=12)
    assert ever and not r.p.label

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


class TestResume(OpenpilotTestCase):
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


class TestEarlyRelease(OpenpilotTestCase):
  def _release_case(self, r, s, torque, n=60, settle=60):
    # lateral active and steady for 0.6 s, then: wheel held at 40 deg by the driver, plan 10 deg inside and
    # leaving the turn at 40 deg/s
    if settle:
      _, ever, *_ = r.step(40.0 * s, torque * s, plan=40.0 * s, n=settle)
      assert not ever
    return r.step(40.0 * s, torque * s, plan=30.0 * s, d_plan=-40.0 * s, n=n)

  @SIDES
  def test_mode2_early_release_fires(self, s):
    r = Rig(2)
    _, ever, *_ = self._release_case(r, s, 300, n=35)
    assert ever
    assert r.p.entered_by == 'earlyRelease'

  @SIDES
  def test_mode2_release_needs_sustain(self, s):
    # the plan's 0.2 s backward difference sees the step from 40 to 30 at once, so the sustain timer is the limit
    _, ever, *_ = self._release_case(Rig(2), s, 300, n=int(RELEASE_TIME / DT) - 1)
    assert not ever
    _, ever, *_ = self._release_case(Rig(2), s, 300, n=int(RELEASE_TIME / DT) + 1)
    assert ever

  @SIDES
  def test_mode2_no_release_until_lateral_active_half_second(self, s):
    # re-engage in a curve: controlsd slews the plan from the wheel toward a model that is 15 deg inside at
    # ~100 deg/s. That slew must not read as "the plan is leaving the turn".
    r = Rig(2)
    r.step(40.0 * s, 500 * s, plan_valid=False, n=50)
    _, ever, _, plan = r.step(40.0 * s, 500 * s, plan=40.0 * s, d_plan=-100.0 * s, n=15)
    assert not ever
    _, ever, *_ = r.step(40.0 * s, 500 * s, plan=plan, n=300)   # model steady 15 deg inside the wheel
    assert not ever
    assert r.p.plan_active_time >= RELEASE_MIN_ACTIVE

  @SIDES
  def test_mode2_release_recatch_does_not_chatter(self, s):
    # the reviewer's loop: release -> driver holds into the turn -> resume -> plan slews in again -> release ...
    r = Rig(2)
    self._release_case(r, s, 500, n=int(RELEASE_TIME / DT) + 2)
    assert r.p.paused
    edges, prev = 0, True
    for _ in range(6):
      # while paused the plan is invalid; the driver holds the wheel still, into the turn
      for _ in range(100):
        out, *_ = r.step(40.0 * s, 500 * s, plan_valid=not r.p.paused, plan=40.0 * s if r.p.plan_active_time < 0.01 else 25.0 * s)
        edges += out != prev
        prev = out
    assert edges == 1          # one resume, and it stays resumed

  @SIDES
  def test_blinker_gap_clears_history(self, s):
    r = Rig(2)
    self_torque = 3000 * s
    r.step(40.0 * s, self_torque, plan=40.0 * s, n=60)
    r.p.note_skipped()         # blinker pause held lateral for a while; update() was not called
    assert r.p.plan_active_time == 0.0 and len(r.p._torque_hist) == 0
    # hands now off, plan leaving: the stale 3000-count samples must not count as hands-on
    _, ever, *_ = r.step(40.0 * s, 0, plan=30.0 * s, d_plan=-40.0 * s, n=100)
    assert not ever

  @SIDES
  def test_mode2_release_sustain_resets_on_a_false_frame(self, s):
    r = Rig(2)
    r.step(40.0 * s, 300 * s, plan=40.0 * s, n=60)
    plan = 30.0 * s
    for _ in range(20):
      # 8 frames of "plan leaving", then one frame where the plan is back at the wheel
      _, ever, _, plan = r.step(40.0 * s, 300 * s, plan=plan, d_plan=-40.0 * s, n=8)
      assert not ever
      _, ever, *_ = r.step(40.0 * s, 300 * s, plan=40.0 * s, model=plan, n=1)
      assert not ever and r.p.release_timer == 0.0

  def test_label_false_at_centred_wheel(self):
    r = Rig(1)
    r.step(0.0, 0, plan=0.0, n=50)
    assert not r.p.label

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
    r.step(25.0 * s, 300 * s, plan=25.0 * s, n=60)
    _, ever, *_ = r.step(25.0 * s, 300 * s, plan=15.0 * s, d_plan=-40.0 * s, n=30)
    assert not ever
    r = Rig(2)
    r.step(40.0 * s, 300 * s, plan=40.0 * s, n=60, v=20.0)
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
    self._release_case(r, s, 300, n=int(RELEASE_TIME / DT) + 2)
    assert r.p.paused
    # light into-turn hold, wheel self-returns at 30 deg/s (40 -> ~5 deg); pause lasts the grace, then lateral comes back
    out, _, angle, _ = r.step(40.0 * s, 250 * s, plan_valid=False, d_angle=-30.0 * s, n=int(RELEASE_GRACE / DT) - 10)
    assert out
    out, *_ = r.step(angle, 250 * s, plan_valid=False, n=12)
    assert not out

  @SIDES
  def test_mode2_hands_off_after_release_gives_wheel_back(self, s):
    r = Rig(2)
    self._release_case(r, s, 300, n=int(RELEASE_TIME / DT) + 2)
    assert r.p.paused
    # model=None: only the hands-off rule can end it (with a model, the stalled wheel is also caught at 0.3 s)
    out, *_ = r.step(40.0 * s, 20 * s, plan_valid=False, model=None, n=int(HANDS_ON_WINDOW / DT) - 1)
    assert out
    out, *_ = r.step(40.0 * s, 20 * s, plan_valid=False, model=None, n=2)
    assert not out

  @SIDES
  def test_mode0_driver_pause_ignores_hands_off(self, s):
    r = Rig(2)
    r.pause_by_exit(s)      # a driver-forced pause keeps the shipped grace even with hands off
    out, *_ = r.step(20.0 * s, 0, plan_valid=False, n=int(RELEASE_GRACE / DT) - 2)
    assert out

  @SIDES
  def test_mode2_tracked_plan_slew_alone_never_releases(self, s):
    # lateral long active; the tracked plan runs toward a model that is steady 15 deg inside the wheel
    # (controlsd's curvature rate limit catching up, e.g. after a re-engage at speed). Not an exit.
    r = Rig(2)
    r.step(40.0 * s, 500 * s, plan=40.0 * s, model=25.0 * s, n=100)
    _, ever, _, plan = r.step(40.0 * s, 500 * s, plan=40.0 * s, d_plan=-30.0 * s, model=25.0 * s, n=50)
    assert not ever
    _, ever, *_ = r.step(40.0 * s, 500 * s, plan=plan, model=25.0 * s, n=200)
    assert not ever

  @SIDES
  def test_mode2_no_release_without_model(self, s):
    r = Rig(2)
    r.step(40.0 * s, 300 * s, plan=40.0 * s, model=None, n=60)
    _, ever, *_ = r.step(40.0 * s, 300 * s, plan=30.0 * s, d_plan=-40.0 * s, model=None, n=100)
    assert not ever


class TestPlanLedResume(OpenpilotTestCase):
  """2026-11-28 first drive: an early release held lateral off until the wheel was back at centre (0.95-2.8 s) while
  the plan still wanted 10-20 deg, and an into-turn pull of 1000+ counts could not get the curve back while the wheel
  was falling away (it lost 30-40 deg). Both now follow the model's plan."""

  def _released(self, s):
    r = Rig(2)
    TestEarlyRelease()._release_case(r, s, 300, n=int(RELEASE_TIME / DT) + 2)
    assert r.p.paused and r.p.entered_by == 'earlyRelease'
    return r

  def _free_return(self, r, s, n, wheel0=40.0, wheel_rate=80.0, model0=28.0, model_rate=40.0, torque=250, stall_at=None):
    """Paused: wheel self-returns, model keeps unwinding. Returns the frame index of the resume (None if none)."""
    ang, mdl = wheel0, model0
    for k in range(n):
      out, *_ = r.step(ang * s, torque * s, plan_valid=False, model=mdl * s)
      if not out:
        return k
      if stall_at is None or ang > stall_at:
        ang -= wheel_rate * DT
      mdl -= model_rate * DT
    return None

  @SIDES
  def test_resumes_when_wheel_reaches_plan(self, s):
    r = self._released(s)
    k = self._free_return(r, s, 200)       # wheel 40 @ 80 deg/s, model 28 @ 40 deg/s: wheel is 1 deg inside after 0.325 s
    assert k is not None and 30 <= k <= 36

  @SIDES
  def test_wheel_and_plan_unwinding_together_stay_released(self, s):
    r = self._released(s)
    # wheel tracks 2 deg outside the plan all the way down at 40 deg/s: nothing for lateral to do yet
    k = self._free_return(r, s, 80, wheel0=40.0, wheel_rate=40.0, model0=38.0)
    assert k is None

  @SIDES
  def test_no_catch_before_min_time(self, s):
    r = self._released(s)
    # wheel already at the model the moment the pause starts: still wait CATCH_MIN_TIME (no one-frame blip)
    k = self._free_return(r, s, 200, wheel0=30.0, wheel_rate=40.0, model0=33.0)
    assert k is not None and k >= int(CATCH_MIN_TIME / DT) - 5

  @SIDES
  def test_resumes_when_free_return_runs_out(self, s):
    r = self._released(s)
    # the plan runs ahead of the wheel the whole way (S-bend); the wheel stalls at 12 deg
    k = self._free_return(r, s, 300, wheel_rate=60.0, model0=25.0, model_rate=60.0, stall_at=12.0)
    stall_frame = int((40.0 - 12.0) / 60.0 / DT)
    assert k is not None and stall_frame <= k <= stall_frame + 20

  @SIDES
  def test_driver_pushing_out_holds_the_pause(self, s):
    r = self._released(s)
    # wheel 3 deg inside the model and returning with it, 300 counts toward centre: the driver is steering the exit
    k = self._free_return(r, s, 60, wheel_rate=40.0, model0=43.0, torque=-300)
    assert k is None
    # the same return with the push gone is caught
    r = self._released(s)
    assert self._free_return(r, s, 60, wheel_rate=40.0, model0=43.0, torque=250) is not None

  @SIDES
  def test_driver_forced_pause_is_not_caught(self, s):
    r = Rig(2)
    r.pause_by_exit(s)
    out, *_ = r.step(20.0 * s, 0, plan_valid=False, model=20.0 * s, n=int(RELEASE_GRACE / DT) - 2)
    assert out            # shipped grace, though the wheel sits on the plan

  @SIDES
  def test_no_second_release_right_after_a_catch(self, s):
    r = self._released(s)
    assert self._free_return(r, s, 200, wheel0=60.0, model0=48.0) is not None
    # lateral is back; the plan keeps leaving with the wheel 10 deg behind it: no new release inside RELEASE_REARM
    _, ever, *_ = r.step(40.0 * s, 300 * s, plan=30.0 * s, d_plan=-40.0 * s, n=int(RELEASE_REARM / DT) - 5)
    assert not ever
    r.step(40.0 * s, 300 * s, plan=40.0 * s, n=30)
    _, ever, *_ = r.step(40.0 * s, 300 * s, plan=30.0 * s, d_plan=-40.0 * s, n=40)
    assert ever

  @SIDES
  def test_no_second_release_after_an_into_turn_resume(self, s):
    # review finding: an early release ended by the into-turn pull must also start the rearm block
    r = self._released(s)
    out, *_ = r.step(40.0 * s, 600 * s, plan_valid=False, model=45.0 * s, n=int(RESUME_TIME / DT) + 3)
    assert not out and r.p.release_block > RELEASE_REARM - 0.1
    r.step(40.0 * s, 600 * s, plan=40.0 * s, n=60)
    _, ever, *_ = r.step(40.0 * s, 600 * s, plan=30.0 * s, d_plan=-40.0 * s, n=60)
    assert not ever

  @parameterized.expand([(s, m) for m in (1, 2, 3) for s in (1, -1)], names=["s", "mode"],
                        ids=lambda s, m: f"{'left' if s > 0 else 'right'}_{m}")
  def test_into_turn_pull_resumes_on_a_falling_wheel_when_plan_wants_more(self, s, mode):
    r = Rig(mode)
    r.pause_by_exit(s)
    # wheel falling away at 100 deg/s, driver pulling 1300 into the turn, model wants 10 deg more turn than the wheel has
    ang = 70.0
    for k in range(60):  # noqa: B007 -- k is read after the loop
      out, *_ = r.step(ang * s, 1300 * s, plan_valid=False, model=(ang + 10.0) * s)
      if not out:
        break
      ang -= 100.0 * DT
    assert not out and k <= int(RESUME_TIME / DT) + 2

  @SIDES
  def test_into_turn_pull_on_a_falling_wheel_still_waits_when_plan_wants_less(self, s):
    r = Rig(1)
    r.pause_by_exit(s)
    _, _, _angle, _ = r.step(60.0 * s, 600 * s, d_angle=-30.0 * s, model=20.0 * s, n=50)
    assert r.p.paused


class TestRobustness(OpenpilotTestCase):
  def test_sanitize_mode(self):
    for raw, want in [(None, 0), ("7", 0), (-1, 0), (4, 0), ("x", 0), (b"2", 2), ("3", 3), (2.0, 2), (2.5, 0),
                      (True, 0), (0, 0), (1, 1), (3, 3), ("", 0), ([1], 0), (b"\xff", 0)]:
      assert sanitize_mode(raw) == want, raw

  @SIDES
  def test_mode_switch_mid_pause(self, s):
    r = Rig(2)
    r.step(40.0 * s, 300 * s, plan=40.0 * s, n=60)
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
    r.step(40.0 * s, 300 * s, plan=40.0 * s, n=60)
    r.step(40.0 * s, 300 * s, plan=30.0 * s, d_plan=-40.0 * s, n=35)
    assert r.p.paused
    r.p.enabled = False
    out, *_ = r.step(40.0 * s, 300 * s, plan=30.0 * s)
    assert not out and r.p.entered_by == 'none' and r.p.release_timer == 0.0 and not r.p.label

  @SIDES
  def test_same_frame_double_call(self, s):
    r = Rig(2)
    ever = False
    for i in range(120):
      r.frame += 1
      r.CS.vEgo = 10.0
      r.CS.steeringAngleDeg = 40.0 * s
      r.CS.steeringTorque = 300 * s
      plan = (40.0 if i < 60 else 30.0 - 0.4 * (i - 60)) * s
      a = r.p.update(r.CS, 0.0, r.frame, plan, True, plan)
      t = (r.p.release_timer, r.p.entry_timer, len(r.p._plan_hist))
      b = r.p.update(r.CS, 0.0, r.frame, plan, True, plan)
      assert a == b and t == (r.p.release_timer, r.p.entry_timer, len(r.p._plan_hist))
      ever = ever or a
    assert ever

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
