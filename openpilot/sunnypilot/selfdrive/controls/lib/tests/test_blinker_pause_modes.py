"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

BlinkerPauseMode 1/2 (turn-signal hand-off, op1/blinker/DESIGN.md rev 2). Mode 0 is covered, unmodified, by
test_blinker_pause_lateral.py; here it is the reference every other mode is compared against.
"""
import itertools
import math
import random
from types import SimpleNamespace

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
import openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral as bpl
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import (
  BlinkerPauseLateral, sanitize_blinker_mode, STEER_TORQUE, ENTRY_TIME, ENTRY_LEAK, FAST_TORQUE, FAST_TIME, LANE_MAX_ANGLE,
  ALIGN_TOL, ALIGN_MAX_ANGLE, ALIGN_MAX_RATE, ALIGN_TIME, PLAN_MIN_SPEED,
)
from openpilot.selfdrive.controls.lib import desire_helper

DT = 0.01
SLOW = 5.0     # m/s, below the 20 mph threshold (8.94 m/s)
FAST = 10.0    # m/s, above it
N_ENTRY = round(ENTRY_TIME / DT)    # 10 frames
N_FAST = round(FAST_TIME / DT)      # 3 frames
N_ALIGN = round(ALIGN_TIME / DT)    # 20 frames


class _ReferenceBlinker:
  """Today's BlinkerPauseLateral.update (68e9c3cf0), verbatim arithmetic, as an independent oracle."""
  def __init__(self, min_speed=20, delay=3, is_metric=False):
    self.min_speed, self.reengage_delay, self.is_metric = min_speed, delay, is_metric
    self.blinker_off_timer = 0.0
    self.enabled = True

  def update(self, CS, DT_CTRL=0.01):
    if not self.enabled:
      return False
    one_blinker = CS.leftBlinker != CS.rightBlinker
    min_speed_ms = self.min_speed * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS)
    below_speed = CS.vEgo < min_speed_ms
    if one_blinker and below_speed:
      self.blinker_off_timer = self.reengage_delay
    elif self.blinker_off_timer > 0:
      self.blinker_off_timer -= DT_CTRL
    return bool((one_blinker and below_speed) or self.blinker_off_timer > 0)


def _ref_first_false(delay):
  """Index (0-based, counted from the first frame after C) of today's first un-paused frame. Today's timer counts
  down in float steps of 0.01, so a 3 s delay is 301 frames, not 300; every expectation below comes from here."""
  r = _ReferenceBlinker(delay=delay)
  r.update(SimpleNamespace(vEgo=SLOW, leftBlinker=True, rightBlinker=False))
  off = SimpleNamespace(vEgo=SLOW, leftBlinker=False, rightBlinker=False)
  return next(i for i in range(2000) if not r.update(off))


REF = {d: _ref_first_false(d) for d in (0, 1, 2, 3, 5)}
REF3 = REF[3]


def make(mode, delay=3, min_speed=20, align_allowed=True, is_metric=False, lane_turn_desire=False):
  b = BlinkerPauseLateral()
  b.lane_turn_desire = lane_turn_desire
  b.enabled = True
  b.is_metric = is_metric
  b.min_speed = min_speed
  b.reengage_delay = delay
  b.mode = mode
  b.align_allowed = align_allowed
  return b


class Drive:
  """Steps one BlinkerPauseLateral with a real capnp carState and a fresh frame time per step."""
  def __init__(self, mode, **kw):
    self.b = make(mode, **kw)
    self.t = 0
    self.cs = car.CarState.new_message()

  def step(self, v=SLOW, left=False, right=False, tq=0.0, wheel=0.0, rate=0.0, model=0.0, lc=False, offset=0.0, same_frame=False):
    if not same_frame:
      self.t += 1
    cs = self.cs
    cs.vEgo, cs.leftBlinker, cs.rightBlinker = v, left, right
    cs.steeringTorque, cs.steeringAngleDeg, cs.steeringRateDeg = tq, wheel + offset, rate
    return self.b.update(cs, frame_time=self.t, angle_offset_deg=offset, model_angle_deg=model, lane_change_active=lc)

  def run(self, n, **kw):
    return [self.step(**kw) for _ in range(n)]


def first_false(seq):
  return next((i for i, x in enumerate(seq) if not x), None)


class TestConstants(OpenpilotTestCase):
  def test_constants_are_the_spec_table(self):
    # DESIGN.md "Constants"; every behaviour test below is written relative to these names, so this pins the values
    spec = {'STEER_TORQUE': 800, 'ENTRY_TIME': 0.10, 'ENTRY_LEAK': 3.0, 'FAST_TORQUE': 1500, 'FAST_TIME': 0.03,
            'LANE_MAX_ANGLE': 15.0, 'ALIGN_TOL': 8.0, 'ALIGN_MAX_ANGLE': 30.0, 'ALIGN_MAX_RATE': 45.0, 'ALIGN_TIME': 0.2,
            'PLAN_MIN_SPEED': 2.5, 'MAX_MODE': 2}
    for name, value in spec.items():
      assert getattr(bpl, name) == value, (name, getattr(bpl, name))
    assert (N_ENTRY, N_FAST, N_ALIGN) == (10, 3, 20)
    # the upper edge of mode-2 lane keeping is desire_helper's own lane-change arming speed, 20 mph
    assert bpl.LANE_CHANGE_SPEED_MIN == desire_helper.LANE_CHANGE_SPEED_MIN == 20 * CV.MPH_TO_MS


class TestModeTable(OpenpilotTestCase):
  def test_mode0_is_todays_rule(self):
    d = Drive(0)
    assert all(d.run(50, left=True))                 # pause at once with C
    tail = d.run(400)                                # C ends: 3 s delay
    assert first_false(tail) == REF3 == 300 and not any(tail[REF3:])

  def test_mode1_pause_starts_at_once_even_lane_keeping(self):
    d = Drive(1)
    assert d.step(left=True) is True
    assert d.b.state == 'hold' and d.b.hold_cause == 'blinker'

  def test_mode2_lane_keeping_is_not_paused(self):
    d = Drive(2)
    assert not any(d.run(500, left=True, tq=300, wheel=5.0, model=4.0))
    assert d.b.state == 'idle'
    assert not any(d.run(500, right=True, tq=-300, wheel=-5.0, model=-4.0))

  def test_modes_1_and_2_resume_on_alignment(self):
    for mode in (1, 2):
      d = Drive(mode)
      d.run(30, left=True, tq=2000)                  # paused (mode 2 via the fast path)
      tail = d.run(400, wheel=2.0, model=1.0)
      assert first_false(tail) == N_ALIGN - 1, (mode, first_false(tail))
      assert d.b.last_end == 'aligned'

  def test_disabled_never_pauses_any_mode(self):
    for mode in (0, 1, 2):
      d = Drive(mode)
      d.b.enabled = False
      assert not any(d.run(50, left=True, tq=2000, model=None, lc=True))


class TestHandOffTriggers(OpenpilotTestCase):
  def _onset(self, n=200, **kw):
    d = Drive(2)
    out = d.run(n, left=True, **kw)
    return first_false([not x for x in out]), d

  def test_steer_either_direction(self):
    for tq in (STEER_TORQUE + 1, -(STEER_TORQUE + 1)):
      i, d = self._onset(tq=tq)
      assert i == N_ENTRY - 1, (tq, i)
      assert d.b.hold_cause == 'steer'

  def test_steer_threshold_is_strict(self):
    i, _ = self._onset(tq=STEER_TORQUE)
    assert i is None

  def test_fast_path(self):
    for tq in (FAST_TORQUE + 1, -(FAST_TORQUE + 1)):
      i, d = self._onset(tq=tq)
      assert i == N_FAST - 1, (tq, i)
      assert d.b.hold_cause == 'steer'

  def test_fast_threshold_is_strict(self):
    i, _ = self._onset(tq=FAST_TORQUE)
    assert i == N_ENTRY - 1                          # only the slow path

  def test_fast_timer_resets_on_a_gap(self):
    d = Drive(2)
    out = [d.step(left=True, tq=t) for t in (1600, 1600, 0, 1600, 1600)]
    assert not any(out)
    assert d.step(left=True, tq=1600) is True

  def test_wheel_cap(self):
    i, _ = self._onset(wheel=LANE_MAX_ANGLE, model=0.0)
    assert i is None
    for w in (LANE_MAX_ANGLE + 0.1, -(LANE_MAX_ANGLE + 0.1)):
      i, d = self._onset(wheel=w, model=0.0)
      assert i == 0 and d.b.hold_cause == 'plan'

  def test_wheel_cap_uses_offset_free_angle(self):
    i, _ = self._onset(wheel=LANE_MAX_ANGLE, offset=5.0, model=0.0)   # raw reads 20
    assert i is None
    i, _ = self._onset(wheel=LANE_MAX_ANGLE + 0.1, offset=-5.0, model=0.0)   # raw reads 10.1
    assert i == 0

  def test_model_cap(self):
    i, _ = self._onset(model=LANE_MAX_ANGLE)
    assert i is None
    for m in (LANE_MAX_ANGLE + 0.1, -(LANE_MAX_ANGLE + 0.1)):
      i, d = self._onset(model=m)
      assert i == 0 and d.b.hold_cause == 'plan'

  def test_model_unavailable(self):
    for m in (None, math.nan, math.inf):
      i, d = self._onset(model=m)
      assert i == 0 and d.b.hold_cause == 'plan', m

  def test_wheel_non_finite(self):
    for w in (math.nan, math.inf):
      i, d = self._onset(wheel=w)
      assert i == 0 and d.b.hold_cause == 'plan', w

  def test_torque_non_finite_is_steering(self):
    i, d = self._onset(tq=math.nan)
    assert i == N_FAST - 1 and d.b.hold_cause == 'steer'

  def test_torque_non_finite_counts_on_the_slow_path(self):
    d = Drive(2)
    out = [d.step(left=True, tq=t) for t in [math.nan, math.nan, 900.0] * 3 + [math.nan]]   # fast path never reaches 3
    assert out == [False] * 9 + [True]

  def test_lane_change(self):
    i, d = self._onset(lc=True)
    assert i == 0 and d.b.hold_cause == 'laneChange' and d.b.by_lane_change

  def test_cause_precedence(self):
    d = Drive(2)
    d.run(N_FAST, left=True, tq=2000, model=None, lc=True)
    assert d.b.hold_cause == 'laneChange'
    d = Drive(2)
    d.run(N_FAST, left=True, tq=2000, model=None)
    assert d.b.hold_cause == 'plan'                  # plan fires on frame 1, before the fast path
    d = Drive(2)
    d.run(N_FAST - 1, left=True, tq=2000)
    d.step(left=True, tq=2000, model=None)
    assert d.b.hold_cause == 'steer'                 # both on the same frame: steer wins

  def test_triggers_only_count_inside_C(self):
    d = Drive(2)
    assert not any(d.run(100, v=FAST, left=True, tq=2000, model=None, lc=True))   # above the threshold
    assert not any(d.run(100, tq=2000, model=None, lc=True))                       # no signal
    assert not any(d.run(100, left=True, right=True, tq=2000, model=None, lc=True))  # hazards


class TestLeakyTimer(OpenpilotTestCase):
  def test_leak_arithmetic_at_the_boundary(self):
    d = Drive(2)
    assert not any(d.run(N_ENTRY - 1, left=True, tq=900))         # 0.09
    assert ENTRY_LEAK == 3.0
    assert not d.step(left=True, tq=0)                            # 0.09 - 0.03 = 0.06
    out = d.run(4, left=True, tq=900)                             # 0.07 0.08 0.09 0.10
    assert out == [False, False, False, True]

  def test_leak_rate(self):
    d = Drive(2)
    d.run(N_ENTRY - 1, left=True, tq=900)                         # 0.09
    d.run(2, left=True, tq=0)                                     # 0.03
    assert d.run(7, left=True, tq=900) == [False] * 6 + [True]    # 0.03 + 0.07

  def test_leak_floor_is_zero(self):
    d = Drive(2)
    d.run(50, left=True, tq=0)
    out = d.run(N_ENTRY, left=True, tq=900)
    assert out == [False] * (N_ENTRY - 1) + [True]

  def test_timers_reset_outside_C(self):
    d = Drive(2)
    d.run(N_ENTRY - 1, left=True, tq=900)
    d.step(tq=900)                                                # signal off one frame: reset, not leak
    assert d.run(N_ENTRY, left=True, tq=900) == [False] * (N_ENTRY - 1) + [True]
    d = Drive(2)
    d.run(N_FAST - 1, left=True, tq=2000)
    d.step(left=True, right=True, tq=2000)                        # hazards one frame: C off without a hold (rev 3: a C end
    assert d.b.state == 'idle'                                    # by speed with the signal on now starts one, F9)
    assert d.run(N_FAST, left=True, tq=2000) == [False] * (N_FAST - 1) + [True]

  def test_timers_reset_after_a_hold(self):
    d = Drive(2)
    d.run(N_ENTRY, left=True, tq=900)
    d.run(400)                                                    # resumed (aligned)
    assert d.b.state == 'idle'
    assert d.run(N_ENTRY, left=True, tq=900) == [False] * (N_ENTRY - 1) + [True]


class TestHold(OpenpilotTestCase):
  def test_holds_through_C(self):
    d = Drive(2)
    d.run(N_ENTRY, left=True, tq=900)
    assert all(d.run(1000, left=True, tq=0, wheel=0.0, model=0.0))   # quiet and aligned but C: still paused
    assert d.b.state == 'hold'

  def test_one_frame_C_with_lane_change_lasts_the_full_delay(self):
    ref = _ReferenceBlinker()
    d = Drive(2)
    out, rout = [], []
    for i in range(400):
      v = SLOW if i == 10 else FAST
      out.append(d.step(v=v, left=True, lc=True))
      cs = SimpleNamespace(vEgo=v, leftBlinker=True, rightBlinker=False)
      rout.append(ref.update(cs))
    assert out == rout
    assert sum(out) == 1 + REF3 and out[10] and out[10 + REF3] and not out[11 + REF3]
    assert d.b.last_end == 'delay'

  def test_one_frame_C_mode2_sets_the_wait_on_entry(self):
    d = Drive(2, delay=2)
    d.b.wait_timer = -5.0                                         # stale value from an earlier hold
    d.step(left=True, tq=2000)
    d.step(left=True, tq=2000)
    assert d.step(left=True, tq=2000) is True                     # entered on this frame (fast path)
    assert d.b.wait_timer == 2
    tail = d.run(300, v=FAST, left=True)
    assert first_false(tail) == REF[2]

  def test_c_returning_while_waiting(self):
    d = Drive(1)
    d.run(10, left=True)
    d.run(100, model=None)                                        # waiting, not aligned
    assert d.step(left=True) is True
    assert d.b.wait_timer == 3
    tail = d.run(400, model=None)
    assert first_false(tail) == REF3

  def test_c_returning_resets_alignment(self):
    d = Drive(1)
    d.run(10, left=True)
    assert all(d.run(N_ALIGN - 5))
    d.step(left=True)
    tail = d.run(100)
    assert first_false(tail) == N_ALIGN - 1

  def test_side_flip_without_an_off_frame(self):
    for mode in (1, 2):
      d = Drive(mode)
      d.run(N_ENTRY, left=True, tq=900)
      assert all(d.run(100, right=True))
      assert d.b.state == 'hold'
    d = Drive(2)
    d.run(N_ENTRY - 1, left=True, tq=900)
    assert d.step(right=True, tq=900) is True                     # the flip does not reset the entry timer

  def test_hazards(self):
    d = Drive(1)
    assert not any(d.run(50, left=True, right=True))
    d.run(10, left=True)
    tail = d.run(400, left=True, right=True)                      # hazards: C ends, but blinkers are on
    assert first_false(tail) == REF3 and d.b.last_end == 'delay'

  def test_speed_hovering_at_the_threshold(self):
    thr = 20 * CV.MPH_TO_MS
    for mode in (1, 2):
      d = Drive(mode)
      ref = _ReferenceBlinker()
      for i in range(2000):
        v = thr - 1e-3 if (i // 3) % 2 else thr + 1e-3
        out = d.step(v=v, left=True, model=None)
        r = ref.update(SimpleNamespace(vEgo=v, leftBlinker=True, rightBlinker=False))
        assert out == r, (mode, i)                  # mode 2: model None is the plan cause, so it pauses with C

  def test_metric_threshold(self):
    for mode in (0, 1):                                             # exactly at the threshold is not below it
      b = make(mode)                                                # (a float64 vEgo: capnp's float32 would round it)
      cs = SimpleNamespace(vEgo=20 * CV.MPH_TO_MS, leftBlinker=True, rightBlinker=False, steeringTorque=0.0,
                           steeringAngleDeg=0.0, steeringRateDeg=0.0)
      assert b.update(cs, frame_time=1, model_angle_deg=0.0) is False, mode

    d = Drive(1, is_metric=True, min_speed=30)
    assert d.step(v=30 * CV.KPH_TO_MS - 0.01, left=True) is True
    d = Drive(1, is_metric=True, min_speed=30)
    assert d.step(v=30 * CV.KPH_TO_MS + 0.01, left=True) is False


class TestResume(OpenpilotTestCase):
  def _resume_after(self, mode=1, pre=None, **kw):
    d = Drive(mode)
    d.run(10, left=True, **(pre or {}))
    tail = d.run(400, **kw)
    return first_false(tail), d

  def test_aligned_resumes_after_align_time(self):
    i, d = self._resume_after()
    assert i == N_ALIGN - 1 and d.b.last_end == 'aligned'
    assert d.b.hold_cause is None and d.b.state == 'idle'

  def test_entry_timers_restart_after_a_hold(self):
    d = Drive(2)
    d.run(N_ENTRY, left=True, tq=900)                               # steer timer at ENTRY_TIME
    tail = d.run(N_ALIGN)
    assert tail[-1] is False and d.b.last_end == 'aligned'         # resumed; C comes back on the very next frame
    assert d.run(N_ENTRY, left=True, tq=900) == [False] * (N_ENTRY - 1) + [True]
    d = Drive(2)
    d.run(N_FAST, left=True, tq=2000)
    d.run(N_ALIGN)
    assert d.b.state == 'idle'
    assert d.run(N_FAST, left=True, tq=2000) == [False] * (N_FAST - 1) + [True]

  def test_one_frame_C_after_an_aligned_resume(self):
    # review M2/C3: the alignment timer starts from zero on every hold
    d = Drive(1)
    d.run(5, left=True)
    d.run(N_ALIGN)
    assert d.b.last_end == 'aligned' and d.b.state == 'idle'
    assert d.step(left=True) is True                                # one frame of C
    tail = d.run(100)
    assert first_false(tail) == N_ALIGN - 1

  def test_boundaries_still_aligned(self):
    i, _ = self._resume_after(wheel=ALIGN_MAX_ANGLE, model=ALIGN_MAX_ANGLE - ALIGN_TOL, rate=ALIGN_MAX_RATE, tq=STEER_TORQUE,
                              v=PLAN_MIN_SPEED)
    assert i == N_ALIGN - 1
    i, _ = self._resume_after(wheel=-ALIGN_MAX_ANGLE, model=-ALIGN_MAX_ANGLE + ALIGN_TOL, rate=-ALIGN_MAX_RATE,
                              tq=-STEER_TORQUE)
    assert i == N_ALIGN - 1

  def test_each_term_alone_keeps_the_pause(self):
    cases = {
      'signal still on': {'v': FAST, 'left': True},
      'right signal still on': {'v': FAST, 'right': True},
      'hazards': {'left': True, 'right': True},
      'model None': {'model': None},
      'model NaN': {'model': math.nan},
      'wheel NaN': {'wheel': math.nan, 'model': 0.0},
      'rate NaN': {'rate': math.nan},
      'torque NaN': {'tq': math.nan},
      'slow': {'v': PLAN_MIN_SPEED - 0.01},
      'speed NaN': {'v': math.nan},
      'model far': {'wheel': 0.0, 'model': ALIGN_TOL + 0.01},
      'model far neg': {'wheel': 0.0, 'model': -(ALIGN_TOL + 0.01)},
      'wheel deep': {'wheel': ALIGN_MAX_ANGLE + 0.01, 'model': ALIGN_MAX_ANGLE + 0.01},
      'wheel deep neg': {'wheel': -(ALIGN_MAX_ANGLE + 0.01), 'model': -(ALIGN_MAX_ANGLE + 0.01)},
      'wheel fast': {'rate': ALIGN_MAX_RATE + 0.01},
      'wheel fast neg': {'rate': -(ALIGN_MAX_RATE + 0.01)},
      'hands': {'tq': STEER_TORQUE + 1},
      'hands neg': {'tq': -(STEER_TORQUE + 1)},
    }
    for name, kw in cases.items():
      i, d = self._resume_after(**kw)
      assert i == REF3 and d.b.last_end == 'delay', (name, i)

  def test_runner_gate(self):
    d = Drive(1, align_allowed=False)
    d.run(10, left=True)
    tail = d.run(400)
    assert first_false(tail) == REF3 and d.b.last_end == 'delay'

  def test_alignment_must_be_continuous(self):
    d = Drive(1)
    d.run(10, left=True)
    d.run(N_ALIGN - 1)
    d.step(tq=STEER_TORQUE + 1)
    tail = d.run(100)
    assert first_false(tail) == N_ALIGN - 1

  def test_no_alignment_resume_after_a_lane_change_hold(self):
    i, d = self._resume_after(mode=2, pre={'lc': True})
    assert i == REF3 and d.b.last_end == 'delay'

  def test_lane_change_during_hold_blocks_alignment(self):
    d = Drive(1)
    d.run(5, left=True)
    d.run(5, left=True, lc=True)
    assert d.b.by_lane_change
    tail = d.run(400)
    assert first_false(tail) == REF3

  def test_lane_change_after_C_blocks_too(self):
    # conservative reading (IMPL.md Q2): a lane change seen at any point of the hold forbids the alignment resume
    d = Drive(1)
    d.run(5, left=True)
    d.run(5)
    tail = d.run(400, lc=True)
    assert first_false(tail) == REF3 - 5 and d.b.by_lane_change and d.b.last_end == 'delay'

  def test_delay_resume_is_frame_identical_to_mode0(self):
    for delay in (0, 1, 2, 3, 5):
      for mode in (1, 2):
        d, ref = Drive(mode, delay=delay), _ReferenceBlinker(delay=delay)
        seq = [{'left': True, 'tq': 2000, 'model': None}] * 40 + [{'model': None}] * 700   # model None: mode 2 holds at once
        for kw in seq:
          out = d.step(**kw)
          r = ref.update(SimpleNamespace(vEgo=SLOW, leftBlinker=kw.get('left', False), rightBlinker=False))
          assert out == r, (delay, mode)

  def test_delay_zero_and_alignment(self):
    d = Drive(1, delay=0)
    d.run(5, left=True)
    assert d.step() is False and d.b.last_end == 'delay'

  def test_since_c_end_and_state(self):
    d = Drive(1)
    d.run(5, left=True)
    assert d.b.since_c_end == 0.0
    d.run(N_ALIGN)
    assert d.b.state == 'idle' and abs(d.b.since_c_end - ALIGN_TIME) < 1e-9
    d.step(left=True)                                               # a new hold restarts it
    assert d.b.since_c_end == 0.0
    d.run(5, model=None)
    d.step(left=True)                                               # C returning while waiting restarts it
    d.run(N_ALIGN)
    assert d.b.state == 'idle' and abs(d.b.since_c_end - ALIGN_TIME) < 1e-9


class TestFrameGuard(OpenpilotTestCase):
  def test_same_frame_steps_once(self):
    for mode in (1, 2):
      d = Drive(mode)
      d.run(20, left=True, tq=2000)
      outs = []
      for _ in range(400):
        a = d.step(model=None)
        b = d.step(model=None, same_frame=True)
        assert a == b
        outs.append(a)
      assert first_false(outs) == REF3

  def test_same_frame_does_not_advance_entry(self):
    d = Drive(2)
    for _ in range(N_ENTRY - 1):
      d.step(left=True, tq=900)
      d.step(left=True, tq=900, same_frame=True)
    assert d.step(left=True, tq=900) is True

  def test_none_frame_time_steps_every_call(self):
    b = make(1)
    cs = car.CarState.new_message()
    cs.vEgo, cs.leftBlinker = SLOW, True
    b.update(cs)
    cs.leftBlinker = False
    outs = [b.update(cs) for _ in range(400)]
    assert first_false(outs) == REF3                               # old-style update(CS): model None -> delay only


class TestModeSwitch(OpenpilotTestCase):
  def test_0_to_1_mid_delay(self):
    d = Drive(0)
    d.run(10, left=True)
    d.run(100)
    t0 = d.b.blinker_off_timer
    d.b.mode = 1
    assert d.step(model=None) is True
    assert d.b.state == 'hold' and d.b.hold_cause == 'mode0' and abs(d.b.wait_timer - (t0 - DT)) < 1e-9
    tail = d.run(400)                                             # aligned, but the inherited hold ends by delay only
    assert first_false(tail) == REF3 - 101

  def test_0_to_2_when_idle(self):
    d = Drive(0)
    d.run(10)
    d.b.mode = 2
    assert d.step(left=True) is False and d.b.state == 'idle'

  def test_entry_timers_restart_after_mode0(self):
    for tq, n in ((900, N_ENTRY), (2000, N_FAST)):
      d = Drive(2, delay=0)
      d.run(n - 1, left=True, tq=tq)                                # one frame short of a hand-off
      d.b.mode = 0
      d.step(left=True, tq=tq)                                       # today's rule, delay 0: nothing left after C
      d.b.mode = 2
      assert d.run(n, left=True, tq=tq) == [False] * (n - 1) + [True], tq

  def test_0_to_1_during_C(self):
    d = Drive(0)
    d.run(10, left=True)
    d.b.mode = 1
    assert d.step(left=True) is True and d.b.state == 'hold'

  def test_1_to_0_mid_wait(self):
    d = Drive(1)
    d.run(10, left=True)
    d.run(50, model=None)
    w = d.b.wait_timer
    d.b.mode = 0
    out = d.step()
    assert out is True and abs(d.b.blinker_off_timer - (w - DT)) < 1e-9 and d.b.state == 'idle' and d.b.last_end == 'mode0'
    assert d.b.hold_cause is None
    tail = d.run(400)
    assert first_false(tail) == REF3 - 51

  def test_2_to_0_when_idle(self):
    d = Drive(2)
    d.run(10, left=True)                                          # C but not paused (lane keeping)
    d.b.mode = 0
    d.b.blinker_off_timer = 0.0
    # the handoff leaves today's timer where today's code would have it: inside C that is always the delay, whether or not
    # mode 2 had taken the pause (fix round 2; the earlier expectation, 0 when idle inside C, was a spec error in Note 2)
    ref = _ReferenceBlinker(delay=3)
    ref.update(SimpleNamespace(vEgo=SLOW, leftBlinker=True, rightBlinker=False))
    assert ref.update(SimpleNamespace(vEgo=SLOW, leftBlinker=False, rightBlinker=False)) is True
    assert d.step() is True and d.b.blinker_off_timer == ref.blinker_off_timer == 3 - DT
    d = Drive(2)
    d.run(10)                                                     # no C on the last step: nothing to hand over
    d.b.mode = 0
    assert d.step() is False and d.b.blinker_off_timer == 0.0
    d = Drive(2)
    d.run(10, left=True)
    d.b.mode = 0
    assert d.step(left=True) is True and d.b.blinker_off_timer == 3   # today's code takes over with C

  def test_1_to_2_keeps_the_state(self):
    d = Drive(1)
    d.run(10, left=True)
    d.b.mode = 2
    assert d.step(left=True) is True and d.b.state == 'hold' and d.b.hold_cause == 'blinker'
    tail = d.run(400)
    assert first_false(tail) == N_ALIGN - 1
    d.b.mode = 1
    assert d.step(left=True) is True and d.b.hold_cause == 'blinker'   # mode 1 pauses at once

  def test_bad_mode_is_mode0(self):
    for m in (3, -1, 7, 1.5, None, 'x'):
      d = Drive(m)
      ref = _ReferenceBlinker()
      for kw in [{'left': True, 'tq': 0}] * 20 + [{}] * 400:
        assert d.step(**kw) == ref.update(SimpleNamespace(vEgo=SLOW, leftBlinker=kw.get('left', False), rightBlinker=False))


class TestSanitize(OpenpilotTestCase):
  def test_sanitize(self):
    good = [(0, 0), (1, 1), (2, 2), ('1', 1), (' 2 ', 2), (b'2', 2), (2.0, 2), (1.0, 1)]
    for raw, want in good:
      assert sanitize_blinker_mode(raw) == want, raw
    for raw in (3, -1, 100, True, False, None, 1.5, 'abc', b'\xff', [], math.nan):
      assert sanitize_blinker_mode(raw) == 0, raw

  def test_get_params_reads_the_param(self):
    params = Params()
    b = BlinkerPauseLateral()
    assert b.mode == 0                                            # registered default
    for raw, want in ((2, 2), (1, 1), (0, 0), (5, 0)):
      params.put("BlinkerPauseMode", raw, block=True)
      b.get_params()
      assert b.mode == want, raw


class TestRev3Edges(OpenpilotTestCase):
  """Fix round (DESIGN rev 3): LaneTurnDesire interlock, the 20 mph upper edge and the PLAN_MIN_SPEED lower edge of
  mode-2 lane keeping."""

  def test_lane_turn_desire_makes_mode2_mode1(self):
    d = Drive(2, lane_turn_desire=True)
    assert d.step(left=True) is True                                # today's entry: at once, lane keeping or not
    assert d.b.hold_cause == 'blinker' and d.b.mode == 2           # the owner's setting is still reported
    tail = d.run(100)
    assert first_false(tail) == N_ALIGN - 1                         # mode 1's resume

  def test_lane_turn_desire_switch_keeps_the_state(self):
    d = Drive(2)
    assert not any(d.run(20, left=True))                            # mode 2 lane keeping
    d.b.lane_turn_desire = True
    assert d.step(left=True) is True and d.b.hold_cause == 'blinker'   # effective mode 1: C -> hold at once
    d.b.lane_turn_desire = False
    assert all(d.run(50, left=True)) and d.b.hold_cause == 'blinker'   # 1 -> 2 keeps the hold
    assert first_false(d.run(100)) == N_ALIGN - 1
    assert not any(d.run(20, left=True))                            # a fresh C in mode 2 lane-keeps again

  def test_get_params_reads_lane_turn_desire(self):
    params = Params()
    params.put("BlinkerPauseMode", 2, block=True)
    params.put_bool("LaneTurnDesire", True, block=True)
    b = BlinkerPauseLateral()
    assert b.lane_turn_desire is True and b.mode == 2               # read at init
    params.put_bool("LaneTurnDesire", False, block=True)
    b.get_params()
    assert b.lane_turn_desire is False and b.mode == 2
    params.put_bool("LaneTurnDesire", True, block=True)
    b.get_params()
    assert b.lane_turn_desire is True
    b.enabled, b.min_speed, b.align_allowed = True, 20, True
    cs = car.CarState.new_message()
    cs.vEgo, cs.leftBlinker = SLOW, True
    assert b.update(cs, frame_time=1, model_angle_deg=0.0) is True and b.hold_cause == 'blinker'

  def test_upper_edge_is_todays_entry(self):
    mph = CV.MPH_TO_MS
    d = Drive(2, min_speed=25)
    assert d.step(v=22 * mph, left=True) is True and d.b.hold_cause == 'blinker'   # C, v >= 20 mph: at once
    d = Drive(2, min_speed=25)
    assert d.step(v=22 * mph, left=True, tq=1300) is True           # a nudge there: paused on that frame
    d = Drive(2, min_speed=25)
    assert not any(d.run(50, v=19.9 * mph, left=True))              # just below 20 mph: lane keeping
    assert d.step(v=20.1 * mph, left=True) is True                  # crossing 20 mph inside C: today's entry

  def test_upper_edge_exactly_at_20_mph(self):
    # capnp vEgo is float32, so the exact boundary goes through a plain namespace (mutation run: >= -> > survived)
    def cs(v):
      return SimpleNamespace(vEgo=v, leftBlinker=True, rightBlinker=False, steeringTorque=0.0, steeringAngleDeg=0.0,
                             steeringRateDeg=0.0)
    b = make(2, min_speed=25)
    assert b.update(cs(bpl.LANE_CHANGE_SPEED_MIN), frame_time=0, model_angle_deg=0.0) is True and b.hold_cause == 'blinker'
    b = make(2, min_speed=25)
    assert b.update(cs(math.nextafter(bpl.LANE_CHANGE_SPEED_MIN, 0.0)), frame_time=0, model_angle_deg=0.0) is False

  def test_lower_edge_slow(self):
    d = Drive(2)
    assert d.step(v=PLAN_MIN_SPEED - 0.1, left=True) is True and d.b.hold_cause == 'slow'
    d = Drive(2)
    assert not any(d.run(50, v=PLAN_MIN_SPEED, left=True))          # at 2.5 m/s the plan counts (float32-exact)

  def test_stop_with_the_signal_on_holds_through_C(self):
    d = Drive(2)
    assert not any(d.run(50, v=SLOW, left=True))
    outs = [d.step(v=SLOW * (1 - k / 200), left=True) for k in range(201)]   # brake to a stop, signal on
    first = outs.index(True)
    assert SLOW * (1 - first / 200) < PLAN_MIN_SPEED and not any(outs[:first]) and all(outs[first:])
    assert d.b.hold_cause == 'slow'
    assert all(d.run(500, v=0.0, left=True))                        # waiting at the junction
    assert all(d.step(v=v, left=True) for v in (0.5, 1.5, 3.0, 5.0, 6.0))   # pulling away, still signaling: held
    assert d.b.hold_cause == 'slow'
    assert first_false(d.run(100, v=6.0)) == N_ALIGN - 1            # signal off, on the path: mode-1 resume

  def test_a_lane_change_at_entry_rules_out_alignment_whatever_the_cause(self):
    # conservative: by_lane_change follows lane_change_active on the entry frame too, not only for cause 'laneChange'
    for kw in ({'v': PLAN_MIN_SPEED - 0.1}, {'v': 22 * CV.MPH_TO_MS}):
      d = Drive(2, min_speed=25)
      d.step(left=True, lc=True, **kw)
      assert d.b.state == 'hold' and d.b.by_lane_change, kw
      assert first_false(d.run(400)) == REF3
    d = Drive(1)
    d.step(left=True, lc=True)
    assert d.b.by_lane_change and first_false(d.run(400)) == REF3


class _Pair:
  """The verbatim copy of today's code and one BlinkerPauseLateral, stepped on the same float64 frames (lane keeping
  conditions by default: model on the wheel, quiet hands)."""
  def __init__(self, mode, delay=3, min_speed=20, align_allowed=False, **kw):
    self.ref = _ReferenceBlinker(min_speed=min_speed, delay=delay)
    self.b = make(mode, delay=delay, min_speed=min_speed, align_allowed=align_allowed, **kw)
    self.t = 0
    self.log = []

  def step(self, v, left=False, right=False, tq=0.0, wheel=0.0, model=0.0, lc=False, same_frame=False):
    if not same_frame:
      self.t += 1
    cs = SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=right, steeringTorque=tq, steeringAngleDeg=wheel, steeringRateDeg=0.0)
    r = self.ref.update(cs) if not same_frame else self.log[-1][0]
    out = self.b.update(cs, frame_time=self.t, model_angle_deg=model, lane_change_active=lc)
    if not same_frame:
      self.log.append((r, out))
    return r, out

  def run(self, n, **kw):
    return [self.step(**kw) for _ in range(n)]


def _toggles(xs):
  return sum(a != b for a, b in itertools.pairwise(xs))


def _approach_and_cross(p, thr, left=True, right=False, after=600, cross_left=None, cross_right=None):
  """Lane keeping below thr with the signal on, then over thr with it still on; returns the crossing frame's index."""
  below, above = thr - 0.3, thr + 0.3
  assert not any(o for _, o in p.run(100, v=below, left=left, right=right))       # mode 2 keeps the lane inside C
  i = len(p.log)
  p.step(above, left=left if cross_left is None else cross_left, right=right if cross_right is None else cross_right)
  p.run(after, v=above, left=left if cross_left is None else cross_left, right=right if cross_right is None else cross_right)
  return i


class TestLeavingTheBandUpward(OpenpilotTestCase):
  """DESIGN rev 3, "leaving the band upward with the signal still on" (fix round 2, F9)."""

  def test_frame_identical_to_mode0_after_the_crossing(self):
    for min_mph in (15, 20):
      thr = min_mph * CV.MPH_TO_MS
      for delay in (0, 1, 3, 10):
        p = _Pair(2, delay=delay, min_speed=min_mph)
        i = _approach_and_cross(p, thr, after=delay * 100 + 300)
        p.run(400, v=thr + 0.3)                                     # signal off afterwards, alignment impossible
        assert [r for r, _ in p.log[i:]] == [o for _, o in p.log[i:]], (min_mph, delay)
        if delay == 0:
          assert p.log[i] == (False, False)                         # mode 0 is not paused on that frame: neither is mode 2
        else:
          assert p.log[i] == (True, True) and p.b.last_end == 'delay'
        assert sum(o for _, o in p.log[i:]) == sum(r for r, _ in p.log[i:])

  def test_the_hold_is_cause_blinker_and_starts_on_the_crossing_frame(self):
    p = _Pair(2, delay=3)
    thr = 20 * CV.MPH_TO_MS
    p.run(100, v=thr - 0.3, left=True)
    assert p.b.state == 'idle'
    assert p.step(thr + 0.3, left=True) == (True, True)
    assert p.b.state == 'hold' and p.b.hold_cause == 'blinker'

  def test_min_speed_25_the_entry_was_already_todays(self):
    # with min_speed 25 mph the band ends at 20 mph (today's entry inside C); 25 mph is crossed from that hold
    p = _Pair(2, delay=3, min_speed=25)
    p.run(100, v=15 * CV.MPH_TO_MS, left=True)
    assert p.b.state == 'idle'
    i = len(p.log)
    for k in range(400):                                             # accelerate 18 -> 28 mph with the signal on
      p.step((18 + k * 10 / 400) * CV.MPH_TO_MS, left=True)
    p.run(500, v=28 * CV.MPH_TO_MS)
    j = next(n for n in range(i, len(p.log)) if p.log[n][1])
    assert p.log[j][0] and all(r == o for r, o in p.log[j:])
    assert 19.9 < (18 + (j - i) * 10 / 400) < 20.1

  def test_alignment_still_needs_both_blinkers_off(self):
    p = _Pair(2, delay=3, align_allowed=True)
    thr = 20 * CV.MPH_TO_MS
    i = _approach_and_cross(p, thr, after=150)                       # signal still on: alignment ruled out
    assert all(r == o for r, o in p.log[i:])
    k = len(p.log)
    p.run(100, v=thr + 0.3)                                          # signal off, on the path: may end early, as mode 1
    outs = [o for _, o in p.log[k:]]
    assert p.b.last_end == 'aligned' and first_false(outs) == N_ALIGN - 1
    assert all(r for r, _ in p.log[k:])                              # mode 0 still paused there

  def test_signal_off_ends_C_no_hold(self):
    p = _Pair(2, delay=3)
    p.run(100, v=5.0, left=True)
    outs = p.run(400, v=5.0)
    assert not any(o for _, o in outs) and outs[0][0]                 # mode 0 pauses for the delay; mode 2 stays on
    assert p.b.state == 'idle'

  def test_hazards_at_the_crossing_no_hold(self):
    p = _Pair(2, delay=3)
    thr = 20 * CV.MPH_TO_MS
    p.run(100, v=thr - 0.3, left=True)
    outs = p.run(300, v=thr + 0.3, left=True, right=True)
    assert not any(o for _, o in outs) and p.b.state == 'idle'

  def test_hazards_ending_C_below_the_threshold_no_hold(self):
    p = _Pair(2, delay=3)
    p.run(100, v=5.0, left=True)
    assert not any(o for _, o in p.run(300, v=5.0, left=True, right=True))

  def test_side_flip_at_the_crossing(self):
    p = _Pair(2, delay=3)
    i = _approach_and_cross(p, 20 * CV.MPH_TO_MS, cross_left=False, cross_right=True, after=500)
    assert p.log[i] == (True, True) and all(r == o for r, o in p.log[i:])

  def test_C_again_after_the_crossing_is_the_normal_hold(self):
    p = _Pair(2, delay=3)
    thr = 20 * CV.MPH_TO_MS
    i = _approach_and_cross(p, thr, after=50)
    p.run(100, v=thr - 0.3, left=True)                               # back under: HOLD in C
    assert p.b.state == 'hold' and p.b.wait_timer == 3
    p.run(500, v=thr + 0.3)
    assert all(r == o for r, o in p.log[i:])

  def test_dithering_around_the_threshold(self):
    for min_mph in (15, 20):
      thr = min_mph * CV.MPH_TO_MS
      p = _Pair(2, delay=3, min_speed=min_mph)
      holds = 0
      first = None
      for phase in range(3):
        prev = p.b.state
        p.run(100, v=thr - 1.0, left=True)                            # into the band: lane keeping (IDLE inside C)
        assert p.b.state == 'idle' and not p.log[-1][1], (min_mph, phase)
        for k in range(1000):                                        # 10 s of +-0.4 m/s around the threshold, signal on
          prev = p.b.state
          p.step(thr + 0.4 * math.sin(2 * math.pi * k / 37), left=True)
          if prev == 'idle' and p.b.state == 'hold':
            holds += 1
            assert p.b.hold_cause == 'blinker'
            first = len(p.log) - 1 if first is None else first
        p.run(400, v=thr + 1.0, left=True)                           # above, signal on, until the delay runs out
        p.run(50, v=thr + 1.0)
        assert p.b.state == 'idle'
      assert holds == 3, (min_mph, holds)                            # one per upward crossing from IDLE, no more
      # from the first crossing on, mode 2 differs from mode 0 only by keeping the lane inside C after a finished hold
      seg = p.log[first:]
      assert all(r or not o for r, o in seg)
      assert _toggles([o for _, o in seg]) <= _toggles([r for r, _ in seg]) + 2 * 2   # + one off/on pair per later band entry

  def test_frame_guard_at_the_crossing(self):
    p = _Pair(2, delay=3)
    thr = 20 * CV.MPH_TO_MS
    p.run(100, v=thr - 0.3, left=True)
    p.step(thr + 0.3, left=True)
    w = p.b.wait_timer
    assert p.step(thr + 0.3, left=True, same_frame=True)[1] is True and p.b.wait_timer == w
    p.run(500, v=thr + 0.3, left=True)
    assert all(r == o for r, o in p.log[100:])

  def test_delay_changed_on_the_crossing_frame_follows_mode0(self):
    # mode 0's timer was set on the last C frame; a new delay only applies from the next C frame
    p = _Pair(2, delay=3)
    thr = 20 * CV.MPH_TO_MS
    p.run(100, v=thr - 0.3, left=True)
    p.ref.reengage_delay = p.b.reengage_delay = 10
    i = len(p.log)
    p.run(1200, v=thr + 0.3, left=True)
    assert all(r == o for r, o in p.log[i:]) and sum(o for _, o in p.log[i:]) == REF3     # the old delay, 3 s

  def test_enabled_off_across_the_crossing_follows_mode0(self):
    p = _Pair(2, delay=3)
    thr = 20 * CV.MPH_TO_MS
    p.run(100, v=thr - 0.3, left=True)
    p.ref.enabled = p.b.enabled = False
    p.run(50, v=thr + 0.3, left=True)
    p.ref.enabled = p.b.enabled = True
    i = len(p.log)
    p.run(500, v=thr + 0.3, left=True)
    assert p.log[i] == (True, True) and all(r == o for r, o in p.log[i:])

  def test_switch_from_mode0_starts_without_a_stale_C(self):
    # 0 -> 2 with today's timer at 0 (delay 0): nothing inherited, and the next C end must not invent a hold
    p = _Pair(0, delay=0)
    p.run(100, v=5.0, left=True)
    p.b.mode = 2
    assert p.step(20 * CV.MPH_TO_MS + 0.3, left=True) == (False, False) and p.b.state == 'idle'

  def test_the_upward_hold_starts_fresh(self):
    # mutation run: the entry must not inherit since_c_end or by_lane_change from an earlier hold
    p = _Pair(2, delay=3, align_allowed=True)
    thr = 20 * CV.MPH_TO_MS
    p.run(100, v=thr - 0.3, left=True)
    p.step(thr - 0.3, left=True, lc=True)                            # a lane-change hold inside C ...
    assert p.b.hold_cause == 'laneChange' and p.b.by_lane_change
    p.run(400, v=thr + 0.3)                                          # ... ended by the delay
    assert p.b.state == 'idle' and p.b.last_end == 'delay' and p.b.since_c_end > 3
    p.run(100, v=thr - 0.3, left=True)                               # a new spell: lane keeping, then over the threshold
    p.step(thr + 0.3, left=True)
    assert p.b.hold_cause == 'blinker' and not p.b.by_lane_change and abs(p.b.since_c_end - DT) < 1e-9
    p.run(50, v=thr + 0.3)                                           # signal off, on the path: may resume by alignment
    assert p.b.last_end == 'aligned'

  def test_mode1_unaffected(self):
    for delay in (0, 1, 3, 10):
      p = _Pair(1, delay=delay)
      thr = 20 * CV.MPH_TO_MS
      p.run(100, v=thr - 0.3, left=True)
      p.run(delay * 100 + 300, v=thr + 0.3, left=True)
      p.run(300, v=thr + 0.3)
      assert all(r == o for r, o in p.log), delay                      # alignment impossible: mode 1 == mode 0


def _random_sequence(rng: random.Random, n: int):
  """carState-like frames with blinker spells, threshold crossings, torque bursts, wheel/model excursions and
  missing/NaN model angles, built as segments so that the interesting states actually occur."""
  thr = 20 * CV.MPH_TO_MS
  frames = []
  v = rng.uniform(2.0, 12.0)
  wheel = 0.0
  while len(frames) < n:
    seg = rng.randint(5, 250)
    blink = rng.choice(['none', 'none', 'left', 'right', 'both', 'flip'])
    v_target = rng.choice([rng.uniform(0.0, thr - 0.5), rng.uniform(thr - 0.3, thr + 0.3), rng.uniform(thr, 15.0), 2.4, 2.6,
                           rng.uniform(1.5, 3.5), 0.0, rng.uniform(10.5, 14.0), rng.uniform(14.0, 25.0)])
    tq_mode = rng.choice(['quiet', 'quiet', 'light', 'burst', 'fast', 'nan'])
    model_mode = rng.choice(['track', 'track', 'track', 'off', 'none', 'nan', 'big'])
    lc = rng.random() < 0.12
    rate_base = rng.choice([0.0, 10.0, 60.0])
    for k in range(seg):
      v += (v_target - v) * 0.05 + rng.gauss(0, 0.02)
      wheel += rng.gauss(0, 1.5) - 0.02 * wheel
      if rng.random() < 0.01:
        wheel = rng.uniform(-60, 60)
      left = blink in ('left', 'both') or (blink == 'flip' and k < seg // 2)
      right = blink in ('right', 'both') or (blink == 'flip' and k >= seg // 2)
      if tq_mode == 'quiet':
        tq = rng.gauss(0, 150)
      elif tq_mode == 'light':
        tq = rng.gauss(0, 500)
      elif tq_mode == 'burst':
        tq = rng.choice([1, -1]) * rng.uniform(700, 1100) if rng.random() < 0.6 else rng.gauss(0, 200)
      elif tq_mode == 'fast':
        tq = rng.choice([1, -1]) * rng.uniform(1400, 2500)
      else:
        tq = math.nan if rng.random() < 0.3 else rng.gauss(0, 300)
      if model_mode == 'track':
        model = wheel + rng.gauss(0, 2)
      elif model_mode == 'off':
        model = wheel + rng.uniform(-30, 30)
      elif model_mode == 'none':
        model = None if rng.random() < 0.5 else wheel
      elif model_mode == 'nan':
        model = math.nan if rng.random() < 0.5 else wheel
      else:
        model = rng.uniform(-40, 40)
      rate = rng.gauss(0, rate_base) if rng.random() > 0.002 else math.nan
      w = wheel if rng.random() > 0.002 else math.nan
      frames.append((max(v, 0.0), left, right, tq, w, rate, model, lc))
  return frames[:n]


class TestInvariantProperty(OpenpilotTestCase):
  SEQS = 200
  FRAMES = 3000

  def _check(self, mode_switching: bool, param_switching: bool = False, seqs: int | None = None):
    seqs = seqs or self.SEQS
    rng = random.Random(20261220 + int(mode_switching) + 2 * int(param_switching))
    counts = {'frames': 0, 'ref_pause': 0, 'newly_on': {1: 0, 2: 0}, 'aligned': {1: 0, 2: 0}, 'causes': set(), 'dup': 0,
              'param_changes': 0, 'disabled_frames': 0, 'upper_edge_entries': 0, 'ltd_entries': 0, 'f9_checked': 0}
    for s in range(seqs):
      delay = rng.choice([0, 1, 2, 3, 3, 5])
      ref = _ReferenceBlinker(delay=delay)
      m0 = make(0, delay=delay)
      ms = {1: make(1, delay=delay), 2: make(2, delay=delay)}
      offset = rng.uniform(-3, 3)
      one_since_C = False      # exactly one blinker (either side) on every frame since the last enabled C frame
      for i, (v, left, right, tq, wheel, rate, model, lc) in enumerate(_random_sequence(rng, self.FRAMES)):
        cs = SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=right, steeringTorque=tq,
                             steeringAngleDeg=wheel + offset, steeringRateDeg=rate)
        if param_switching and rng.random() < 0.003:
          # the same param change reaches every instance, as get_params would deliver it (LaneTurnDesire only matters
          # to the new modes); R2 m6
          counts['param_changes'] += 1
          what = rng.choice(['enabled', 'delay', 'min_speed', 'metric', 'ltd'])
          val = {'enabled': rng.random() < 0.7, 'delay': rng.choice([0, 1, 3, 10]), 'min_speed': rng.choice([0, 5, 20, 30, 255]),
                 'metric': rng.random() < 0.5, 'ltd': rng.random() < 0.5}[what]
          for b in (ref, m0, *ms.values()):
            if what == 'enabled':
              b.enabled = val
            elif what == 'delay':
              b.reengage_delay = val
            elif what == 'min_speed':
              b.min_speed = val
            elif what == 'metric':
              b.is_metric = val
            elif b is not ref:
              b.lane_turn_desire = val
        counts['disabled_frames'] += not ref.enabled
        one = left != right
        C_ref = one and v < ref.min_speed * (CV.KPH_TO_MS if ref.is_metric else CV.MPH_TO_MS)
        if ref.enabled and C_ref:
          one_since_C = True
        elif not one:
          one_since_C = False
        r = ref.update(cs)
        assert m0.update(cs, frame_time=i, angle_offset_deg=offset, model_angle_deg=model, lane_change_active=lc) == r, (s, i)
        if mode_switching and rng.random() < 0.004:
          for b in ms.values():
            b.mode = rng.choice([0, 1, 2])
        for k, b in ms.items():
          prev_state = b.state
          out = b.update(cs, frame_time=i, angle_offset_deg=offset, model_angle_deg=model, lane_change_active=lc)
          assert (not out) or r, f"mode {k} paused where mode 0 does not: seq {s} frame {i}"
          if b.mode in (1, 2) and rng.random() < 0.01:          # mode 0 is today's code: no frame guard
            counts['dup'] += 1
            assert b.update(cs, frame_time=i, angle_offset_deg=offset, model_angle_deg=model, lane_change_active=lc) == out
          if r and not out:
            counts['newly_on'][k] += 1
          # F9 (DESIGN rev 3, "leaving the band upward"): after C ends with exactly one blinker on throughout (side flips
          # allowed: C itself is side-agnostic), mode 2 pauses wherever mode 0 does. Scoped out, on purpose: (1) hazards
          # ending C -- both blinkers on is not a signal, no hold is the specified behaviour; (2) signal off below the
          # threshold with the wheel never taken, then on again at/above it -- lateral is on when the signal returns
          # above 20 mph, so the lane-change logic arms through its ordinary path; nothing to restore, so no pause.
          # No exception for an alignment resume: with a blinker on it cannot fire.
          if (k == 2 and b.mode == 2 and not b.lane_turn_desire and ref.enabled and not C_ref and one_since_C and r):
            counts['f9_checked'] += 1
            assert out, f"F9: mode 2 on where mode 0 pauses after C ended with the signal on: seq {s} frame {i}"

          if k == 2 and prev_state == 'idle' and b.state == 'hold' and b.hold_cause == 'blinker' and b.mode == 2:
            if b.lane_turn_desire:
              counts['ltd_entries'] += 1                        # mode 2 entered as mode 1 (LaneTurnDesire)
            elif v >= bpl.LANE_CHANGE_SPEED_MIN:
              counts['upper_edge_entries'] += 1                 # mode 2 entered as today at/above 20 mph
          if prev_state == 'hold' and b.state == 'idle' and b.last_end == 'aligned':
            counts['aligned'][k] += 1
          if b.hold_cause:
            counts['causes'].add(b.hold_cause)
        counts['frames'] += 1
        counts['ref_pause'] += r
    print(f"\nproperty (switching={mode_switching}): {counts}")
    assert counts['frames'] == seqs * self.FRAMES
    assert 0.05 * counts['frames'] < counts['ref_pause'] < 0.95 * counts['frames']
    for k in (1, 2):
      assert counts['newly_on'][k] > 1000, counts
    assert counts['causes'] >= {'blinker', 'steer', 'plan', 'laneChange', 'slow'} | ({'mode0'} if mode_switching else set())
    assert counts['dup'] > 1000
    assert counts['f9_checked'] > 1000, counts
    if param_switching:
      assert counts['param_changes'] > 1000 and counts['disabled_frames'] > 10000, counts
      assert counts['upper_edge_entries'] > 10 and counts['ltd_entries'] > 10, counts
    return counts

  def test_new_modes_pause_only_where_mode0_does(self):
    # rev 3 moved part of the speed mix outside the lane-keeping band (slow / >= 20 mph); twice the sequences keep the
    # alignment-resume coverage above the same floor rather than lowering it
    c = self._check(False, seqs=2 * self.SEQS)
    assert c['aligned'][1] > 50 and c['aligned'][2] > 50, c

  def test_invariant_with_mode_switches(self):
    self._check(True)

  def test_invariant_with_param_changes(self):
    self._check(True, param_switching=True)

  def test_mode1_without_alignment_equals_mode0(self, monkeypatch):
    monkeypatch.setattr(bpl, 'ALIGN_TOL', -1.0)
    rng = random.Random(7)
    pauses = 0
    for s in range(self.SEQS):
      delay = rng.choice([0, 1, 2, 3, 5])
      ref, b = _ReferenceBlinker(delay=delay), make(1, delay=delay)
      for i, (v, left, right, tq, wheel, rate, model, lc) in enumerate(_random_sequence(rng, self.FRAMES)):
        cs = SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=right, steeringTorque=tq, steeringAngleDeg=wheel,
                             steeringRateDeg=rate)
        r = ref.update(cs)
        assert b.update(cs, frame_time=i, angle_offset_deg=0.0, model_angle_deg=model, lane_change_active=lc) == r, (s, i)
        pauses += r
      assert b.last_end != 'aligned'
    assert pauses > 10000
