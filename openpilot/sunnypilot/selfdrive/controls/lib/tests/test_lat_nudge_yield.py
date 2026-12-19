"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ported from the Odyssey fork (e70e02f9c2, sunnypilot/selfdrive/controls/lib/tests/test_lat_nudge_yield.py),
converted from pytest to OpenpilotTestCase.
"""
import numpy as np
import builtins
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase

from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import RELEASE_GRACE
from openpilot.sunnypilot.selfdrive.controls.lib.lat_nudge_yield import (
  LatNudgeYield, sanitize_yield_counts, YIELD_ONSET, YIELD_COUNTS_DEFAULT)


class approx:
  """Stand-in for pytest.approx(expected, abs=tol): this tree's runner has no pytest."""
  def __init__(self, expected, abs=1e-12):  # noqa: A002
    self.expected, self.tol = expected, abs

  def __eq__(self, other):
    return builtins.abs(other - self.expected) <= self.tol

  def __repr__(self):
    return f"{self.expected} +- {self.tol}"


DT = 0.01
SIDES = parameterized.expand([1, -1], names=["s"], ids=lambda s: "left" if s > 0 else "right")


def make():
  y = LatNudgeYield(dt=DT)
  y.counts = YIELD_COUNTS_DEFAULT
  return y


def run(y, n, mode=3, lat_active=True, label=True, u=0.9, angle=30.0, torque=-1200.0, v=10.0):
  out = u
  for _ in range(n):
    out = y.update(mode, lat_active, label, u, angle, torque, v)
  return out


class TestYield(OpenpilotTestCase):
  @parameterized.expand([0, 1, 2], names=["mode"])
  def test_modes_below_3_passthrough(self, mode):
    y = make()
    for u in (0.9, -0.9, 0.0, 0.3):
      assert run(y, 50, mode=mode, u=u) == u
    assert y.y == 0.0 and y.violations == 0

  @SIDES
  def test_yield_reduces_into_turn_command(self, s):
    y = make()
    out = run(y, 200, u=0.9 * s, angle=30.0 * s, torque=-1200.0 * s)
    want = 0.9 - (1200 - YIELD_ONSET) / YIELD_COUNTS_DEFAULT
    assert out * s == approx(want, abs=0.02)
    assert y.violations == 0

  @SIDES
  def test_hard_push_removes_all_but_never_reverses(self, s):
    y = make()
    out = run(y, 300, u=0.6 * s, angle=30.0 * s, torque=-3500.0 * s)
    assert out == 0.0

  @SIDES
  def test_no_yield_below_onset(self, s):
    y = make()
    assert run(y, 100, u=0.9 * s, angle=30.0 * s, torque=-400.0 * s) == 0.9 * s
    assert y.y == 0.0

  @SIDES
  def test_driver_into_turn_no_yield(self, s):
    y = make()
    assert run(y, 100, u=0.9 * s, angle=30.0 * s, torque=2000.0 * s) == 0.9 * s

  @SIDES
  def test_command_toward_centre_untouched(self, s):
    # controller already steering toward centre while the driver nudges hard: nothing to take away,
    # and above all nothing to ADD (the defect in the first yield formula)
    y = make()
    assert run(y, 100, u=-0.5 * s, angle=30.0 * s, torque=-2500.0 * s) == -0.5 * s
    assert y.violations == 0

  @SIDES
  def test_rise_is_filtered(self, s):
    y = make()
    out1 = run(y, 1, u=0.9 * s, angle=30.0 * s, torque=-3000.0 * s)
    assert abs(out1) > 0.8          # one cycle moves the command by < 0.1
    out15 = run(y, 14, u=0.9 * s, angle=30.0 * s, torque=-3000.0 * s)
    assert 0.2 < abs(out15) < 0.5   # ~63 % of the way after one time constant

  @SIDES
  def test_decay_not_snap(self, s):
    y = make()
    run(y, 300, u=1.0 * s, angle=30.0 * s, torque=-3500.0 * s)
    assert y.y == approx(1.0, abs=1e-3)
    prev = y.y
    run(y, 1, u=1.0 * s, angle=30.0 * s, torque=0.0)
    assert y.y >= prev - DT / RELEASE_GRACE - 1e-9
    run(y, int(RELEASE_GRACE / DT) + 1, u=1.0 * s, angle=30.0 * s, torque=0.0)
    assert y.y == 0.0

  @SIDES
  def test_label_false_decays_only(self, s):
    y = make()
    run(y, 300, u=1.0 * s, angle=30.0 * s, torque=-3500.0 * s)
    prev = y.y
    out = run(y, 1, label=False, u=1.0 * s, angle=30.0 * s, torque=-3500.0 * s)
    assert prev - DT / RELEASE_GRACE - 1e-9 <= y.y < prev
    assert abs(out) < 0.05          # still yielding; the command comes back gradually

  @SIDES
  def test_small_angle_and_speed_gates(self, s):
    for kw in ({"angle": 3.0 * s}, {"v": 2.0}, {"v": 20.0}):
      y = make()
      args = {"u": 0.9 * s, "angle": 30.0 * s, "torque": -2500.0 * s}
      args.update(kw)
      assert run(y, 100, **args) == 0.9 * s

  @SIDES
  def test_reset_when_inactive(self, s):
    y = make()
    run(y, 300, u=1.0 * s, angle=30.0 * s, torque=-3500.0 * s)
    assert run(y, 1, lat_active=False, u=0.7 * s, angle=30.0 * s, torque=-3500.0 * s) == 0.7 * s
    assert y.y == 0.0

  @SIDES
  def test_mode_switch_mid_yield(self, s):
    y = make()
    run(y, 300, u=1.0 * s, angle=30.0 * s, torque=-3500.0 * s)
    assert run(y, 1, mode=1, u=1.0 * s, angle=30.0 * s, torque=-3500.0 * s) == 1.0 * s
    assert y.y == 0.0

  @SIDES
  def test_zero_crossing(self, s):
    y = make()
    run(y, 300, u=1.0 * s, angle=30.0 * s, torque=-3500.0 * s)
    for a in np.linspace(6.0, -6.0, 121):
      u = 0.8 * s
      out = y.update(3, True, True, u, a * s, -3500.0 * s, 10.0)
      assert abs(out) <= abs(u) + 1e-9 and out * u >= 0.0
    assert y.violations == 0

  @SIDES
  def test_s_bend_no_carryover(self, s):
    y = make()
    run(y, 300, u=1.0 * s, angle=30.0 * s, torque=-3500.0 * s)
    assert y.y > 0.99
    # wheel is now on the other side of centre, controller steering into the NEW curve, driver not pushing
    out = run(y, 1, u=-0.8 * s, angle=-20.0 * s, torque=0.0)
    assert out == -0.8 * s and y.y == 0.0

  @SIDES
  def test_sign_change_is_step_free(self, s):
    y = make()
    run(y, 300, u=0.2 * s, angle=10.0 * s, torque=-3500.0 * s)
    prev = None
    for a in np.linspace(5.0, -5.0, 201):
      u = (0.2 if a > 0 else -0.2) * s      # controller follows the curve through centre
      out = y.update(3, True, True, u, a * s, 0.0, 10.0)
      if prev is not None and (a > 0.05 or a < -0.05):
        assert abs(out - prev[0]) <= abs(u - prev[1]) + DT / RELEASE_GRACE + 1e-9
      prev = (out, u)

  def test_monotone_in_push(self):
    prev = None
    for push in range(0, 3001, 100):
      out = run(make(), 400, u=0.9, angle=30.0, torque=-float(push))
      if prev is not None:
        assert out <= prev + 1e-9
      prev = out

  def test_nan_inputs_pass_through(self):
    y = make()
    assert np.isnan(run(y, 1, u=float('nan')))
    assert run(y, 5, u=0.5, torque=float('nan')) == 0.5
    assert y.violations == 0

  def test_never_adds_or_flips_random(self):
    rng = np.random.default_rng(20261128)
    for _ in range(200):
      y = make()
      y.counts = int(rng.choice([500, 1500, 4000]))
      angle = rng.uniform(-90, 90)
      u = rng.uniform(-1, 1)
      for _ in range(300):
        # piecewise-smooth signals with occasional jumps
        if rng.random() < 0.05:
          angle = rng.uniform(-90, 90)
        if rng.random() < 0.05:
          u = rng.uniform(-1, 1)
        angle += rng.normal(0, 0.5)
        u = float(np.clip(u + rng.normal(0, 0.05), -1, 1))
        torque = rng.uniform(-4000, 4000)
        out = y.update(3, bool(rng.random() < 0.95), bool(rng.random() < 0.8), u, angle, torque, rng.uniform(0, 30))
        assert abs(out) <= abs(u) + 1e-9
        assert out * u >= 0.0
        assert 0.0 <= y.y <= 1.0
      assert y.violations == 0

  def test_sanitize_yield_counts(self):
    for raw, want in [(None, 1500), (100, 500), (9999, 4000), ("abc", 1500), (1500, 1500), ("800", 800), (b"2000", 2000),
                      (float('nan'), 1500), (True, 1500), (-5, 500), (1234.7, 1234)]:
      assert sanitize_yield_counts(raw) == want, raw
