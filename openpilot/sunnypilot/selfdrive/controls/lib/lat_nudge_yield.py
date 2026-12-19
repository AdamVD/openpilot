"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import MIN_SPEED, MAX_SPEED, KEEP_ANGLE, RELEASE_GRACE

# LatNudgeMode 3: yield to an outward nudge inside a held curve.
#
# On a tight loop the PID rails into the turn (it wants the inside line) and the EPS under an LKAS
# request is 2-4x stiffer to move than in manual, so centring the lane by hand takes ~1,500 counts
# for a few degrees (lateral/PROPOSAL_steering.md, R4). While the plan still wants the turn ("label",
# computed by CurveExitPauseLateral) and the driver pushes toward centre, take a fraction of the
# INTO-TURN command away in proportion to that push, so the wheel can move.
#
# Invariant: the result never has a larger magnitude than the controller output and never the
# opposite sign. `violations` counts any cycle that would have broken it (and that cycle is passed
# through unmodified); it is logged and must stay 0.

YIELD_ONSET = 450            # counts of driver torque toward centre before any yield
YIELD_TAU = 0.15             # s, first-order low-pass on the way up
YIELD_COUNTS_DEFAULT = 1500  # counts above onset that remove a full-scale into-turn command
YIELD_COUNTS_MIN = 500
YIELD_COUNTS_MAX = 4000


def sanitize_yield_counts(raw) -> int:
  """LatNudgeYieldCounts clamped to [MIN, MAX]; anything that is not a finite number is the default."""
  if isinstance(raw, bool):
    return YIELD_COUNTS_DEFAULT
  if isinstance(raw, (bytes, bytearray)):
    try:
      raw = raw.decode()
    except UnicodeDecodeError:
      return YIELD_COUNTS_DEFAULT
  if isinstance(raw, str):
    try:
      raw = float(raw.strip())
    except ValueError:
      return YIELD_COUNTS_DEFAULT
  if not isinstance(raw, (int, float)) or not math.isfinite(raw):
    return YIELD_COUNTS_DEFAULT
  return int(min(max(raw, YIELD_COUNTS_MIN), YIELD_COUNTS_MAX))


class LatNudgeYield:
  def __init__(self, dt: float = DT_CTRL):
    self.params = Params()
    self.dt = dt
    self.counts = YIELD_COUNTS_DEFAULT
    self.y = 0.0
    self.side = 0.0     # side of centre the current yield was earned on
    self.violations = 0
    self.get_params()

  def get_params(self) -> None:
    try:
      self.counts = sanitize_yield_counts(self.params.get("LatNudgeYieldCounts", return_default=True))
    except Exception:
      self.counts = YIELD_COUNTS_DEFAULT

  def update(self, mode: int, lat_active: bool, label: bool, u: float, angle_deg: float, steering_torque: float, v_ego: float) -> float:
    """Returns the torque command to send. `u` is the lateral controller output (-1..1, +left),
    `angle_deg` the offset-corrected wheel angle (+left), `steering_torque` carState.steeringTorque."""
    if not lat_active or mode < 3 or not math.isfinite(u):
      self.y = 0.0
      return u

    sgn = (1.0 if angle_deg > 0 else -1.0) if abs(angle_deg) > 1e-3 else 0.0
    torque_to_center = -steering_torque * sgn

    # a yield earned in one curve must not thin the assist in the next one (S-bend). Dropping it at the sign
    # change is step-free: whatever was being removed pointed into the OLD side, which is toward centre now.
    if sgn != 0.0 and sgn != self.side:
      self.y = 0.0
      self.side = sgn

    y_raw = 0.0
    if label and MIN_SPEED < v_ego < MAX_SPEED and abs(angle_deg) > KEEP_ANGLE and math.isfinite(torque_to_center):
      y_raw = min(max((torque_to_center - YIELD_ONSET) / self.counts, 0.0), 1.0)

    if y_raw > self.y:
      self.y += (y_raw - self.y) * self.dt / (YIELD_TAU + self.dt)
    else:
      # give the command back gradually (full scale over the pause's release grace), never a snap
      self.y = max(y_raw, self.y - self.dt / RELEASE_GRACE)
    self.y = min(max(self.y, 0.0), 1.0)

    into_turn = max(u * sgn, 0.0)            # only the part of the command that points into the turn
    u_eff = u - sgn * min(self.y, into_turn)

    if abs(u_eff) > abs(u) + 1e-9 or u_eff * u < 0.0:
      self.violations += 1
      return u
    return u_eff
