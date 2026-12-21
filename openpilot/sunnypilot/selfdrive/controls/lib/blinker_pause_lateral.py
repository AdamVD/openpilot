"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from opendbc.car.structs import car

from openpilot.common.constants import CV
from openpilot.common.params import Params

# BlinkerPauseMode (Odyssey fork, op1/blinker/DESIGN.md rev 2). Call C = "exactly one blinker on and below
# BlinkerMinLateralControlSpeed".
#   0  today's rule, byte for byte: lateral off while C, and for BlinkerLateralReengageDelay seconds after.
#   1  the pause starts as today; after C it ends when the wheel is back on the model's path (aligned for ALIGN_TIME),
#      at the latest after the delay.
#   2  as 1, but inside C lateral keeps the lane until the wheel is taken: the driver steering (either direction), the
#      plan wanting more than lane keeping (wheel or model angle past LANE_MAX_ANGLE, or no model angle), or a lane
#      change in progress. Then the pause holds for as long as C holds, and ends as in mode 1.
# Invariant: in modes 1 and 2 this class only pauses on frames where mode 0 pauses (it can only turn lateral ON
# earlier). Anything non-finite reads as "driver steering" / "off lane" / "not aligned", i.e. toward today's rule.

STEER_TORQUE = 800       # counts, |driver torque| above this is "the driver is steering" (entry and the quiet-hands term)
ENTRY_TIME = 0.10        # s of (leaky) sustained steering before the hand-off
ENTRY_LEAK = 3.0         # the entry timer decays this much faster than it builds
FAST_TORQUE = 1500       # counts, |driver torque| above this ...
FAST_TIME = 0.03         # ... for this long (plain) hands off at once
LANE_MAX_ANGLE = 20.0    # deg, |wheel| or |model| angle above this is not lane keeping (mode 2 hand-off)
ALIGN_TOL = 8.0          # deg, |model - wheel| at or below this is "on the path"
ALIGN_MAX_ANGLE = 30.0   # deg, |wheel| at or below this
ALIGN_MAX_RATE = 45.0    # deg/s, |wheel rate| at or below this
ALIGN_TIME = 0.2         # s the aligned condition must hold (plain; resets on a false frame)
ALIGN_MIN_SPEED = 2.5    # m/s, the model's curvature is not a plan below this (modeld divides by max(2.5, v)^2)

MAX_MODE = 2
IDLE = 'idle'
HOLD = 'hold'
_EPS = 1e-9              # timers accumulate dt; without this 10 x 0.01 s reads 0.0999.. and fires a frame late


def sanitize_blinker_mode(raw) -> int:
  """BlinkerPauseMode as an int in 0..2; anything missing, malformed or out of range is 0 (today's rule)."""
  if isinstance(raw, bool):
    return 0
  if isinstance(raw, (bytes, bytearray)):
    try:
      raw = raw.decode()
    except UnicodeDecodeError:
      return 0
  if isinstance(raw, str):
    try:
      raw = int(raw.strip())
    except ValueError:
      return 0
  if isinstance(raw, float):
    if not raw.is_integer():
      return 0
    raw = int(raw)
  if not isinstance(raw, int):
    return 0
  return raw if 0 <= raw <= MAX_MODE else 0


class BlinkerPauseLateral:
  def __init__(self):
    self.params = Params()

    self.enabled = self.params.get_bool("BlinkerPauseLateralControl")
    self.is_metric = self.params.get_bool("IsMetric")
    self.min_speed = 0
    self.reengage_delay = 0
    self.blinker_off_timer = 0.0

    # BlinkerPauseMode 1/2
    self.mode = self._read_mode()
    self.align_allowed = False      # set by ControlsExt: only with the stock model runner (DESIGN Note 5)
    self.state = IDLE
    self.hold_cause: str | None = None   # current hold: 'blinker' | 'steer' | 'plan' | 'laneChange' | 'mode0' (inherited); None in IDLE
    self.last_end: str | None = None     # why the last hold ended: 'aligned' | 'delay' | 'mode0' (switched to mode 0)
    self.by_lane_change = False
    self.steer_timer = 0.0
    self.fast_timer = 0.0
    self.wait_timer = 0.0
    self.align_timer = 0.0
    self.since_c_end = 0.0          # s since C last ended, while in HOLD (for the transition log)
    self._mode_applied = 0          # the mode the last enabled update() ran in
    self._last_frame_time = None

  def _read_mode(self) -> int:
    try:
      return sanitize_blinker_mode(self.params.get("BlinkerPauseMode", return_default=True))
    except Exception:
      return 0

  def get_params(self) -> None:
    self.enabled = self.params.get_bool("BlinkerPauseLateralControl")
    self.is_metric = self.params.get_bool("IsMetric")
    self.min_speed = self.params.get("BlinkerMinLateralControlSpeed", return_default=True)
    self.reengage_delay = self.params.get("BlinkerLateralReengageDelay", return_default=True)
    self.mode = self._read_mode()

  def _switch_mode(self, old: int, new: int) -> None:
    """DESIGN Note (2)."""
    if old == 0:
      if self.blinker_off_timer > 0:
        self._enter_hold('mode0')
        self.wait_timer = self.blinker_off_timer
      else:
        self.state = IDLE
        self.hold_cause = None
      self.steer_timer = self.fast_timer = 0.0
    elif new == 0:
      self.blinker_off_timer = self.wait_timer if self.state == HOLD else 0.0
      if self.state == HOLD:
        self.last_end = 'mode0'      # handed to today's timer, which carries on with the same wait
      self.state = IDLE
      self.hold_cause = None
    self._mode_applied = new

  def _enter_hold(self, cause: str) -> None:
    self.state = HOLD
    self.hold_cause = cause
    self.wait_timer = self.reengage_delay
    self.align_timer = 0.0
    self.since_c_end = 0.0
    self.by_lane_change = cause == 'laneChange'

  def update(self, CS: car.CarState, DT_CTRL: float = 0.01, *, frame_time: int | None = None, angle_offset_deg: float = 0.0,
             model_angle_deg: float | None = None, lane_change_active: bool = False) -> bool:
    if not self.enabled:
      return False

    mode = sanitize_blinker_mode(self.mode)
    if mode != self._mode_applied:
      self._switch_mode(self._mode_applied, mode)

    if mode == 0:
      one_blinker = CS.leftBlinker != CS.rightBlinker
      speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS
      min_speed_ms = self.min_speed * speed_factor

      below_speed = CS.vEgo < min_speed_ms

      if one_blinker and below_speed:
        self.blinker_off_timer = self.reengage_delay
      elif self.blinker_off_timer > 0:
        self.blinker_off_timer -= DT_CTRL

      return bool((one_blinker and below_speed) or self.blinker_off_timer > 0)

    # one step per carState (the old build called this twice per cycle and its delay ran at 2 s/s)
    if frame_time is not None:
      if frame_time == self._last_frame_time:
        return self.state == HOLD
      self._last_frame_time = frame_time

    dt = DT_CTRL
    left, right = CS.leftBlinker, CS.rightBlinker
    speed_factor = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS
    C = (left != right) and CS.vEgo < self.min_speed * speed_factor

    tq = CS.steeringTorque
    wheel = CS.steeringAngleDeg - angle_offset_deg
    rate = CS.steeringRateDeg
    tq_ok = math.isfinite(tq)
    steer = not tq_ok or abs(tq) > STEER_TORQUE

    if self.state == IDLE:
      if C:
        if mode == 1:
          cause = 'blinker'
        else:
          self.steer_timer = min(self.steer_timer + dt, ENTRY_TIME) if steer else max(self.steer_timer - ENTRY_LEAK * dt, 0.0)
          self.fast_timer = self.fast_timer + dt if (not tq_ok or abs(tq) > FAST_TORQUE) else 0.0
          off_lane = (model_angle_deg is None or not math.isfinite(wheel) or not math.isfinite(model_angle_deg) or
                      abs(wheel) > LANE_MAX_ANGLE or abs(model_angle_deg) > LANE_MAX_ANGLE)
          if lane_change_active:
            cause = 'laneChange'
          elif self.steer_timer >= ENTRY_TIME - _EPS or self.fast_timer >= FAST_TIME - _EPS:
            cause = 'steer'
          elif off_lane:
            cause = 'plan'
          else:
            cause = None
        if cause is not None:
          self._enter_hold(cause)
      else:
        self.steer_timer = 0.0
        self.fast_timer = 0.0
      return self.state == HOLD

    # HOLD
    if lane_change_active:
      # conservative reading of the spec (which notes this only while C): a lane change seen at any point of the hold
      # rules out the alignment resume -- the model may still be executing it (review M1)
      self.by_lane_change = True
    if C:
      self.wait_timer = self.reengage_delay
      self.align_timer = 0.0
      self.since_c_end = 0.0
      return True

    self.wait_timer -= dt
    self.since_c_end += dt
    # the isfinite terms are explicit for the reader: a NaN/inf would already fail the comparisons below
    aligned = (self.align_allowed and not left and not right and not self.by_lane_change and self.hold_cause != 'mode0' and
               model_angle_deg is not None and tq_ok and math.isfinite(wheel) and math.isfinite(rate) and math.isfinite(model_angle_deg) and
               CS.vEgo >= ALIGN_MIN_SPEED and
               abs(model_angle_deg - wheel) <= ALIGN_TOL and abs(wheel) <= ALIGN_MAX_ANGLE and
               abs(rate) <= ALIGN_MAX_RATE and abs(tq) <= STEER_TORQUE)
    self.align_timer = self.align_timer + dt if aligned else 0.0
    if self.wait_timer <= 0 or self.align_timer >= ALIGN_TIME - _EPS:
      self.last_end = 'delay' if self.wait_timer <= 0 else 'aligned'
      self.state = IDLE
      self.hold_cause = None
      self.steer_timer = 0.0
      self.fast_timer = 0.0
      return False
    return True
