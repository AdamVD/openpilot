"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from opendbc.car.structs import car

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_SPEED_MIN

# BlinkerPauseMode (Odyssey fork, op1/blinker/DESIGN.md rev 3). Call C = "exactly one blinker on and below
# BlinkerMinLateralControlSpeed".
#   0  today's rule, byte for byte: lateral off while C, and for BlinkerLateralReengageDelay seconds after.
#   1  the pause starts as today; after C it ends when the wheel is back on the model's path (aligned for ALIGN_TIME),
#      at the latest after the delay.
#   2  as 1, but inside C lateral keeps the lane until the wheel is taken: the driver steering (either direction), the
#      plan wanting more than lane keeping (wheel or model angle past LANE_MAX_ANGLE, or no model angle), or a lane
#      change in progress. Then the pause holds for as long as C holds, and ends as in mode 1.
#      Lane keeping only runs where the plan is a lane-keeping plan: below PLAN_MIN_SPEED the pause holds at once
#      (cause 'slow'); at or above LANE_CHANGE_SPEED_MIN (20 mph, only inside C when BlinkerMinLateralControlSpeed is set
#      above 20) the entry is today's. With LaneTurnDesire on, mode 2 runs as mode 1 (review R2 M1).
#      Leaving C upward with one blinker still on (speed passed the threshold, wheel never taken) starts the pause there,
#      frame-identical to mode 0 from that frame on (until both blinkers are off and the wheel is on the path).
# Invariant: in modes 1 and 2 this class only pauses on frames where mode 0 pauses (it can only turn lateral ON
# earlier). Anything non-finite reads as "driver steering" / "off lane" / "not aligned", i.e. toward today's rule.

STEER_TORQUE = 800       # counts, |driver torque| above this is "the driver is steering" (entry and the quiet-hands term)
ENTRY_TIME = 0.10        # s of (leaky) sustained steering before the hand-off
ENTRY_LEAK = 3.0         # the entry timer decays this much faster than it builds
FAST_TORQUE = 1500       # counts, |driver torque| above this ...
FAST_TIME = 0.03         # ... for this long (plain) hands off at once
LANE_MAX_ANGLE = 15.0    # deg, |wheel| or |model| angle above this is not lane keeping (mode 2 hand-off)
ALIGN_TOL = 8.0          # deg, |model - wheel| at or below this is "on the path"
ALIGN_MAX_ANGLE = 30.0   # deg, |wheel| at or below this
ALIGN_MAX_RATE = 45.0    # deg/s, |wheel rate| at or below this
ALIGN_TIME = 0.2         # s the aligned condition must hold (plain; resets on a false frame)
PLAN_MIN_SPEED = 2.5     # m/s, the model's curvature is not a plan below this (modeld divides by max(2.5, v)^2):
                         # alignment needs vEgo >= this, and mode-2 lane keeping holds below it (cause 'slow')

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
    self.lane_turn_desire = False   # LaneTurnDesire: mode 2 runs as mode 1 while on (read with the mode, never per frame)
    self.mode = self._read_mode()
    self.align_allowed = False      # set by ControlsExt: only with the stock model runner (DESIGN Note 5)
    self.state = IDLE
    self.hold_cause: str | None = None   # current hold: 'blinker' | 'steer' | 'plan' | 'laneChange' | 'slow' | 'mode0' (inherited); None in IDLE
    self.last_end: str | None = None     # why the last hold ended: 'aligned' | 'delay' | 'mode0' (switched to mode 0)
    self.by_lane_change = False
    self.steer_timer = 0.0
    self.fast_timer = 0.0
    self.wait_timer = 0.0
    self.align_timer = 0.0
    self.since_c_end = 0.0          # s since C last ended, while in HOLD (for the transition log)
    self.prev_C = False             # C on the last mode-1/2 step (kept across disabled spells, as mode 0's timer is)
    self._mode_applied = 0          # the mode the last enabled update() ran in
    self._last_frame_time = None

  def _read_mode(self) -> int:
    """BlinkerPauseMode, sanitized; also refreshes lane_turn_desire. Any failure reads as mode 0 (today's rule)."""
    try:
      mode = sanitize_blinker_mode(self.params.get("BlinkerPauseMode", return_default=True))
      self.lane_turn_desire = self.params.get_bool("LaneTurnDesire")
      return mode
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
      self.prev_C = False           # not tracked in mode 0; today's timer (inherited below) carries the pause instead
      if self.blinker_off_timer > 0:
        self._enter_hold('mode0')
        self.wait_timer = self.blinker_off_timer
      else:
        self.state = IDLE
        self.hold_cause = None
      self.steer_timer = self.fast_timer = 0.0
    elif new == 0:
      # today's timer as today's code would have it: the delay on (and right after) a C frame, held or not. In IDLE,
      # wait_timer mirrors it on C frames; in mode 1 IDLE with prev_C only follows a same-frame 2 -> 1 switch.
      self.blinker_off_timer = self.wait_timer if (self.state == HOLD or self.prev_C) else 0.0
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
    if mode == 2 and self.lane_turn_desire:
      mode = 1                      # DESIGN rev 3: the model would get a turn desire with lateral on; self.mode keeps what was set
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
    one = left != right
    C = one and CS.vEgo < self.min_speed * speed_factor
    prev_C, self.prev_C = self.prev_C, C

    tq = CS.steeringTorque
    wheel = CS.steeringAngleDeg - angle_offset_deg
    rate = CS.steeringRateDeg
    tq_ok = math.isfinite(tq)
    steer = not tq_ok or abs(tq) > STEER_TORQUE

    if self.state == IDLE:
      if C:
        self.wait_timer = self.reengage_delay   # as mode 0's timer on a C frame (used if C ends upward)
        if mode == 1 or CS.vEgo >= LANE_CHANGE_SPEED_MIN:
          cause = 'blinker'         # today's entry (above 20 mph a blinker can arm a lane change)
        elif CS.vEgo < PLAN_MIN_SPEED:
          cause = 'slow'            # the model action is not a lane-keeping plan down here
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
          if lane_change_active:
            self.by_lane_change = True   # conservative: a lane change seen on the entry frame rules out alignment, any cause
        return self.state == HOLD
      self.steer_timer = 0.0
      self.fast_timer = 0.0
      if not (prev_C and one):
        return False
      # C ended with one blinker still on: the speed passed the threshold (DESIGN rev 3, "leaving the band upward").
      # Mode 0 is now at wait_timer (set on the last C frame) minus dt: take that state and step it as a hold this frame.
      # Not gated on mode 2: in mode 1 IDLE never follows a C frame except at a 2 -> 1 switch on this very frame,
      # where taking mode 0's pause is the conservative side.
      self.state = HOLD
      self.hold_cause = 'blinker'
      self.align_timer = 0.0
      self.since_c_end = 0.0
      self.by_lane_change = lane_change_active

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
               CS.vEgo >= PLAN_MIN_SPEED and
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
