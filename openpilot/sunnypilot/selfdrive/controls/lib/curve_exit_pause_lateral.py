"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections import deque

import numpy as np

from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL

# Pause lateral control while the driver actively straightens out of a sharp curve.
#
# Characterized on the 2018 Odyssey (FINDINGS_lateral_exit_fight_2026-06-12.md): during
# driver-helped exits from saturated slow curves, the EPS executes ~none of the railed
# toward-center LKAS command (motor torque ~8 vs ~56 counts) and the LKAS-active state
# roughly doubles the wheel effort vs manual at matched angle/unwind rate. Dropping the
# LKAS REQUEST bit restores normal manual steering feel for the unwind.
#
# Trigger is exit-phase shaped — driver torque TOWARD CENTER while the wheel is actually
# unwinding at a meaningful angle. It cannot fire during collaborative turn-in (driver
# torque points into the turn there) and a rate gate keeps it from firing on in-curve
# corrections where the wheel is not unwinding (curve hold stays assisted).
#
# Replay-validated on routes 2e/2f/32/33/35: 11/12 known fighting-exits caught, zero
# pauses while holding a curve, pauses end <=0.6 s after the driver releases or
# immediately if the driver presses back into the turn.
#
# Thresholds softened 2026-07-02 from 600/250/0.6 after on-road feedback: light guiding
# needed "very confident moves" to fire and then grab/released chattily. Measured driver
# torque during lat-active unwinds over 3.9 h (26 routes): p25=328 / p50=691 / p10=175 —
# entry 600 missed half of real guiding and KEEP 250 sat above the light-touch floor, so
# the pause couldn't hold once the wheel went light (relay oscillation). Entry now
# catches ~75% of guiding torque, KEEP sits under the p10 floor, and a longer grace
# bridges torque dips. Cost in replay: no-unwind fires 3->8 per 3.9 h (rate gate still
# guards curve-hold).
#
# LatNudgeMode (2026-11-28, docs/superpowers/specs/2026-11-28-steering-nudge-mode-design.md):
# the pause follows the lateral PLAN instead of only the driver's hands.
#   0  exactly the behaviour above (every branch below is gated on mode >= 1).
#   1  an outward push while the plan still wants the turn ("label") is a lane-position nudge,
#      not an exit: the pause is vetoed -- for at most LABEL_MAX_HOLD, and only while the wheel is
#      within LABEL_MAX_GAP of the plan, so a driver who really is leaving still gets it. Re-engaging on into-turn torque needs that torque
#      sustained AND either a wheel that is not unwinding or a model plan that wants at least as much turn
#      as the wheel has (into-turn torque on an unwinding wheel that is still outside the plan is the driver
#      retarding a free return; inside the plan it is the driver asking for the curve back).
#   2  + plan-led early release: when the plan itself is leaving the turn and hands are on the
#      wheel, enter the same pause before the driver has to push. "The plan" must be both what the
#      PID is tracking and the model's own unslewed output: after any lateral off->on controlsd slews
#      the tracked plan from the wheel to the model, and that slew alone is not the road straightening.
#      Hands coming off ends such a pause at once. So does the wheel passing inside the model's plan, or the free
#      return running out of speed: the release exists to let the wheel self-return, not to wait for centre.
#   3  + yield on a nudge (lat_nudge_yield.py); no extra behaviour in this class.
# The plan angle is pidState.steeringAngleDesiredDeg - angleOffsetDeg from the previous control
# cycle and is only valid if lateral was active then (controlsd pins it to the wheel otherwise).

ENTRY_TORQUE = 350     # driver torque counts toward center to arm
ENTRY_ANGLE = 12.0     # deg, offset-corrected steering angle magnitude
ENTRY_RATE = 2.0       # deg/s unwind rate toward center
ENTRY_TIME = 0.24      # s of (leaky) sustained trigger before pausing
ENTRY_LEAK = 3.0       # debounce decays this much faster than it builds
MIN_SPEED = 3.0        # m/s
MAX_SPEED = 18.0       # m/s (~40 mph) — phenomenon is a slow sharp-curve one
KEEP_TORQUE = 100      # counts toward center to maintain the pause (under light-guide p10)
KEEP_ANGLE = 4.0       # deg, below this the maneuver is over
RELEASE_GRACE = 1.2    # s after the driver releases before lateral resumes
RESUME_TORQUE = 400    # counts back INTO the turn -> resume immediately (driver wants the curve held)

# --- LatNudgeMode >= 1 ---
LABEL_PLAN_RATE = 10.0    # deg/s; plan unwinding slower than this still wants the turn
LABEL_MAX_GAP = 15.0      # deg; a wheel pushed further than this outside the plan is the driver leaving, not nudging
LABEL_MAX_HOLD = 1.0      # s; longest the label may veto a pause the shipped rule has already armed
LABEL_LINGER = 0.1        # s; the veto survives this long after the label was last true (no drop on a one-frame flicker)
PLAN_RATE_WINDOW = 0.2    # s, backward difference for the plan unwind rate
WHEEL_RATE_WINDOW = 0.1   # s, backward difference for the wheel unwind rate (resume rule)
RESUME_TIME = 0.15        # s the into-turn torque must be sustained before lateral resumes
RESUME_MAX_UNWIND = 5.0   # deg/s; no into-turn resume while the wheel unwinds faster than this
# --- LatNudgeMode >= 2: plan-led early release ---
RELEASE_ANGLE = 30.0      # deg, minimum wheel angle
RELEASE_ERR = 6.0         # deg the wheel is beyond the plan (plan nearer centre)
RELEASE_PLAN_RATE = 25.0  # deg/s the plan is unwinding
RELEASE_TIME = 0.1        # s the condition must hold (plain; resets on a false frame)
HANDS_ON_TORQUE = 200     # counts; max |driver torque| over HANDS_ON_WINDOW must exceed this
HANDS_ON_WINDOW = 0.3     # s
RELEASE_MIN_ACTIVE = 0.5  # s lateral must have been continuously active. On (re)engage controlsd slews the plan from
                          # the wheel to the model at 50-190 deg/s; that slew is not the plan leaving the turn, and
                          # reading it as one makes a release -> resume -> release loop.
# Ending an early release (first drive 2026-11-28: the pause ran until the wheel was back at centre, 0.95-2.8 s,
# while the model still wanted 10-20 deg; the wheel met the model's angle 0.4-0.6 s in).
CATCH_PAST = 1.0          # deg; wheel this far INSIDE the model's angle -> the plan now wants more turn than the wheel
                          # has, lateral takes it from here (not while the two are still unwinding together)
CATCH_RATE = 15.0         # deg/s; a free return slower than this has run out -> lateral takes it from here
CATCH_MIN_TIME = 0.3      # s an early release lasts at least (the wheel needs ~0.2 s to start moving)
RELEASE_REARM = 2.0       # s after an early release ends, however it ended, before another one (no cycling down a long unwind)

MAX_MODE = 3
_EPS = 1e-9


def sanitize_mode(raw) -> int:
  """LatNudgeMode as an int in 0..3; anything missing, malformed or out of range is 0 (shipped)."""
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


class CurveExitPauseLateral:
  def __init__(self, dt: float = DT_CTRL):
    self.params = Params()
    self.dt = dt

    self.enabled = self.params.get_bool("CurveExitPauseLateralControl")
    self.mode = self._read_mode()
    self.paused = False
    self.entry_timer = 0.0
    self.grace_timer = 0.0
    self._last_frame_time = -1

    # LatNudgeMode state
    self.label = False
    self.entered_by = 'none'   # 'none' | 'curveExit' | 'earlyRelease'
    self.release_timer = 0.0
    self.resume_timer = 0.0
    self.plan_active_time = 0.0   # s the plan has been continuously valid (lateral active)
    self.veto_timer = 0.0         # s the label has been holding off an armed pause
    self.pause_time = 0.0         # s the current pause has lasted
    self.pause_side = 0.0         # sign of the wheel angle when the pause began
    self.release_block = 0.0      # s left before another early release is allowed
    self.label_linger = 0.0
    self._model_hist: deque[float] = deque(maxlen=int(round(PLAN_RATE_WINDOW / dt)) + 1)
    self._angle_hist: deque[float] = deque(maxlen=int(round(WHEEL_RATE_WINDOW / dt)) + 1)
    self._plan_hist: deque[float] = deque(maxlen=int(round(PLAN_RATE_WINDOW / dt)) + 1)
    self._torque_hist: deque[float] = deque(maxlen=int(round(HANDS_ON_WINDOW / dt)))

  def _read_mode(self) -> int:
    try:
      return sanitize_mode(self.params.get("LatNudgeMode", return_default=True))
    except Exception:
      return 0

  def get_params(self) -> None:
    self.enabled = self.params.get_bool("CurveExitPauseLateralControl")
    self.mode = self._read_mode()

  def note_skipped(self) -> None:
    """A cycle went by without update() (another pause returned first): the backward differences and the
    hands-on window would otherwise span the gap. Shipped pause state is untouched."""
    self._angle_hist.clear()
    self._plan_hist.clear()
    self._torque_hist.clear()
    self._model_hist.clear()
    self.plan_active_time = 0.0
    self.release_timer = 0.0
    self.resume_timer = 0.0
    self.veto_timer = 0.0
    self.label_linger = 0.0
    self.label = False

  def _clear_nudge_state(self) -> None:
    self.label = False
    self.entered_by = 'none'
    self.release_timer = 0.0
    self.resume_timer = 0.0
    self.veto_timer = 0.0
    self.label_linger = 0.0

  def update(self, CS, angle_offset_deg: float, frame_time: int, plan_angle_deg: float = 0.0, plan_valid: bool = False,
             model_angle_deg: float | None = None) -> bool:
    if not self.enabled:
      self.paused = False
      self.entry_timer = 0.0
      self._clear_nudge_state()
      return False

    # get_lat_active is called more than once per cycle; only step state on a new carState
    if frame_time == self._last_frame_time:
      return self.paused
    self._last_frame_time = frame_time

    angle = CS.steeringAngleDeg - angle_offset_deg
    sgn = np.sign(angle) if abs(angle) > 1e-3 else 0.0
    torque_to_center = -CS.steeringTorque * sgn       # positive = driver pushing toward center
    unwind_rate = -CS.steeringRateDeg * sgn           # positive = angle magnitude shrinking

    # Backward-difference rates for the plan-following logic. None until a full window exists.
    self._angle_hist.append(angle)
    self._torque_hist.append(abs(CS.steeringTorque))
    if plan_valid:
      self._plan_hist.append(plan_angle_deg)
      self.plan_active_time = min(self.plan_active_time + self.dt, 10.0)
    else:
      self._plan_hist.clear()
      self.plan_active_time = 0.0
    if model_angle_deg is not None:
      self._model_hist.append(model_angle_deg)
    else:
      self._model_hist.clear()
    model_unwind = None
    if len(self._model_hist) == self._model_hist.maxlen:
      model_unwind = -(self._model_hist[-1] - self._model_hist[0]) * sgn / PLAN_RATE_WINDOW
    wheel_unwind = None
    if len(self._angle_hist) == self._angle_hist.maxlen:
      wheel_unwind = -(self._angle_hist[-1] - self._angle_hist[0]) * sgn / WHEEL_RATE_WINDOW
    plan_unwind = None
    if len(self._plan_hist) == self._plan_hist.maxlen:
      plan_unwind = -(self._plan_hist[-1] - self._plan_hist[0]) * sgn / PLAN_RATE_WINDOW

    # label: the plan is at or beyond the wheel (into the turn), not by so much that the driver has plainly
    # left it, and is not itself leaving the turn
    self.label = bool(self.mode >= 1 and sgn != 0.0 and plan_unwind is not None and
                      0.0 <= (plan_angle_deg - angle) * sgn <= LABEL_MAX_GAP and plan_unwind < LABEL_PLAN_RATE)

    self.release_block = max(self.release_block - self.dt, 0.0)

    if not self.paused:
      arming = (torque_to_center > ENTRY_TORQUE and abs(angle) > ENTRY_ANGLE and
                unwind_rate > ENTRY_RATE and MIN_SPEED < CS.vEgo < MAX_SPEED)
      self.entry_timer = min(self.entry_timer + self.dt, ENTRY_TIME) if arming else \
                         max(self.entry_timer - ENTRY_LEAK * self.dt, 0.0)
      # The entry timer runs exactly as shipped in every mode. In mode >= 1 a pause it has armed is
      # vetoed while the push is a nudge by the label, for a bounded time.
      self.label_linger = LABEL_LINGER if self.label else max(self.label_linger - self.dt, 0.0)
      if self.entry_timer <= 0.0:
        self.veto_timer = 0.0
      veto = False
      if self.entry_timer >= ENTRY_TIME and self.label_linger > 0.0 and self.veto_timer < LABEL_MAX_HOLD - _EPS:
        veto = True
        self.veto_timer += self.dt
      if self.entry_timer >= ENTRY_TIME and not veto:
        self.paused = True
        self.grace_timer = RELEASE_GRACE
        self.entered_by = 'curveExit'
        self.pause_time = 0.0
        self.pause_side = sgn

      if self.mode >= 2 and not self.paused:
        releasing = (plan_unwind is not None and self.plan_active_time >= RELEASE_MIN_ACTIVE - _EPS and
                     model_unwind is not None and model_unwind > RELEASE_PLAN_RATE and
                     abs(angle) > RELEASE_ANGLE and MIN_SPEED < CS.vEgo < MAX_SPEED and
                     (angle - plan_angle_deg) * sgn > RELEASE_ERR and plan_unwind > RELEASE_PLAN_RATE)
        self.release_timer = self.release_timer + self.dt if releasing else 0.0
        hands_on = len(self._torque_hist) == self._torque_hist.maxlen and max(self._torque_hist) > HANDS_ON_TORQUE
        if self.release_timer >= RELEASE_TIME - _EPS and hands_on and self.release_block <= 0.0:
          self.paused = True
          self.grace_timer = RELEASE_GRACE
          self.entered_by = 'earlyRelease'
          self.pause_time = 0.0
          self.pause_side = sgn
          self.release_timer = 0.0
      else:
        self.release_timer = 0.0
      self.resume_timer = 0.0
    else:
      maintaining = torque_to_center > KEEP_TORQUE and abs(angle) > KEEP_ANGLE
      if self.mode >= 1:
        self.resume_timer = self.resume_timer + self.dt if -torque_to_center > RESUME_TORQUE else 0.0
        plan_wants_more = model_angle_deg is not None and (model_angle_deg - angle) * sgn >= 0.0
        resume_into_turn = (self.resume_timer >= RESUME_TIME - _EPS and
                            ((wheel_unwind is not None and wheel_unwind <= RESUME_MAX_UNWIND) or plan_wants_more))
      else:
        resume_into_turn = -torque_to_center > RESUME_TORQUE
      self.grace_timer = RELEASE_GRACE if maintaining else self.grace_timer - self.dt
      # an early release is only for a driver who is steering; hands gone -> give the wheel straight back
      hands_gone = (self.mode >= 2 and self.entered_by == 'earlyRelease' and
                    len(self._torque_hist) == self._torque_hist.maxlen and max(self._torque_hist) <= HANDS_ON_TORQUE)
      # ... and so does the wheel getting to the far side of the model's plan (seen from the side the pause began
      # on: inside it, or past it after crossing centre), or the free return stalling short of it. Not while
      # the driver is still pushing toward centre: then they are steering the exit and the shipped rules apply.
      self.pause_time += self.dt
      caught = False
      if (self.mode >= 2 and self.entered_by == 'earlyRelease' and self.pause_time >= CATCH_MIN_TIME - _EPS and
          torque_to_center <= KEEP_TORQUE and model_angle_deg is not None and len(self._angle_hist) == self._angle_hist.maxlen):
        side_unwind = -(self._angle_hist[-1] - self._angle_hist[0]) * self.pause_side / WHEEL_RATE_WINDOW
        caught = (model_angle_deg - angle) * self.pause_side >= CATCH_PAST or side_unwind <= CATCH_RATE
      if resume_into_turn or self.grace_timer <= 0.0 or hands_gone or caught:
        if self.entered_by == 'earlyRelease':
          self.release_block = RELEASE_REARM   # however it ended: no release -> resume -> release cycling
        self.paused = False
        self.entry_timer = 0.0
        self.entered_by = 'none'
        self.release_timer = 0.0
        self.resume_timer = 0.0
        self.veto_timer = 0.0
        self.label_linger = 0.0

    return self.paused
