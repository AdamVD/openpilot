"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car.structs import car
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.curve_exit_pause_lateral import sanitize_mode, MAX_MODE

# Driver toggle for LatNudgeMode: four presses of the LKAS button inside 4.0 s step the mode
# 0 -> 1 -> 2 -> 3 -> 0 and put the new mode on screen.
#
# 4 / 4.0 s is measured, not guessed: over 58.7 h / 107 LKAS presses of this car's own rlogs
# (marker_btn_npz, through 7/26) no 4 s window ever held more than 2 presses, 3 in 5 s happened once,
# 4 never, and no two presses were closer than 2.5 s.
#
# This touches no control state. Every press still toggles MADS exactly as before, so four presses
# leave lateral in the state it started in -- but lateral is off between presses 1-2 and 3-4, so the
# gesture belongs on a straight. controlsd picks the new value up at its next params refresh (<= 3 s).

ButtonType = car.CarState.ButtonEvent.Type
EventNameSP = custom.OnroadEventSP.EventName

LAT_NUDGE_TAPS = 4
LAT_NUDGE_WINDOW = 4.0   # s; all presses must land inside this window to count as one gesture

MODE_EVENTS = (EventNameSP.latNudgeMode0, EventNameSP.latNudgeMode1, EventNameSP.latNudgeMode2, EventNameSP.latNudgeMode3)
assert len(MODE_EVENTS) == MAX_MODE + 1


def update_lat_nudge_gesture(taps: list[float], now: float) -> tuple[list[float], bool]:
  """Sliding-window press detector. Given the press times so far and the time of a new press, returns
  (remaining presses, fired). Firing clears the buffer, so eight quick presses step the mode twice."""
  taps = [t for t in taps if 0.0 <= now - t < LAT_NUDGE_WINDOW] + [now]
  if len(taps) >= LAT_NUDGE_TAPS:
    return [], True
  return taps, False


def next_lat_nudge_mode(mode) -> int:
  return (sanitize_mode(mode) + 1) % (MAX_MODE + 1)


class LatNudgeGesture:
  def __init__(self, params: Params):
    self.params = params
    self.taps: list[float] = []

  def update(self, CS: car.CarState, events_sp, now: float) -> int | None:
    """Call once per carState. Returns the new mode on the cycle the gesture completes, else None."""
    new_mode = None
    for be in CS.buttonEvents:
      if be.type == ButtonType.lkas and be.pressed:
        self.taps, fired = update_lat_nudge_gesture(self.taps, now)
        if fired:
          new_mode = self._step_mode()
    if new_mode is not None:
      events_sp.add(MODE_EVENTS[new_mode])
    return new_mode

  def _step_mode(self) -> int | None:
    try:
      # read fresh so a value set over SSH is the one that gets stepped
      new_mode = next_lat_nudge_mode(self.params.get("LatNudgeMode", return_default=True))
      self.params.put("LatNudgeMode", new_mode)  # base Params.put is asynchronous unless block=True
    except Exception:
      cloudlog.exception("lat_nudge_mode: could not step LatNudgeMode")
      return None
    cloudlog.event("lat_nudge_mode", mode=new_mode)
    return new_mode
