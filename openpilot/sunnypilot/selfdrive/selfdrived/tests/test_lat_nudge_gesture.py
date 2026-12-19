"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Ported from the Odyssey fork (e70e02f9c2, sunnypilot/selfdrive/selfdrived/tests/test_lat_nudge_gesture.py),
converted from pytest to OpenpilotTestCase.
"""
import time

from openpilot.common.test import OpenpilotTestCase
from opendbc.car.structs import car
from openpilot.cereal import custom

from openpilot.common.params import Params
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, EventsSP, ET
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import Priority, Alert, AlertStatus, AlertSize, VisualAlert, AudibleAlert
from openpilot.sunnypilot.selfdrive.selfdrived.lat_nudge_gesture import (
  LatNudgeGesture, update_lat_nudge_gesture, next_lat_nudge_mode, MODE_EVENTS)

ButtonType = car.CarState.ButtonEvent.Type
EventNameSP = custom.OnroadEventSP.EventName

TEXTS = ["stock", "nudge hold", "nudge hold + early release", "nudge yield + early release"]


def feed(times):
  taps, fires = [], []
  for t in times:
    taps, fired = update_lat_nudge_gesture(taps, t)
    fires.append(fired)
  return taps, fires


def cs_with(*buttons):
  CS = car.CarState.new_message()
  bes = CS.init('buttonEvents', len(buttons))
  for be, (typ, pressed) in zip(bes, buttons, strict=True):
    be.type = typ
    be.pressed = pressed
  return CS


class TestDetector(OpenpilotTestCase):
  def test_four_presses_fire(self):
    taps, fires = feed([0.0, 0.5, 1.0, 1.5])
    assert fires == [False, False, False, True] and taps == []

  def test_three_do_not(self):
    taps, fires = feed([0.0, 0.5, 1.0])
    assert not any(fires) and len(taps) == 3

  def test_slow_presses_do_not_then_window_slides(self):
    _taps, fires = feed([0.0, 1.5, 3.0, 4.5])
    assert not any(fires)
    _taps, fires = feed([0.0, 1.5, 3.0, 4.5, 5.0, 5.5])   # 1.5, 3.0, 4.5, 5.0 fit inside 4 s
    assert fires == [False] * 4 + [True, False]

  def test_window_edge_is_exclusive(self):
    assert not any(feed([0.0, 1.0, 2.0, 4.0])[1])
    assert feed([0.0, 1.0, 2.0, 3.99])[1][-1]

  def test_eight_presses_fire_twice(self):
    _, fires = feed([0.3 * i for i in range(8)])
    assert sum(fires) == 2 and fires[3] and fires[7]

  def test_clock_going_backwards_drops_stale_presses(self):
    taps, fired = update_lat_nudge_gesture([100.0, 101.0, 102.0], 5.0)
    assert taps == [5.0] and not fired

  def test_next_mode_cycle(self):
    assert [next_lat_nudge_mode(m) for m in (0, 1, 2, 3)] == [1, 2, 3, 0]
    for junk in (None, "x", 9, -1, b"\xff"):
      assert next_lat_nudge_mode(junk) == 1


class TestGesture(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put("LatNudgeMode", 0)
    self.g = LatNudgeGesture(self.params)
    self.ev = EventsSP()

  def _press(self, t, typ=ButtonType.lkas, pressed=True):
    self.ev.clear()
    return self.g.update(cs_with((typ, pressed)), self.ev, t)

  def _wait_mode(self, want):
    # put_nonblocking writes from a worker thread
    for _ in range(200):
      if self.params.get("LatNudgeMode", return_default=True) == want:
        return True
      time.sleep(0.01)
    return False

  def test_full_cycle_writes_param_and_raises_event(self):
    t = 0.0
    for want in (1, 2, 3, 0):
      out = None
      for _ in range(4):
        t += 0.4
        out = self._press(t)
      assert out == want
      assert self.ev.names == [MODE_EVENTS[want]]
      assert self._wait_mode(want)
      t += 10.0

  def test_releases_and_other_buttons_do_not_count(self):
    t = 0.0
    for _ in range(4):
      t += 0.2
      assert self._press(t, pressed=False) is None
      assert self._press(t, typ=ButtonType.gapAdjustCruise) is None
      assert self._press(t, typ=ButtonType.cancel) is None
    assert self.ev.names == []

  def test_three_presses_change_nothing(self):
    for t in (0.1, 0.5, 0.9):
      assert self._press(t) is None
    assert self.params.get("LatNudgeMode", return_default=True) == 0

  def test_no_buttons_is_a_noop(self):
    assert self.g.update(car.CarState.new_message(), self.ev, 1.0) is None

  def test_param_failure_does_not_raise(self):
    class Boom:
      def get(self, *a, **k):
        raise RuntimeError("params down")
    self.g.params = Boom()
    out = None
    for t in (0.1, 0.2, 0.3, 0.4):
      out = self._press(t)
    assert out is None and self.ev.names == []


class TestAlerts(OpenpilotTestCase):
  def test_events_registered(self):
    for name, text in zip(MODE_EVENTS, TEXTS, strict=True):
      entry = EVENTS_SP[name]
      assert list(entry.keys()) == [ET.PERMANENT]
      a = entry[ET.PERMANENT]
      assert a.alert_text_1 == f"Steer mode {MODE_EVENTS.index(name)}" and a.alert_text_2 == text
      assert len(a.alert_text_1) <= 12      # drawn large with a second line on the comma four
      assert a.priority == Priority.LOWER and a.duration == int(3. / 0.01)

  def test_mode_text_shows_after_the_fourth_press(self):
    # the 4th press also raises a MADS event; its alert may show first, then the mode for at least 1.5 s
    for mads_event, types in ((EventNameSP.lkasEnable, [ET.PERMANENT, ET.ENABLE]),
                              (EventNameSP.lkasDisable, [ET.PERMANENT, ET.USER_DISABLE]),
                              (EventNameSP.manualSteeringRequired, [ET.PERMANENT, ET.USER_DISABLE])):
      ev = EventsSP()
      ev.add(mads_event)
      ev.add(EventNameSP.latNudgeMode2)
      am = AlertManager()
      am.add_many(0, ev.create_alerts(types, [None] * 6))
      shown = 0
      for frame in range(1, 300):
        am.process_alerts(frame, set())
        shown += am.current_alert.alert_text_2 == TEXTS[2]
      assert shown >= 150, (mads_event, shown)
      am.process_alerts(400, set())
      assert am.current_alert.alert_text_1 == ""

  def test_mode_alert_never_covers_a_more_important_alert(self):
    for prio in (Priority.LOW, Priority.MID, Priority.HIGH):
      am = AlertManager()
      other = Alert("Pay Attention", "", AlertStatus.normal, AlertSize.small, prio, VisualAlert.none, AudibleAlert.none, .1)
      other.alert_type = "driverDistracted/permanent"
      other.event_type = ET.PERMANENT
      ev = EventsSP()
      ev.add(EventNameSP.latNudgeMode1)
      mode_alerts = ev.create_alerts([ET.PERMANENT], [None] * 6)
      for frame in range(200):
        # the other alert was already up and is re-added every frame; the mode alert arrives at frame 50
        am.add_many(frame, [other] + (mode_alerts if frame == 50 else []))
        am.process_alerts(frame, set())
        assert am.current_alert.alert_text_1 == "Pay Attention", (prio, frame)
