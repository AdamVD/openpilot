from cereal import car, custom
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import ET
from openpilot.sunnypilot.selfdrive.selfdrived.rack_lockout_alert import MAX_AGE, rack_lockout_event

EventNameSP = custom.OnroadEventSP.EventName
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = car.CarControl.HUDControl.AudibleAlert


class TestRackLockoutAlert:
  def test_event_only_on_a_fresh_true_flag(self):
    assert rack_lockout_event(True, 0.0)
    assert rack_lockout_event(True, -0.005)          # carStateSP is published just after carState
    assert rack_lockout_event(True, MAX_AGE - 0.01)
    assert not rack_lockout_event(False, 0.0)

  def test_stale_flag_is_not_an_event(self):
    # a carStateSP that stopped arriving must not hold the warning on screen
    assert not rack_lockout_event(True, MAX_AGE)
    assert not rack_lockout_event(True, 5.0)
    assert not rack_lockout_event(True, -MAX_AGE)
    assert not rack_lockout_event(True, float('nan'))

  def test_alert_shows_in_every_engagement_state_and_asks_for_the_wheel(self):
    alert = EVENTS_SP[EventNameSP.steerRackLockout][ET.PERMANENT]
    assert len(alert.alert_text_1) <= 12             # comma four draws a first line this short large
    assert alert.visual_alert == VisualAlert.steerRequired
    assert alert.audible_alert != AudibleAlert.none
    events = EventsSP()
    events.add(EventNameSP.steerRackLockout)
    assert len(events.create_alerts([ET.PERMANENT])) == 1

  def test_carstate_sp_carries_the_flag(self):
    cs = custom.CarStateSP.new_message()
    assert cs.steerRackLockout is False
    cs.steerRackLockout = True
    with custom.CarStateSP.from_bytes(cs.to_bytes()) as back:
      assert back.steerRackLockout is True

  def test_end_to_end_over_the_socket(self):
    import time
    import cereal.messaging as messaging
    from openpilot.sunnypilot.selfdrive.selfdrived.rack_lockout_alert import RackLockoutAlert

    pm = messaging.PubMaster(['carStateSP'])
    alert = RackLockoutAlert()
    events = EventsSP()
    assert alert.update(events, True) is False and events.names == []   # nothing received yet

    def send(flag):
      msg = messaging.new_message('carStateSP')
      msg.carStateSP.steerRackLockout = flag
      for _ in range(20):                                             # until the subscriber has it
        pm.send('carStateSP', msg)
        time.sleep(0.01)
        events.clear()
        if alert.update(events, True) == flag and alert.sm.seen['carStateSP'] and alert.sm['carStateSP'].steerRackLockout == flag:
          return True
      return False

    assert send(True)
    assert events.names == [EventNameSP.steerRackLockout]
    assert send(False)
    assert events.names == []
    assert send(True)
    events.clear()
    assert alert.update(events, False) is False and events.names == []   # steering assist switched off: no warning
    time.sleep(MAX_AGE + 0.1)                                         # publisher goes quiet with the flag still set
    events.clear()
    assert alert.update(events, True) is False and events.names == []
