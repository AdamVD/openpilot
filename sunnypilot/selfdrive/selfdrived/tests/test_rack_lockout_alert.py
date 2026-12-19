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


class TestRackLockoutAlertInSelfdrived:
  """The line in selfdrived.py, on a real SelfdriveD: the module tests above pass with that line deleted."""

  def _selfdrived(self):
    import copy
    from opendbc.car import gen_empty_fingerprint
    from opendbc.car.car_helpers import interfaces
    from openpilot.common.params import Params
    from openpilot.selfdrive.car.helpers import convert_to_capnp
    from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

    CarInterface = interfaces['HONDA_ODYSSEY']
    fingerprint = gen_empty_fingerprint()
    fingerprint[0][0x1a3] = 8
    CP = CarInterface.get_params('HONDA_ODYSSEY', fingerprint, [], False, False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, 'HONDA_ODYSSEY', fingerprint, [], False, False, docs=False)
    params = Params()
    params.put("CarParams", CP.to_bytes())
    params.put("CarParamsSP", convert_to_capnp(copy.deepcopy(CP_SP)).to_bytes())
    sd = SelfdriveD()
    sd.initialized = True           # update_events adds nothing past "initializing" until then
    return sd

  def _run(self, sd, pm, flag, mads_enabled):
    import time
    import cereal.messaging as messaging
    seen = False
    for _ in range(30):
      msg = messaging.new_message('carStateSP')
      msg.carStateSP.steerRackLockout = flag
      pm.send('carStateSP', msg)
      time.sleep(0.01)
      sd.mads.enabled_toggle = True
      sd.mads.enabled = mads_enabled
      sd.sm.update(0)
      sd.update_events(car.CarState.new_message(vEgo=20., canValid=True).as_reader())
      seen = EventNameSP.steerRackLockout in sd.events_sp.names
    return seen

  def test_event_follows_the_flag_while_steering_assist_is_on(self):
    import cereal.messaging as messaging
    sd = self._selfdrived()
    pm = messaging.PubMaster(['carStateSP'])
    assert self._run(sd, pm, False, True) is False
    assert self._run(sd, pm, True, True) is True
    alerts = sd.events_sp.create_alerts(sd.state_machine.current_alert_types, [])
    assert [a.alert_text_1 for a in alerts if a.alert_text_1 == "Rack Lockout"] == ["Rack Lockout"]
    assert self._run(sd, pm, True, False) is False      # steering assist switched off
    assert self._run(sd, pm, False, True) is False
