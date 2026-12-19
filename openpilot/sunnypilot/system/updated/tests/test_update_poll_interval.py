"""
Updater poll interval (Odyssey fork 6837b33097): after a successful check the updater looks again in 10 min, not
1.5 h, so a pushed update lands while the car is parked on WiFi. Retry after a failure stays at 5 min.
"""
from openpilot.common.test import OpenpilotTestCase
from openpilot.system.updated.updated import next_check_delay


class TestUpdatePollInterval(OpenpilotTestCase):
  def test_after_success_is_10_min(self):
    assert next_check_delay(0) == 10 * 60

  def test_after_failure_is_5_min(self):
    assert next_check_delay(1) == 5 * 60
    assert next_check_delay(7) == 5 * 60
