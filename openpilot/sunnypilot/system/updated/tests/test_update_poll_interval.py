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


class TestFetchOnlyWhenNeeded(OpenpilotTestCase):
  """A 10-min check is two `git ls-remote` calls. The full fetch_update (git fetch, checkout/reset/clean, submodules,
  LFS pull, AGNOS check, then finalize_update's rmtree + copytree of the whole overlay) runs only when the remote has a
  different commit/branch, after a failed cycle, or when the base's 1.5 h has passed since the last fetch, so a
  no-change cycle does not rewrite the tree every 10 min."""
  def setUp(self):
    import datetime
    from openpilot.system.updated.updated import fetch_due, FULL_FETCH_INTERVAL
    self.fetch_due, self.interval = fetch_due, FULL_FETCH_INTERVAL
    self.now = datetime.datetime(2026, 12, 19, 20, 0, 0)
    self.td = datetime.timedelta

  def test_base_interval(self):
    assert self.interval == 1.5 * 60 * 60

  def test_no_change_recent_fetch_skips(self):
    assert not self.fetch_due(False, False, self.now - self.td(minutes=10), self.now)
    assert not self.fetch_due(False, False, self.now - self.td(seconds=self.interval - 1), self.now)

  def test_no_change_after_base_interval_fetches(self):
    assert self.fetch_due(False, False, self.now - self.td(seconds=self.interval), self.now)

  def test_change_on_remote_fetches(self):
    assert self.fetch_due(True, False, self.now - self.td(minutes=1), self.now)

  def test_previous_failure_fetches(self):
    assert self.fetch_due(False, True, self.now - self.td(minutes=1), self.now)

  def test_never_fetched_fetches(self):
    assert self.fetch_due(False, False, None, self.now)
