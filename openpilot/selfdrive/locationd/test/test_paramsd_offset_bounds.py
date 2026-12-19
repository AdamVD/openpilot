"""Odyssey fork angle-offset bounds (fork 81cab3a9c4): OFFSET_MAX 13, OFFSET_LOWERED_MAX 10.5 (base 10 / 8).

The car carried a ~8.5 deg steering-angle-sensor offset after an alignment; with the base bounds the instantaneous offset
crossed 10 deg, liveParameters went invalid and selfdrived raised paramsdTemporaryError. Carried unchanged from the fork.
"""
import unittest

from openpilot.selfdrive.locationd import paramsd
from openpilot.selfdrive.locationd.paramsd import check_valid_with_hysteresis


class TestParamsdOffsetBounds(unittest.TestCase):
  def test_fork_values(self):
    assert paramsd.OFFSET_MAX == 13.0
    assert paramsd.OFFSET_LOWERED_MAX == 10.5

  def test_offset_between_base_and_fork_limit_stays_valid(self):
    # 11 deg: invalid under the base's 10, valid under the fork's 13
    assert check_valid_with_hysteresis(True, 11.0, paramsd.OFFSET_MAX, paramsd.OFFSET_LOWERED_MAX)
    assert check_valid_with_hysteresis(True, -12.9, paramsd.OFFSET_MAX, paramsd.OFFSET_LOWERED_MAX)
    assert not check_valid_with_hysteresis(True, 13.0, paramsd.OFFSET_MAX, paramsd.OFFSET_LOWERED_MAX)

  def test_recovers_below_lowered_limit(self):
    # once invalid, validity returns below 10.5 (base: below 8), so a persistent ~8.5-9 deg offset can re-validate
    assert check_valid_with_hysteresis(False, 9.0, paramsd.OFFSET_MAX, paramsd.OFFSET_LOWERED_MAX)
    assert not check_valid_with_hysteresis(False, 10.5, paramsd.OFFSET_MAX, paramsd.OFFSET_LOWERED_MAX)
