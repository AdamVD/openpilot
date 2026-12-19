"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom

# 2018 Odyssey: after a hard driver pull the EPS can lock LKAS out (STEER_STATUS 3 at speed) and give no assist
# until the LKAS request has been off for 1 s. The car interface sets carStateSP.steerRackLockout from the lockout
# until 1 s after the rack has left it, and carState.steerFaultTemporary with it, so controlsd drops the request and
# lateral comes back by itself. This only tells the driver: the ordinary steer-fault alert stays quiet while the
# wheel is being held, which is exactly when a lockout happens.
#
# carStateSP is read on its own SubMaster so selfdrived's service checks are untouched.

EventNameSP = custom.OnroadEventSP.EventName

MAX_AGE = 0.5   # s; a flag older than this (carStateSP stopped arriving) is not shown


def rack_lockout_event(lockout: bool, age: float) -> bool:
  """`age` = seconds since the carStateSP carrying the flag was received."""
  return bool(lockout) and math.isfinite(age) and abs(age) < MAX_AGE


class RackLockoutAlert:
  def __init__(self):
    self.sm = messaging.SubMaster(['carStateSP'])

  def update(self, events_sp, lateral_wanted: bool) -> bool:
    """Call once per selfdrived cycle. Adds the event while the rack reports a lockout and steering assist is switched
    on (one 0.13 s lockout flag with assist off in 117 h of logs: nothing to tell the driver then)."""
    self.sm.update(0)
    if not self.sm.seen['carStateSP']:
      return False
    age = time.monotonic() - self.sm.recv_time['carStateSP']
    active = lateral_wanted and rack_lockout_event(self.sm['carStateSP'].steerRackLockout, age)
    if active:
      events_sp.add(EventNameSP.steerRackLockout)
    return active
