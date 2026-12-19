"""
Every param the Odyssey port (branch sp1-odyssey) registers is known to SunnyLink: it appears as a setting in the
compiled settings_ui.json, so it can be read and changed from SunnyLink on a device that has no on-screen page for it
(the comma four has no vehicle-brand or steering-pause pages).
"""
import json
import os

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase

SETTINGS_UI_JSON = os.path.join(os.path.dirname(__file__), "..", "settings_ui.json")

# name -> (type name, default) as the port registers them in common/params_keys.h
PORT_PARAMS = {
  "HondaEnforceStockLongitudinal": ("BOOL", True),
  "CurveExitPauseLateralControl": ("INT", 1),
  "SharpTurnPauseLateralControl": ("INT", 1),
  "SteerSaturatedMinSpeed": ("INT", 50),
  "LatNudgeMode": ("INT", 0),
  "LatNudgeYieldCounts": ("INT", 1500),
}

# registered by the port but internal, so deliberately not a SunnyLink setting
INTERNAL_PARAMS = {
  "SunnylinkAutoRebootOnUpdate": ("BOOL", None),   # armed by sunnylinkd on a SunnyLink branch change, consumed by updated
}


def _setting_keys(node, out):
  if isinstance(node, dict):
    if isinstance(node.get("key"), str) and "widget" in node:
      out.add(node["key"])
    for v in node.values():
      _setting_keys(v, out)
  elif isinstance(node, list):
    for v in node:
      _setting_keys(v, out)
  return out


class TestOdysseyPortParams(OpenpilotTestCase):
  def test_registered_with_type_and_default(self):
    params = Params()
    keys = set(params.all_keys())
    for name, (type_name, default) in (PORT_PARAMS | INTERNAL_PARAMS).items():
      assert name.encode() in keys, name
      assert params.get_type(name).name == type_name, (name, params.get_type(name))
      assert params.get_default_value(name) == default, (name, params.get_default_value(name))

  def test_every_port_param_is_a_sunnylink_setting(self):
    with open(SETTINGS_UI_JSON) as f:
      keys = _setting_keys(json.load(f), set())
    missing = sorted(set(PORT_PARAMS) - keys)
    assert missing == [], f"no SunnyLink setting for {missing}"
    assert not set(INTERNAL_PARAMS) & keys
