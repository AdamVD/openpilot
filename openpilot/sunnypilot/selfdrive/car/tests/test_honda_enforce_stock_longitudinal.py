"""
HondaEnforceStockLongitudinal: the factory Honda ACC does gas and brake, openpilot steers.

The param is read once, by card, when it builds the car interface (selfdrive/car/card.py, via
sunnypilot initialize_params -> opendbc sunnypilot setup_interfaces), so a change takes effect on
the next ignition (onroad) cycle. These tests pin the openpilot side of that contract.
"""
import json
import os
import unittest

from opendbc.car import structs
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.car_helpers import interfaces
from openpilot.common.params import Params, ParamKeyFlag
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.interfaces import initialize_params
from openpilot.sunnypilot.sunnylink.capabilities import generate_capabilities

KEY = "HondaEnforceStockLongitudinal"
SETTINGS_UI_JSON = os.path.join(os.path.dirname(__file__), "..", "..", "..", "sunnylink", "settings_ui.json")

try:
  from opendbc.sunnypilot.car.honda.values_ext import HondaFlagsSP
  OPENDBC_HAS_HONDA_STOCK_LONG = hasattr(HondaFlagsSP, "STOCK_LONGITUDINAL")
except ImportError:
  OPENDBC_HAS_HONDA_STOCK_LONG = False


def _params_dict(params_list):
  return {k: v for d in params_list for k, v in d.items()}


class TestHondaEnforceStockLongitudinalParam(OpenpilotTestCase):
  def setUp(self):
    self.params = Params()

  def test_registered_bool_default_on(self):
    assert KEY.encode() in self.params.all_keys()
    assert self.params.get_default_value(KEY) is True
    self.params.remove(KEY)
    assert self.params.get(KEY, return_default=True) is True

  def test_persistent_and_backed_up(self):
    assert KEY.encode() in self.params.all_keys(ParamKeyFlag.PERSISTENT)
    assert KEY.encode() in self.params.all_keys(ParamKeyFlag.BACKUP)

  def test_initialize_params_passes_default_on_to_car_interface(self):
    self.params.remove(KEY)
    d = _params_dict(initialize_params(self.params))
    assert KEY in d
    assert int(d[KEY]) == 1

  def test_initialize_params_passes_off(self):
    self.params.put_bool(KEY, False, block=True)
    d = _params_dict(initialize_params(self.params))
    assert int(d[KEY]) == 0


class TestHondaEnforceStockLongitudinalSunnylink(OpenpilotTestCase):
  def setUp(self):
    with open(SETTINGS_UI_JSON) as f:
      self.ui = json.load(f)

  def _honda_items(self):
    honda = self.ui["vehicle_settings"].get("honda")
    assert honda is not None, "no honda section in the compiled settings_ui.json"
    return honda["items"]

  def test_toggle_in_compiled_settings(self):
    items = {i["key"]: i for i in self._honda_items()}
    assert KEY in items
    item = items[KEY]
    assert item["widget"] == "toggle"
    assert item.get("needs_onroad_cycle") is True
    rule_types = [r.get("type") for r in item.get("enablement", [])]
    assert "not_engaged" in rule_types

  def _caps(self, brand, honda, toyota=False):
    p = Params()
    p.put_bool(KEY, honda, block=True)
    p.put_bool("ToyotaEnforceStockLongitudinal", toyota, block=True)
    p.put("CarPlatformBundle", {"brand": brand, "platform": ""}, block=True)
    return generate_capabilities(p)

  def test_capability_honda_on(self):
    assert self._caps("honda", True)["stock_longitudinal"] is True

  def test_capability_honda_off(self):
    assert self._caps("honda", False)["stock_longitudinal"] is False

  def test_capability_not_honda_ignores_honda_default(self):
    # the Honda param defaults ON; it must not report stock longitudinal for another brand
    assert self._caps("toyota", True, toyota=False)["stock_longitudinal"] is False
    assert self._caps("toyota", True, toyota=True)["stock_longitudinal"] is True


@unittest.skipUnless(OPENDBC_HAS_HONDA_STOCK_LONG, "PENDING-OPENDBC: pinned opendbc has no HondaFlagsSP.STOCK_LONGITUDINAL / _initialize_honda")
class TestHondaEnforceStockLongitudinalCarInterface(OpenpilotTestCase):
  def _get_params(self, value):
    from opendbc.sunnypilot.car.interfaces import setup_interfaces as sp_setup_interfaces
    CarInterface = interfaces[HONDA.HONDA_ODYSSEY]
    CP = CarInterface.get_non_essential_params(HONDA.HONDA_ODYSSEY)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HONDA.HONDA_ODYSSEY)
    p = Params()
    p.put_bool(KEY, value, block=True)
    sp_setup_interfaces(CarInterface, CP, CP_SP, initialize_params(p))
    return CP, CP_SP

  def test_on_is_stock_long(self):
    CP, CP_SP = self._get_params(True)
    assert CP.openpilotLongitudinalControl is False
    assert CP.pcmCruise is True
    assert CP_SP.flags & HondaFlagsSP.STOCK_LONGITUDINAL

  def test_off_is_openpilot_long(self):
    CP, CP_SP = self._get_params(False)
    assert CP.openpilotLongitudinalControl is True
    assert not CP_SP.flags & HondaFlagsSP.STOCK_LONGITUDINAL
    assert CP.safetyConfigs[0].safetyModel == structs.CarParams.SafetyModel.hondaNidec
