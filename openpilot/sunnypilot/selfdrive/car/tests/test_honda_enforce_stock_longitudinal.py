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
from opendbc.car.structs import car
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

  def test_toggle_visible_only_on_nidec(self):
    # vehicle_settings sections are keyed by brand and carry no visibility of their own (VehicleBrandSettings), so the
    # Nidec scope sits on the item, as the hyundai section scopes HyundaiLongitudinalTuning
    vis = {i["key"]: i for i in self._honda_items()}[KEY].get("visibility", [])
    assert {"type": "capability", "field": "honda_nidec", "equals": True} in vis

  def _caps(self, brand, honda, toyota=False, platform="HONDA_ODYSSEY"):
    p = Params()
    p.put_bool(KEY, honda, block=True)
    p.put_bool("ToyotaEnforceStockLongitudinal", toyota, block=True)
    p.put("CarPlatformBundle", {"brand": brand, "platform": platform if brand == "honda" else ""}, block=True)
    return generate_capabilities(p)

  def test_capability_honda_on(self):
    caps = self._caps("honda", True)
    assert caps["honda_nidec"] is True
    assert caps["stock_longitudinal"] is True

  def test_capability_honda_off(self):
    assert self._caps("honda", False)["stock_longitudinal"] is False

  def test_capability_honda_bosch_ignores_param(self):
    # opendbc applies the param on Nidec only; a Bosch Honda keeps its own longitudinal whatever the value
    caps = self._caps("honda", True, platform="HONDA_CIVIC_BOSCH")
    assert caps["honda_nidec"] is False
    assert caps["stock_longitudinal"] is False

  def test_capability_honda_nidec_from_carparams_without_bundle(self):
    p = Params()
    p.put_bool(KEY, True, block=True)
    p.remove("CarPlatformBundle")
    for car_name, nidec in ((HONDA.HONDA_ODYSSEY, True), (HONDA.HONDA_CIVIC_BOSCH, False)):
      flags = interfaces[car_name].get_non_essential_params(car_name).flags
      p.put("CarParamsPersistent", car.CarParams.new_message(brand="honda", carFingerprint=car_name, flags=flags).to_bytes(), block=True)
      caps = generate_capabilities(p)
      assert caps["brand"] == "honda"
      assert caps["honda_nidec"] is nidec, car_name
      assert caps["stock_longitudinal"] is nidec, car_name

  def test_capability_not_honda_ignores_honda_default(self):
    # the Honda param defaults ON; it must not report stock longitudinal for another brand
    assert self._caps("toyota", True, toyota=False)["stock_longitudinal"] is False
    assert self._caps("toyota", True, toyota=True)["stock_longitudinal"] is True


class TestHondaEnforceStockLongitudinalParamsFile(OpenpilotTestCase):
  """What the base params layer hands to the car interface for each state of the file on disk."""
  def _write_raw(self, raw: bytes):
    p = Params()
    p.put_bool(KEY, True, block=True)
    with open(p.get_param_path(KEY), "wb") as f:
      f.write(raw)

  def _passed(self):
    return _params_dict(initialize_params(Params()))[KEY]

  def test_empty_file_passes_default_on(self):
    # params.py get(): b"" is treated as unset and return_default gives the registered default
    self._write_raw(b"")
    assert self._passed() is True

  def test_corrupted_file_passes_off_KNOWN_HAZARD(self):
    # params.py CPP_2_PYTHON BOOL is `v == b"1"`: it never raises, so a present, unreadable value is False, which is
    # openpilot longitudinal, and manager.py's default write (only when get() is None) does not repair it.
    # Pinned so that a fail-safe fix (see openpilot-PORT.md) has to flip this test on purpose.
    for raw in (b"x", b"1\n", b"true", b"\x00"):
      self._write_raw(raw)
      assert self._passed() is False, raw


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

  def _from_params(self):
    from opendbc.sunnypilot.car.interfaces import setup_interfaces as sp_setup_interfaces
    CarInterface = interfaces[HONDA.HONDA_ODYSSEY]
    CP = CarInterface.get_non_essential_params(HONDA.HONDA_ODYSSEY)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, HONDA.HONDA_ODYSSEY)
    sp_setup_interfaces(CarInterface, CP, CP_SP, initialize_params(Params()))
    return CP, CP_SP

  def test_never_set_is_factory_acc(self):
    # a device that never had the key: initialize_params passes the registered default (return_default=True)
    Params().remove(KEY)
    CP, CP_SP = self._from_params()
    assert CP.openpilotLongitudinalControl is False
    assert CP_SP.flags & HondaFlagsSP.STOCK_LONGITUDINAL

  def test_raw_0_is_openpilot_long(self):
    Params().put(KEY, False, block=True)
    assert open(Params().get_param_path(KEY), "rb").read() == b"0"
    CP, CP_SP = self._from_params()
    assert CP.openpilotLongitudinalControl is True
    assert not CP_SP.flags & HondaFlagsSP.STOCK_LONGITUDINAL

  def test_raw_1_is_factory_acc(self):
    Params().put(KEY, True, block=True)
    assert open(Params().get_param_path(KEY), "rb").read() == b"1"
    CP, CP_SP = self._from_params()
    assert CP.openpilotLongitudinalControl is False
    assert CP_SP.flags & HondaFlagsSP.STOCK_LONGITUDINAL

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
