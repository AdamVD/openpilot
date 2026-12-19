"""
SunnyLink branch switching (Odyssey fork b6cc1c908d): a Target Branch picker on the SunnyLink Software page; a branch
change while offroad arms SunnylinkAutoRebootOnUpdate and asks the updater to fetch; the updater reboots to install
once the update is finalized, offroad only.

TestBranchPickerInjection is ported from the fork's test_settings_schema.py (5 tests). The fork's two
selfdrive/test/test_updated.py integration tests (real git remotes, a running updated) cannot be ported: this tree has
no test_updated.py harness. They become unit tests of the same decision (TestUpdaterReboot) plus the saveParams side
(TestSaveParamsBranchChange), which the fork did not test.
"""
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.sunnylink.tools.generate_settings_schema import _build_branch_options, generate_schema


def _iter_panel_items(panel: dict):
  yield from panel.get("items", [])
  for section in panel.get("sections", []):
    yield from section.get("items", [])


def schema():
  return generate_schema()


class TestBranchPickerInjection(OpenpilotTestCase):
  """UpdaterTargetBranch options are injected at generation time from live params."""

  def test_target_branch_item_present(self, schema):
    software = next(p for p in schema["panels"] if p["id"] == "software")
    item = next((i for i in _iter_panel_items(software) if i["key"] == "UpdaterTargetBranch"), None)
    assert item is not None, "UpdaterTargetBranch picker missing from software panel"
    assert item["widget"] == "multiple_button"

  def test_options_ordered_like_on_device_picker(self):
    """Mirrors selfdrive/ui/layouts/settings/software.py ordering."""
    opts = _build_branch_options("foo,master,devel,my-long,nightly,devel-staging", "my-long")
    assert [o["value"] for o in opts] == ["master", "nightly", "devel", "devel-staging", "my-long", "foo"]
    assert all(o["value"] == o["label"] for o in opts)

  def test_never_emits_empty_value(self):
    for opts in (_build_branch_options("master,devel", "master"), _build_branch_options("", "sp-honda-202605-long")):
      assert opts and all(o["value"] for o in opts), f"empty value leaked: {opts}"

  def test_falls_back_to_current_branch_when_none_available(self):
    assert _build_branch_options("", "sp-honda-202605-long") == [{"value": "sp-honda-202605-long", "label": "sp-honda-202605-long"}]

  def test_empty_when_nothing_known(self):
    assert _build_branch_options("", "") == []

  def test_live_branches_reach_the_schema(self):
    params = Params()
    params.put("GitBranch", "sp1-odyssey", block=True)
    params.put("UpdaterAvailableBranches", "master,sp1-odyssey,other", block=True)
    software = next(p for p in generate_schema()["panels"] if p["id"] == "software")
    item = next(i for i in _iter_panel_items(software) if i["key"] == "UpdaterTargetBranch")
    assert [o["value"] for o in item["options"]] == ["master", "sp1-odyssey", "other"]


class TestUpdaterReboot(OpenpilotTestCase):
  def _decide(self, armed: bool, update_ready: bool, offroad: bool):
    from openpilot.system.updated.updated import reboot_for_branch_switch
    params = Params()
    params.put_bool("SunnylinkAutoRebootOnUpdate", armed, block=True)
    params.put_bool("IsOffroad", offroad, block=True)
    params.remove("DoReboot")
    return reboot_for_branch_switch(params, update_ready), params

  def test_offroad_finalized_reboots_and_consumes_flag(self):
    rebooted, params = self._decide(True, True, True)
    assert rebooted and params.get_bool("DoReboot")
    assert params.get("SunnylinkAutoRebootOnUpdate") is None

  def test_onroad_does_not_reboot_and_stays_armed(self):
    rebooted, params = self._decide(True, True, False)
    assert not rebooted and not params.get_bool("DoReboot")
    assert params.get_bool("SunnylinkAutoRebootOnUpdate")

  def test_not_armed_or_not_ready_does_nothing(self):
    for armed, ready in ((False, True), (True, False)):
      rebooted, params = self._decide(armed, ready, True)
      assert not rebooted and not params.get_bool("DoReboot")

  def test_empty_target_branch_falls_back_to_current(self):
    from openpilot.system.updated.updated import Updater
    u = Updater.__new__(Updater)
    u.params = Params()
    u.get_branch = lambda path: "sp1-odyssey"
    u.params.put("UpdaterTargetBranch", "", block=True)
    assert u.target_branch == "sp1-odyssey"
    u.params.put("UpdaterTargetBranch", "other", block=True)
    assert u.target_branch == "other"


class TestSaveParamsBranchChange(OpenpilotTestCase):
  def _save(self, mocker, new_branch: str, old_branch: str | None, offroad: bool):
    import base64
    from openpilot.sunnypilot.sunnylink.athena import sunnylinkd
    params = Params()
    mocker.patch.object(sunnylinkd, "params", params)
    system = mocker.patch.object(sunnylinkd.os, "system")
    if old_branch is not None:
      params.put("UpdaterTargetBranch", old_branch, block=True)
    params.put_bool("IsOffroad", offroad, block=True)
    sunnylinkd.saveParams({"UpdaterTargetBranch": base64.b64encode(new_branch.encode()).decode()})
    return params, system

  def test_change_offroad_arms_and_fetches(self, mocker):
    params, system = self._save(mocker, "other", "sp1-odyssey", True)
    assert params.get("UpdaterTargetBranch") == "other"
    assert params.get_bool("SunnylinkAutoRebootOnUpdate")
    system.assert_called_once_with("pkill -SIGHUP -f system.updated.updated")

  def test_same_branch_or_onroad_does_nothing(self, mocker):
    for new, old, offroad in (("sp1-odyssey", "sp1-odyssey", True), ("other", "sp1-odyssey", False)):
      params, system = self._save(mocker, new, old, offroad)
      assert not params.get_bool("SunnylinkAutoRebootOnUpdate")
      system.assert_not_called()
      params.remove("SunnylinkAutoRebootOnUpdate")
