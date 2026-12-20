"""
SunnyLink branch switching (Odyssey fork b6cc1c908d): a Target Branch picker on the SunnyLink Software page; a branch
change while offroad asks the updater to fetch now (SIGHUP). The updater is upstream's, unchanged: the update installs
at the next reboot. The fork's auto-reboot-to-install is not ported.

TestBranchPickerInjection is ported from the fork's test_settings_schema.py (5 tests). TestSaveParamsBranchChange
covers the saveParams side, which the fork did not test.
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

  def test_change_offroad_fetches(self, mocker):
    params, system = self._save(mocker, "other", "sp1-odyssey", True)
    assert params.get("UpdaterTargetBranch") == "other"
    system.assert_called_once_with("pkill -SIGHUP -f system.updated.updated")

  def test_same_branch_or_onroad_does_nothing(self, mocker):
    for new, old, offroad in (("sp1-odyssey", "sp1-odyssey", True), ("other", "sp1-odyssey", False)):
      _params, system = self._save(mocker, new, old, offroad)
      system.assert_not_called()
