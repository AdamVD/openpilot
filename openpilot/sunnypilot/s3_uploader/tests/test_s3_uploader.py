"""
s3_uploader, ported from the Odyssey fork (001a054be9, sunnypilot/s3_uploader/). The fork's test_sigv4.py and
test_dryrun.py were scripts with a main(), not collected tests; they become test cases here.

test_sigv4: the fork compared against botocore live. botocore is not in this tree's venv, so the expected signatures
below were produced once by botocore 1.43.33 (S3SigV4Auth, UNSIGNED-PAYLOAD) for the fork script's own three cases.
"""
import datetime
import os
import tempfile
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.s3_uploader import sigv4
from openpilot.sunnypilot.s3_uploader import uploader as up
from openpilot.sunnypilot.s3_uploader.config import S3Config

AK, SK = "AKIAIOSFODNN7EXAMPLE", "wJalrXUtnFEMI/K7MDENG/bPxRfiCYEXAMPLEKEY"
NOW = datetime.datetime(2026, 6, 21, 12, 0, 0, tzinfo=datetime.UTC)
BOTOCORE_CASES = [
  ("us-east-1", "my-rlog-bucket", "rlogs/abc123/00000001--a3c20ba54385--0/rlog.zst",
   "774c9ee8f3a8e29632062e13dc12474d8c037c5c1170618aa3f395faf3dc118a"),
  ("us-west-2", "my.rlog.bucket", "rlogs/dead-beef/12345678--ffffffffffff--12/rlog.zst",
   "4e9c870fd994810e3df80ad0f81cb8239a4e18bb3f77cdc3dd7af6aa0e12ef00"),
  ("eu-central-1", "bucket", "p/d/seg/rlog.zst",
   "556d1b2343e1d938c3ecc9976fca5248a010f7dc3ee2f749cbdc781aab18c612"),
]


def _seg(root, name, locked=False, rlog=True):
  d = os.path.join(root, name)
  os.makedirs(d)
  if rlog:
    with open(os.path.join(d, "rlog.zst"), "wb") as f:
      f.write(b"\x28\xb5\x2f\xfd" + b"x" * 100)
  with open(os.path.join(d, "qlog.zst"), "wb") as f:   # qlogs are not uploaded
    f.write(b"q" * 10)
  if locked:
    open(os.path.join(d, "rlog.lock"), "w").close()


class TestSigV4(OpenpilotTestCase):
  def test_matches_botocore(self):
    for region, bucket, key, signature in BOTOCORE_CASES:
      url, headers = sigv4.sign_put(AK, SK, region, bucket, key, now=NOW)
      assert url == f"https://{bucket}.s3.{region}.amazonaws.com/{key}"
      assert headers["x-amz-content-sha256"] == "UNSIGNED-PAYLOAD"
      assert headers["Authorization"] == (f"AWS4-HMAC-SHA256 Credential={AK}/{NOW:%Y%m%d}/{region}/s3/aws4_request, " +
                                          f"SignedHeaders=host;x-amz-content-sha256;x-amz-date, Signature={signature}")


class TestDryRun(OpenpilotTestCase):
  def test_rlog_only_oldest_first_lock_skip_dedup(self):
    with tempfile.TemporaryDirectory() as root, mock.patch.object(up, "fake_upload", True):
      _seg(root, "00000001--aaaaaaaaaaaa--0")
      _seg(root, "00000002--bbbbbbbbbbbb--0")
      _seg(root, "00000003--cccccccccccc--0", locked=True)
      _seg(root, "00000004--dddddddddddd--0", rlog=False)

      cfg = S3Config(bucket="my-rlogs", region="us-east-1", access_key="AK", secret_key="SK", prefix="rlogs")
      u = up.Uploader(cfg, dongle_id="dead1234", root=root)

      keys = [k for k, _ in u.list_upload_files()]
      assert keys == ["rlogs/dead1234/00000001--aaaaaaaaaaaa--0/rlog.zst",
                      "rlogs/dead1234/00000002--bbbbbbbbbbbb--0/rlog.zst"]

      assert u.step(network_type=0) is True
      assert u.next_file_to_upload()[0] == "rlogs/dead1234/00000002--bbbbbbbbbbbb--0/rlog.zst"   # first one deduped
      assert u.step(network_type=0) is True
      assert u.next_file_to_upload() is None
      assert u.step(network_type=0) is None


class TestProcessRegistration(OpenpilotTestCase):
  def test_runs_offroad_only(self):
    from openpilot.system.manager.process_config import managed_processes, only_offroad
    p = managed_processes["s3_uploader"]
    assert p.module == "openpilot.sunnypilot.s3_uploader.uploader"
    assert p.should_run is only_offroad
