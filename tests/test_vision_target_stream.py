"""SSE framing, invalidation, sequence and local age; no network."""
import json
import unittest
from vision.target_stream import LatestVisionTarget, iter_target_payloads


def payload(**updates):
    return json.dumps(dict(frame_id=42,stamp_ns=3689599005643,tag_id=0,valid=True,
        tag_xyz_mm=[120.0,15.0,300.0],arm_yaw_deg=102.41,aircraft_yaw_deg=149.12,
        yaw_error_deg=46.71,yaw_ok=False,**{}) | updates)


class VisionTests(unittest.TestCase):
    def setUp(self):
        self.feed=LatestVisionTarget(max_age_ms=200)
        self.feed.begin_connection()
        self.now=1_000_000_000

    def test_sse_named_multiline_and_incomplete(self):
        lines=[b": keepalive\n",b"event: status\n",b"data: ignore\n",b"\n",
               b"event: target\n",b'data: {"valid":\n',b'data: true}\n',b"\n",
               b"event: target\n",b"data: incomplete\n"]
        self.assertEqual(list(iter_target_payloads(lines)),['{"valid":\ntrue}'])

    def test_valid_sample_raw_units_and_yaw_once(self):
        self.feed.accept(payload(),receipt_ns=self.now)
        snap=self.feed.snapshot(now_ns=self.now+10_000_000)
        self.assertTrue(snap["usable"])
        self.assertEqual(snap["target"]["tag_xyz_mm"],(120,15,300))
        self.assertEqual(snap["target"]["yaw_error_deg"],46.71)
        self.assertFalse(snap["control_enabled"])

    def test_invalid_and_stale_clear_target(self):
        self.feed.accept(payload(),receipt_ns=self.now)
        self.assertTrue(self.feed.snapshot(now_ns=self.now)["usable"])
        self.assertIsNone(self.feed.snapshot(now_ns=self.now+201_000_000)["target"])
        self.feed.accept('{"valid": false}',receipt_ns=self.now+210_000_000)
        self.assertIsNone(self.feed.snapshot(now_ns=self.now+210_000_000)["target"])
        self.feed.accept(payload(stamp_ns=3689599005644,tag_xyz_mm=[1,2,float("nan")]),
                         receipt_ns=self.now+220_000_000)
        self.assertEqual(self.feed.snapshot(now_ns=self.now+220_000_000)["reason"],"INVALID_PAYLOAD")

    def test_duplicate_and_disconnection_cannot_reuse_pose(self):
        self.feed.accept(payload(),receipt_ns=self.now)
        self.feed.accept(payload(),receipt_ns=self.now+5_000_000)
        self.assertEqual(self.feed.snapshot(now_ns=self.now+5_000_000)["reason"],"NON_MONOTONIC_SOURCE_STAMP")
        self.feed.end_connection()
        self.assertFalse(self.feed.snapshot(now_ns=self.now+6_000_000)["usable"])
        self.feed.begin_connection()
        self.feed.accept(payload(stamp_ns=1),receipt_ns=self.now+10_000_000)
        self.assertTrue(self.feed.snapshot(now_ns=self.now+10_000_000)["usable"])

    def test_invalid_frame_advances_source_high_watermark(self):
        self.feed.accept(payload(stamp_ns=10),receipt_ns=self.now)
        self.feed.accept(payload(stamp_ns=12,valid=False),receipt_ns=self.now+1)
        self.feed.accept(payload(stamp_ns=11),receipt_ns=self.now+2)
        self.assertFalse(self.feed.snapshot(now_ns=self.now+2)["usable"])
        self.assertEqual(self.feed.snapshot(now_ns=self.now+2)["reason"],"NON_MONOTONIC_SOURCE_STAMP")

    def test_reject_non_boolean_validity_and_out_of_range_yaw(self):
        for bad in (payload(valid=1),payload(yaw_error_deg=181),payload(tag_xyz_mm=[1,2]),payload(tag_id=True)):
            self.feed.accept(bad,receipt_ns=self.now)
            self.assertFalse(self.feed.snapshot(now_ns=self.now)["usable"])


if __name__=="__main__":
    unittest.main()
