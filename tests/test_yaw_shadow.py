"""Synthetic replay of real SSE schema. No socket or flight transport."""
import csv
import json
from io import StringIO
import unittest

from vision.target_stream import LatestVisionTarget
from vision.yaw_shadow import YawShadow, TICK_NS
from vision.yaw_alignment_preview import direction_hint


PARAMS=dict(sign=-1,gain_per_s=1,filter_tau_s=0,deadband_deg=0,
            max_rate_deg_s=5,max_offset_deg=15,max_age_ms=200)


class ShadowTests(unittest.TestCase):
    def setUp(self):
        self.feed=LatestVisionTarget()
        self.feed.begin_connection()
        self.shadow=YawShadow(self.feed,enabled=True)
        self.start=1_000_000_000
        self.board_stamp=30_000_000_000_000
        self.frame=0
        self.shadow.start(0,PARAMS,90,0,now_ns=self.start)

    def frame_at(self, i, error=1, valid=True, tag=0, extra_ns=0):
        self.frame+=1
        self.board_stamp+=10_000_000
        self.feed.accept(json.dumps(dict(frame_id=self.frame,stamp_ns=self.board_stamp,
                                        tag_id=tag,valid=valid,tag_xyz_mm=[0,0,200],
                                        arm_yaw_deg=0,aircraft_yaw_deg=error,
                                        yaw_error_deg=error,yaw_ok=False)),
                         receipt_ns=self.start+i*TICK_NS+extra_ns)

    def tick(self,i):
        self.shadow.tick(now_ns=self.start+i*TICK_NS)
        return self.shadow.snapshot()

    def test_sign_rate_and_zero_holds(self):
        for i in range(21):
            self.frame_at(i)
            state=self.tick(i)
        p=state["calculation"]
        self.assertAlmostEqual(p["offset_deg"],1)
        self.assertAlmostEqual(p["relative_target_yaw_deg"],91)
        self.assertEqual(state["stats"]["fresh_samples"],21)
        self.assertFalse(state["flight_commands_enabled"])
        self.frame_at(21,0)
        self.assertAlmostEqual(self.tick(21)["calculation"]["offset_deg"],1)
        self.frame_at(22,-1)
        self.assertAlmostEqual(self.tick(22)["calculation"]["offset_deg"],.95)

    def test_invalid_recovery_between_ticks(self):
        self.frame_at(0)
        self.tick(0)
        self.frame_at(1)
        old=self.tick(1)["calculation"]["offset_deg"]
        self.frame_at(1,valid=False,extra_ns=10_000_000)
        self.frame_at(2)
        state=self.tick(2)
        self.assertEqual(state["stats"]["discontinuities"],1)
        self.assertEqual(state["calculation"]["reason"],"PRIMED_NO_INTEGRATION")
        self.assertEqual(state["calculation"]["offset_deg"],old)
        self.frame_at(3)
        self.assertGreater(self.tick(3)["calculation"]["offset_deg"],old)

    def test_duplicate_stale_and_unexpected_tag(self):
        self.frame_at(0)
        self.tick(0)
        self.frame_at(1)
        old=self.tick(1)["calculation"]["offset_deg"]
        state=self.tick(2)
        self.assertEqual(state["stats"]["duplicate_ticks"],1)
        self.assertEqual(state["calculation"]["offset_deg"],old)
        state=self.tick(6)
        self.assertEqual(state["calculation"]["reason"],"STALE_TARGET")
        self.assertIsNone(state["calculation"]["filtered_error_deg"])
        self.frame_at(7,tag=2)
        self.assertEqual(self.tick(7)["calculation"]["reason"],"UNEXPECTED_TAG_ID")
        self.frame_at(8)
        state=self.tick(8)
        self.assertEqual(state["calculation"]["reason"],"PRIMED_NO_INTEGRATION")
        self.assertEqual(state["calculation"]["offset_deg"],old)

    def test_reconnect_and_tag_switch_between_ticks(self):
        self.frame_at(0)
        self.tick(0)
        self.frame_at(1)
        old=self.tick(1)["calculation"]["offset_deg"]
        self.feed.end_connection()
        self.feed.begin_connection()
        self.board_stamp=0
        self.frame_at(2)
        self.assertEqual(self.tick(2)["calculation"]["offset_deg"],old)
        self.frame_at(2,tag=1,extra_ns=10_000_000)
        self.frame_at(3)
        state=self.tick(3)
        self.assertEqual(state["calculation"]["offset_deg"],old)
        self.assertEqual(state["stats"]["discontinuities"],2)

    def test_timeout_gap_and_stop_export(self):
        self.frame_at(0)
        self.tick(0)
        self.frame_at(1)
        old=self.tick(1)["calculation"]["offset_deg"]
        self.frame_at(10)
        self.assertEqual(self.tick(10)["calculation"]["offset_deg"],old)
        state=self.shadow.stop(1)
        self.assertFalse(state["active"])
        self.assertEqual(state["calculation"]["reason"],"STOPPED")
        rows=list(csv.DictReader(StringIO(self.shadow.export_csv())))
        self.assertEqual(len(rows),3)
        self.assertEqual(rows[0]["stamp_ns"],str(30_000_010_000_000))
        self.assertEqual(rows[-1]["reason"],"PRIMED_NO_INTEGRATION")
        self.tick(11)
        self.assertEqual(self.shadow.snapshot()["trace_rows"],3)

    def test_prestart_sample_and_disabled_gate(self):
        self.shadow.stop(1)
        self.frame_at(1)
        self.shadow.start(2,PARAMS,45,0,now_ns=self.start+2*TICK_NS)
        self.assertEqual(self.tick(2)["calculation"]["reason"],"WAITING_POST_START_SAMPLE")
        disabled=YawShadow(self.feed,enabled=False)
        with self.assertRaises(ValueError):
            disabled.start(0,PARAMS,90,0)
        with self.assertRaises(ValueError):
            self.shadow.stop(1)

    def test_ground_direction_example_and_reason(self):
        before=dict(world_deg=-95,px4_deg=95,visual_error_deg=-93)
        after=dict(world_deg=163,px4_deg=197,visual_error_deg=9)
        r=direction_hint(before,after)
        self.assertEqual(r["suggested_sign"],-1)
        self.assertEqual(r["deltas_deg"],dict(world_deg=-102,px4_deg=102,visual_error_deg=102))
        r=direction_hint(before,before)
        self.assertEqual(r["reason"],"WORLD_ROTATION_OUTSIDE_2_TO_170_DEG")


if __name__=="__main__":
    unittest.main()
