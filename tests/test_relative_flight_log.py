"""Exercise logging under disk backpressure without opening any transport."""
import csv
import io
import math
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from queue import Queue
from tempfile import TemporaryDirectory
from threading import Event, get_ident
from types import SimpleNamespace
from unittest.mock import patch

from controller.relative_visual_yaw import RelativeVisualYawTrial
from formation.relative_preview import IllustrativePose
from scripts.relative_flight_log import COLUMNS, RelativeFlightLog
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import DataTimestamp, Vector3
from vision.frame_timing import FrameTiming
from vision.target_stream import VisionObservation, VisionTarget
from vision.yaw_alignment_preview import VisualYawParameters


class FlightLogTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "test.csv"
        p = Vector3(0, 0, 1)
        self.leader = IllustrativePose("body_5", "WORLD_FLU", p, 0)
        self.follower = IllustrativePose("body_4", "WORLD_FLU", p, math.radians(-179))
        params = VisualYawParameters(-1, .3, .25, .5, 2, 15)
        self.trial = RelativeVisualYawTrial(params, tag_id=0, duration_s=15)
        self.nav = SimpleNamespace(visual=self.trial, target=p, reference=p, within=True,
            transform=CoordinateTransform(math.radians(-37), Vector3(0, 0, 0)),
            target_yaw=math.radians(179), reference_yaw=math.radians(179),
            sequence=SimpleNamespace(active_stage="DESCEND", status=SimpleNamespace(value="FINAL_HOLD")),
            fsm=SimpleNamespace(phase=SimpleNamespace(value="HOLD")),
            streamer=SimpleNamespace(sent_count=0))
        self.state = SimpleNamespace(world=SimpleNamespace(timestamp=DataTimestamp(receive_time_ns=1)),
                                    attitude=SimpleNamespace(euler_timestamp=DataTimestamp(receive_time_ns=2)))
        self.obs = VisionObservation(0, False, None, None, 2, "DISCONNECTED", "DISCONNECTED")

    def record(self, log, jitter=0):
        self.nav.streamer.sent_count += 1
        now = self.nav.streamer.sent_count * 50_000_000
        log.record(now=now, origin=0, tx_ns=now+jitter, nav=self.nav, prior=self.nav.reference,
                   leader=self.leader, follower=self.follower, ls=self.state, fs=self.state, obs=self.obs)

    def rows(self):
        with self.path.open(encoding="utf-8", newline="") as f:
            return list(csv.DictReader(f))

    def test_header_exclusive_creation_and_immutable_snapshots(self):
        log = RelativeFlightLog(self.path)
        try:
            with self.assertRaises(FileExistsError):
                RelativeFlightLog(self.path)
            self.record(log)
            self.state.world.timestamp = DataTimestamp(receive_time_ns=95_000_000)
            self.nav.within = False
            self.record(log, jitter=2_500_000)
        finally:
            log.close()
        self.assertIsNone(log.error)
        a, b = self.rows()
        self.assertEqual(tuple(a), COLUMNS)
        self.assertEqual(len(COLUMNS), len(set(COLUMNS)))
        self.assertEqual((a["within"], b["within"]), ("True", "False"))
        self.assertAlmostEqual(float(a["leader_position_age_ms"]), 49.999999)
        self.assertEqual(float(b["leader_position_age_ms"]), 5)
        self.assertEqual(float(b["tx_gap_ms"]), 52.5)
        self.assertAlmostEqual(float(a["yaw_error_deg"]), 2)
        self.assertAlmostEqual(float(a["target_yaw_px4_deg"]), 144.)
        self.assertAlmostEqual(float(a["reference_yaw_px4_deg"]), 144.)
        self.assertEqual(a["vision_sign"], "-1")
        self.assertEqual(a["signed_error_deg"], "")
        self.assertEqual(a["frame_id"], "")
        self.assertEqual(a["vision_rx_age_ms"], "")
        self.assertEqual(a["tag_xyz_reason"], "DISCONNECTED")
        self.assertEqual(a["tag_camera_x_mm"], "")

    def test_camera_mm_are_current_only_and_do_not_reuse_last_pose(self):
        log = RelativeFlightLog(self.path)
        try:
            for i, (tag, depth) in enumerate(((0, 312), (1, 312), (0, 0), (0, 314)), 1):
                now = i * 50_000_000
                sample = VisionTarget(i, now, tag, (-16.5, 22, depth), 0, 0, 0, True)
                self.obs = VisionObservation(now, True, sample, now, 1, "", timing=FrameTiming.simulated(now))
                self.record(log)
        finally:
            log.close()
        rows = self.rows()
        self.assertEqual([r["tag_xyz_reason"] for r in rows], ["", "WRONG_TAG", "NONPOSITIVE_DEPTH", ""])
        self.assertEqual([r["tag_camera_z_mm"] for r in rows], ["312", "", "", "314"])
        self.assertEqual((rows[0]["tag_camera_x_mm"], rows[0]["tag_camera_y_mm"]), ("-16.5", "22"))

    def test_limit_window_and_trigger_persist_independently_of_latest_raw_sample(self):
        log = RelativeFlightLog(self.path)
        try:
            for i in range(1, 201):
                now = i * 50_000_000
                error = -4 if self.trial.takeover_required else 8
                sample = VisionTarget(i, now, 0, (0, 0, 200), 0, error, error, False)
                self.obs = VisionObservation(now, True, sample, now, 1, "", timing=FrameTiming.simulated(now))
                self.trial.step(final_hold=True, within=True, tracking_error_m=0, observation=self.obs,
                                now_ns=now, qualified_ns=50_000_000)
                self.record(log)
                if error == -4:
                    break
        finally:
            log.close()
        rows = self.rows()
        self.assertEqual(rows[0]["yaw_limit_samples"], "")
        before, trigger, recovered = rows[-3:]
        self.assertEqual(before["yaw_limit_samples"], "20")
        self.assertEqual(before["yaw_limit_tripped"], "False")
        self.assertEqual(float(before["yaw_limit_no_progress_s"]), .95)
        for row in (trigger, recovered):
            self.assertEqual(row["vision_reason"], "YAW_SATURATION_TAKEOVER")
            self.assertEqual(row["yaw_limit_tripped"], "True")
            self.assertEqual(row["yaw_limit_samples"], "21")
            self.assertEqual(float(row["yaw_limit_no_progress_s"]), 1.)
            self.assertEqual(float(row["yaw_limit_required_s"]), 1.)
            self.assertEqual(float(row["yaw_limit_best_abs_error_deg"]), 8.)
            self.assertEqual(float(row["yaw_limit_raw_error_deg"]), 8.)
            self.assertEqual(float(row["yaw_limit_filtered_error_deg"]), -8.)
            self.assertEqual(row["filtered_error_deg"], "")
        self.assertEqual(float(recovered["raw_yaw_error_deg"]), -4.)

    def test_busy_writer_never_waits_for_disk_on_producer(self):
        log = RelativeFlightLog(self.path, capacity=1)
        started, release, drained = Event(), Event(), Event()
        writer = log._writer.writerow
        producer = get_ident()

        def stalled(row):
            self.assertNotEqual(get_ident(), producer)
            started.set()
            self.assertTrue(release.wait(2))
            writer(row)
            if row["tx_count"] == 2:
                drained.set()

        output = io.StringIO()
        try:
            with patch.object(log._writer, "writerow", stalled):
                self.record(log)
                self.assertTrue(started.wait(2))
                self.record(log)
                for _ in range(20):
                    self.record(log)
                self.assertEqual(log.dropped, 20)
                release.set()
                self.assertTrue(drained.wait(2))
                self.record(log)
        finally:
            release.set()
            with redirect_stdout(output):
                log.close()
        self.assertIsNone(log.error)
        self.assertIn("dropped: 20", output.getvalue())
        rows = self.rows()
        self.assertEqual([r["tx_count"] for r in rows], ["1", "2", "23"])
        self.assertEqual(rows[-1]["log_dropped"], "20")
        self.assertEqual(float(rows[-1]["tx_gap_ms"]), 50)

    def test_idle_writer_wakes_and_flushes_even_with_frozen_queue_clock(self):
        idle = Event()

        class ObservedQueue(Queue):
            reads = 0

            def get(self, *args, **kwargs):
                self.reads += 1
                if self.reads == 2:
                    idle.set()
                return super().get(*args, **kwargs)

        with patch("scripts.relative_flight_log.Queue", ObservedQueue), patch("queue.time", return_value=0):
            log = RelativeFlightLog(self.path)
            try:
                self.record(log)
                self.assertTrue(idle.wait(2))
            finally:
                log.close()
        self.assertIsNone(log.error)
        self.assertEqual(len(self.rows()), 1)

    def test_write_error_is_reported_without_interrupting_producer(self):
        log = RelativeFlightLog(self.path)
        output = io.StringIO()
        with patch.object(log._writer, "writerow", side_effect=OSError("disk full")):
            self.record(log)
            log._thread.join(timeout=2)
            self.record(log)
            with redirect_stdout(output):
                log.close()
        self.assertIn("disk full", output.getvalue())
        self.assertEqual(log.dropped, 1)
        self.assertEqual(log.written, 0)

    def test_snapshot_failure_cannot_escape_into_control_loop(self):
        log = RelativeFlightLog(self.path)
        output = io.StringIO()
        with patch.object(log, "_snapshot", side_effect=ValueError("snapshot unavailable")):
            self.record(log)
        with redirect_stdout(output):
            log.close()
        self.assertIn("snapshot unavailable", output.getvalue())
        self.assertEqual(log.dropped, 1)

    def test_prior_reference_explains_tracking_takeover(self):
        log = RelativeFlightLog(self.path)
        try:
            self.nav.within = False
            prior = Vector3(0, 0, 1)
            self.follower = IllustrativePose("body_4", "WORLD_FLU", Vector3(0, 0, 1.201), 0)
            self.nav.reference = self.nav.target = self.follower.position_m
            self.nav.reference_yaw = self.nav.target_yaw = self.follower.yaw_rad
            self.trial.step(final_hold=True, within=True, tracking_error_m=0,
                            observation=self.obs, now_ns=1, qualified_ns=1)
            self.trial.step(final_hold=True, within=False, tracking_error_m=.201,
                            observation=self.obs, now_ns=50_000_000)
            log.record(now=50_000_000, origin=0, tx_ns=50_000_000, nav=self.nav, prior=prior,
                       leader=self.leader, follower=self.follower, ls=self.state, fs=self.state, obs=self.obs)
        finally:
            log.close()
        row, = self.rows()
        self.assertEqual(row["takeover_detail"], "POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertAlmostEqual(float(row["prior_tracking_error_m"]), .201)
        self.assertEqual(float(row["tracking_error_m"]), 0.)
        self.assertEqual(float(row["reference_lag_z_m"]), 0.)
        self.assertEqual(float(row["error_z_m"]), 0.)

    def test_capture_age_in_worker_and_latched_reason_when_late_frame_recovers(self):
        log = RelativeFlightLog(self.path)
        ms = 1_000_000
        origin = 10**16 + 1
        try:
            # The frame enters the cache on time, but misses the control tick
            # by one nanosecond. A later healthy row must preserve the cause.
            captures = (50*ms-1, 60*ms, 80*ms, 100*ms, 120*ms, 140*ms, 150*ms-1, 400*ms)
            for i, captured in enumerate(captures, 1):
                now = i * 50 * ms
                receipt = now-ms if i == 7 else now
                stamp = origin+captured
                target = VisionTarget(i, stamp, 0, (0, 0, 100), 0, 8, 8, False)
                timing = FrameTiming.simulated(captured)
                self.obs = VisionObservation(receipt, True, target, receipt, 1, "", timing=timing)
                self.trial.step(final_hold=True, within=True, tracking_error_m=0,
                                observation=self.obs, now_ns=now, qualified_ns=50*ms)
                self.record(log)
        finally:
            log.close()
        self.assertIsNone(log.error)
        rows = self.rows()
        self.assertEqual(rows[0]["vision_timing_reason"], "CAPTURE_BEFORE_GATE")
        bad, healthy = rows[-2:]
        self.assertEqual(bad["vision_timing_reason"], "STALE_CAPTURE")
        self.assertEqual(bad["tag_xyz_reason"], "STALE_CAPTURE")
        self.assertEqual(bad["tag_camera_z_mm"], "")
        self.assertEqual(bad["vision_rx_reason"], "")
        self.assertEqual(float(bad["vision_rx_age_ms"]), 1)
        self.assertEqual(float(bad["vision_delivery_upper_ms"]), 199.000001)
        self.assertEqual(float(bad["vision_age_upper_ms"]), 200.000001)
        self.assertEqual(int(bad["vision_source_stamp_ns"]), origin+150*ms-1)
        self.assertEqual(bad["vision_processing_ms"], "")
        self.assertEqual(bad["vision_network_upper_ms"], "")
        self.assertEqual(bad["takeover_detail"], "STALE_CAPTURE")
        self.assertEqual(healthy["vision_timing_reason"], "")
        self.assertEqual(healthy["takeover_detail"], "STALE_CAPTURE")
        self.assertEqual(healthy["visual_offset_deg"], rows[-3]["visual_offset_deg"])

    def test_unverified_source_stamp_is_diagnostic_only(self):
        raw = VisionTarget(1, 10**16+1, 0, (0, 0, 100), 0, 8, 8, False)
        self.obs = VisionObservation(50_000_000, True, None, 49_000_000, 2,
                                     "UNVERIFIED_CAPTURE_TIME", raw_sample=raw)
        log = RelativeFlightLog(self.path)
        try:
            self.record(log)
        finally:
            log.close()
        row, = self.rows()
        self.assertEqual(int(row["vision_source_stamp_ns"]), raw.stamp_ns)
        self.assertEqual(row["vision_timing_reason"], "UNVERIFIED_CAPTURE_TIME")
        self.assertEqual(float(row["vision_rx_age_ms"]), 1.)
        for key in ("raw_yaw_error_deg", "stamp_ns", "vision_age_upper_ms", "vision_capture_earliest_ns"):
            self.assertEqual(row[key], "")

    def test_wrong_tag_diagnostic_persists_after_recovery(self):
        log = RelativeFlightLog(self.path)
        try:
            for i, tag in enumerate((0, 0, 7, 0), 1):
                now = i * 50_000_000
                sample = VisionTarget(i, now, tag, (0, 0, 100), 0, 8, 8, False)
                self.obs = VisionObservation(now, True, sample, now, i // 3, "",
                                             timing=FrameTiming.simulated(now))
                self.trial.step(final_hold=True, within=True, tracking_error_m=0,
                                observation=self.obs, now_ns=now, qualified_ns=50_000_000)
                self.record(log)
        finally:
            log.close()
        _, _, bad, recovered = self.rows()
        self.assertEqual(bad["vision_error_deg"], "")
        self.assertEqual(bad["raw_yaw_error_deg"], "8")
        self.assertEqual(bad["takeover_detail"], "WRONG_TAG")
        self.assertEqual(recovered["takeover_detail"], "WRONG_TAG")
        self.assertEqual(recovered["tag_id"], "0")


if __name__ == "__main__":
    unittest.main()
