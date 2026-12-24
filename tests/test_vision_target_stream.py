"""SSE framing, clock correlation and capture-to-use age, entirely in memory."""
from email.message import Message
import io
import json
import unittest
from unittest.mock import patch

from vision.frame_timing import CaptureClock, FrameTiming, timing_issue
from vision.read_only_receiver import ReadOnlyVisionReceiver
from vision.target_stream import LatestVisionTarget, iter_target_payloads


def payload(**updates):
    return json.dumps(dict(frame_id=42,stamp_ns=3689599005643,tag_id=0,valid=True,
        tag_xyz_mm=[120.0,15.0,300.0],arm_yaw_deg=102.41,aircraft_yaw_deg=149.12,
        yaw_error_deg=46.71,yaw_ok=False,**{}) | updates)


class VisionTests(unittest.TestCase):
    def setUp(self):
        self.feed=LatestVisionTarget(max_age_ms=200)
        self.now=1_000_000_000
        self.feed.begin_connection(clock=CaptureClock(3689599005643,self.now,self.now,0))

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

    def test_board_switch_is_strict_and_never_restores_an_invalid_pose(self):
        self.feed.begin_connection()
        for i, value in enumerate((True, False, "true", 1, 0, None, {}, [])):
            now = self.now+i*10_000_000
            self.feed.accept(payload(stamp_ns=now, child_power_off=value), receipt_ns=now)
            snap = self.feed.snapshot(now_ns=now)
            self.assertTrue(snap["usable"])
            self.assertIs(snap["child_power_off"], value if type(value) is bool else None)
        self.feed.accept(payload(stamp_ns=now+1), receipt_ns=now+1)
        self.assertIsNone(self.feed.observation(now_ns=now+1).power)
        self.feed.accept('{"valid":false,"stamp_ns":null,"child_power_off":true}',receipt_ns=now+2)
        snap = self.feed.snapshot(now_ns=now+2)
        self.assertTrue(snap["child_power_off"])
        self.assertIsNone(snap["target"])
        self.assertFalse(snap["usable"])
        self.assertEqual(snap["reason"], "INVALID_TARGET")
        self.assertIsNone(self.feed.snapshot(now_ns=now+200_000_003)["child_power_off"])

    def test_board_dwell_counts_receipts_including_hidden_false_and_missing_events(self):
        feed = LatestVisionTarget(max_age_ms=2000, power_timeout_ms=200)
        feed.begin_connection()
        def receive(ms, value):
            now = self.now+ms*1_000_000
            feed.accept(json.dumps(dict(valid=False, stamp_ns=None, child_power_off=value)), receipt_ns=now)
            return feed.observation(now_ns=now).power
        receive(0, False)
        for i in range(10, 81, 10):
            receive(i, True)
        # Reading the same event for another 100 ms doesn't grow the dwell.
        self.assertEqual(feed.observation(now_ns=self.now+180_000_000).power.high_ns, 70_000_000)
        receive(190, False)
        receive(200, True)
        state = receive(210, True)
        self.assertEqual((state.low_ns, state.high_ns), (self.now+190_000_000,10_000_000))
        self.assertIsNone(receive(220, 1))
        self.assertIsNone(receive(230, True).low_ns)
        receive(240, False)
        self.assertIsNotNone(receive(440, True).low_ns)
        self.assertIsNone(receive(641, True).low_ns)
        receive(651, False)
        feed.end_connection()
        self.assertIsNone(feed.observation(now_ns=self.now+652_000_000).power)
        feed.begin_connection()
        self.assertIsNone(receive(660, True).low_ns)
        receive(670, False)
        self.assertIsNone(receive(670, True))
        self.assertIsNone(receive(680, True).low_ns)

    def test_board_replay_wrong_tag_bad_payload_and_delay_break_the_latch(self):
        for bad in (payload(stamp_ns=10, child_power_off=True),
                    payload(stamp_ns=11, tag_id=1, child_power_off=True),
                    payload(stamp_ns=11, valid="false", child_power_off=True),
                    payload(stamp_ns=11, tag_xyz_mm=[], child_power_off=True),
                    '{"valid":false,"child_power_off": "true"}','{'):
            with self.subTest(bad=bad):
                self.feed.begin_connection()
                self.feed.accept(payload(stamp_ns=10,child_power_off=False),receipt_ns=self.now)
                self.feed.accept(bad,receipt_ns=self.now+1)
                self.assertIsNone(self.feed.observation(now_ns=self.now+1).power)
                self.feed.accept(payload(stamp_ns=12,child_power_off=True),receipt_ns=self.now+2)
                self.assertIsNone(self.feed.observation(now_ns=self.now+2).power.low_ns)
        feed = LatestVisionTarget(max_age_ms=2000, power_timeout_ms=100)
        feed.begin_connection()
        for i in range(4):
            now = self.now+i*50_000_000
            feed.accept(payload(stamp_ns=10+i,child_power_off=i>0),receipt_ns=now)
        obs = feed.observation(now_ns=now)
        self.assertIsNotNone(obs.sample)
        self.assertIsNone(obs.power)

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
        restart=self.now+10_000_000
        self.feed.begin_connection(clock=CaptureClock(1,restart,restart,0))
        self.feed.accept(payload(stamp_ns=1),receipt_ns=self.now+10_000_000)
        self.assertTrue(self.feed.snapshot(now_ns=self.now+10_000_000)["usable"])

    def test_invalid_frame_advances_source_high_watermark(self):
        self.feed.begin_connection(clock=CaptureClock(10,self.now,self.now,0))
        self.feed.accept(payload(stamp_ns=10),receipt_ns=self.now)
        self.assertTrue(self.feed.snapshot(now_ns=self.now)["usable"])
        self.feed.accept(payload(stamp_ns=12,valid=False),receipt_ns=self.now+2)
        self.feed.accept(payload(stamp_ns=11),receipt_ns=self.now+3)
        self.assertFalse(self.feed.snapshot(now_ns=self.now+3)["usable"])
        self.assertEqual(self.feed.snapshot(now_ns=self.now+3)["reason"],"NON_MONOTONIC_SOURCE_STAMP")

    def test_reject_non_boolean_validity_and_out_of_range_yaw(self):
        for bad in (payload(valid=1),payload(yaw_error_deg=181),payload(tag_xyz_mm=[1,2]),payload(tag_id=True)):
            self.feed.accept(bad,receipt_ns=self.now)
            self.assertFalse(self.feed.snapshot(now_ns=self.now)["usable"])


class CaptureTimeTests(unittest.TestCase):
    source = 10**16 + 1  # not exactly representable by an IEEE double
    local = 2_000_000_000
    ms = 1_000_000

    def setUp(self):
        self.feed = LatestVisionTarget()
        self.feed.begin_connection(clock=CaptureClock(self.source, self.local, self.local, 0))

    def headers(self):
        headers = Message()
        headers["Content-Type"] = "text/event-stream"
        headers["X-Vision-Capture-Clock-Ns"] = str(self.source)
        headers["X-Vision-Clock-Rate-Error-Ppm"] = "0"
        return headers

    def test_measured_backlog_and_three_independent_limits(self):
        # Reproduce the P4 interruption measured on 2026-12-22, in integer ns.
        def replay(**limits):
            feed = LatestVisionTarget(**limits)
            feed.begin_connection()
            feed.accept(payload(stamp_ns=self.source), receipt_ns=self.local)
            rx = self.local + 152_367_949
            feed.accept(payload(stamp_ns=self.source+20*self.ms), receipt_ns=rx)
            return feed.observation(now_ns=rx+70_790_853)
        original = replay()
        self.assertEqual(original.reason, "STALE_BACKLOG")
        self.assertAlmostEqual(original.rx_age_ms + original.backlog_ms, 203.158802)
        self.assertEqual(replay(max_rx_ms=450, max_gap_ms=500).reason, "STALE_BACKLOG")
        self.assertEqual(replay(max_age_ms=250, max_rx_ms=70).reason, "STALE_TARGET")
        obs = replay(max_age_ms=250, max_rx_ms=80, max_gap_ms=160)
        self.assertIsNotNone(obs.sample)
        for check in (obs.yaw_rejection, obs.position_rejection):
            self.assertEqual(check(obs.receipt_ns+80*self.ms, 250, 0), "")
            self.assertEqual(check(obs.receipt_ns+80*self.ms+1, 250, 0), "STALE_TARGET")
        self.assertEqual(obs.receipt_gap_ms, 152.367949)
        broken = replay(max_age_ms=250, max_rx_ms=80, max_gap_ms=150)
        self.assertEqual(broken.last_break_reason, "RECEIPT_GAP")
        self.assertGreater(broken.continuity, obs.continuity)

    def test_split_limits_inclusive_gap_and_combined_age(self):
        feed = LatestVisionTarget(max_age_ms=350, max_rx_ms=290, max_gap_ms=100)
        feed.begin_connection()
        feed.accept(payload(stamp_ns=1), receipt_ns=self.local)
        first = feed.observation(now_ns=self.local)
        rx = self.local+100*self.ms
        feed.accept(payload(stamp_ns=1+30*self.ms), receipt_ns=rx)
        second = feed.observation(now_ns=rx)
        self.assertEqual(second.continuity,first.continuity)
        self.assertEqual(second.rejection(rx+280*self.ms,350), "")
        self.assertEqual(second.rejection(rx+280*self.ms+1,350), "STALE_BACKLOG")
        self.assertEqual(second.rejection(rx+290*self.ms+1,350), "STALE_TARGET")
        rx += 100*self.ms+1
        feed.accept(payload(stamp_ns=1+130*self.ms), receipt_ns=rx)
        self.assertEqual(feed.observation(now_ns=rx).last_break_reason,"RECEIPT_GAP")
        feed.end_connection()
        feed.begin_connection()
        feed.accept(payload(stamp_ns=1), receipt_ns=rx+1)
        self.assertIsNone(feed.observation(now_ns=rx+1).receipt_gap_ms)

    def test_capture_clock_uses_total_limit_independently_of_local_wait(self):
        feed = LatestVisionTarget(max_age_ms=320, max_rx_ms=40, max_gap_ms=100)
        feed.begin_connection(clock=CaptureClock(self.source,self.local,self.local,0))
        rx = self.local+290*self.ms
        feed.accept(payload(stamp_ns=self.source),receipt_ns=rx)
        obs = feed.observation(now_ns=rx+30*self.ms)
        self.assertEqual(obs.reason,"")
        self.assertEqual(obs.rejection(rx+30*self.ms+1,320),"STALE_CAPTURE")
        self.assertEqual(obs.rejection(rx+40*self.ms+1,320),"STALE_TARGET")

    def test_delayed_first_and_every_subsequent_frame_never_calibrate_away_delay(self):
        for i in range(20):
            captured = i * 10 * self.ms
            receipt = self.local + captured + 300 * self.ms
            self.feed.accept(payload(frame_id=i, stamp_ns=self.source+captured), receipt_ns=receipt)
            obs = self.feed.observation(now_ns=receipt+self.ms)
            self.assertEqual((obs.age_ms, obs.rx_age_ms), (301, 1))
            self.assertEqual(obs.reason, "STALE_CAPTURE")
            self.assertIsNone(obs.sample)
            self.assertEqual(obs.raw_sample.frame_id, i)

    def test_end_to_end_budget_is_inclusive_and_checked_again_at_use(self):
        receipt = self.local + 175 * self.ms
        self.feed.accept(payload(stamp_ns=self.source), receipt_ns=receipt)
        obs = self.feed.observation(now_ns=receipt)
        boundary = self.local + 200 * self.ms
        self.assertEqual(obs.rejection(boundary, 200), "")
        self.assertEqual(obs.rejection(boundary+1, 200), "STALE_CAPTURE")
        self.assertEqual(obs.rejection(boundary+1, 500), "STALE_CAPTURE")
        self.assertEqual(obs.rejection(receipt, 170), "STALE_CAPTURE")
        self.assertEqual(obs.rejection(receipt-1, 200), "INVALID_RECEIPT_TIME")
        self.assertTrue(self.feed.snapshot(now_ns=boundary)["usable"])
        late = self.feed.snapshot(now_ns=boundary+1)
        self.assertFalse(late["usable"])
        self.assertIsNone(late["target"])
        self.assertEqual(late["reason"], "STALE_CAPTURE")
        self.assertEqual(late["age_ms"], 200.000001)
        self.assertEqual(obs.rejection(receipt+200*self.ms+1, 200), "STALE_TARGET")

    def test_gate_uses_earliest_possible_capture_and_unrounded_nanoseconds(self):
        # The source clock may be either ahead of or behind the consumer clock.
        for src, local in ((self.source, self.local), (self.local, self.source)):
            clock = CaptureClock(src, local, local + 20*self.ms, 100)
            delta = 1_000_000_001
            receipt = local + delta + 200*self.ms
            t = clock.frame(src + delta, receipt, {})
            self.assertEqual(t.earliest_ns, local+delta-100_001)
            self.assertEqual(t.latest_ns, local+delta+20*self.ms+100_001)
            # The midpoint looks current, but the oldest plausible image fails.
            self.assertEqual(timing_issue(t, receipt, receipt, 200), "STALE_CAPTURE")
            self.assertEqual(timing_issue(t, receipt, receipt, 201, not_before_ns=t.earliest_ns), "")
            self.assertEqual(timing_issue(t, receipt, receipt, 201, not_before_ns=t.earliest_ns+1),
                             "CAPTURE_BEFORE_GATE")

    def test_original_protocol_uses_receipt_time_and_never_invents_capture_time(self):
        self.feed.end_connection()
        self.feed.begin_connection()
        self.feed.accept(payload(stamp_ns=self.source, capture_local_ns=self.local,
                                 sent_ns=self.source, processing_ns=0, age_ms=0), receipt_ns=self.local)
        raw = self.feed.snapshot(now_ns=self.local)
        self.assertTrue(raw["usable"])
        self.assertEqual(raw["target"]["tag_id"], 0)
        self.assertEqual(raw["timing_mode"], "RECEIPT")
        self.assertFalse(raw["control_enabled"])
        self.assertEqual((raw["age_ms"], raw["rx_age_ms"]), (None, 0.))
        edge = self.local+200*self.ms
        obs = self.feed.observation(now_ns=edge)
        self.assertEqual(obs.yaw_rejection(edge, 200, 0, not_before_ns=self.local), "")
        self.assertEqual(obs.yaw_rejection(edge, 200, 1), "WRONG_TAG")
        self.assertEqual(obs.rejection(edge, 200, not_before_ns=self.local+1), "RECEIPT_BEFORE_GATE")
        self.assertEqual(obs.rejection(edge+1, 500), "STALE_TARGET")
        self.assertEqual(self.feed.observation(now_ns=edge+1).reason, "STALE_TARGET")
        self.feed.end_connection()
        self.assertIsNone(self.feed.snapshot(now_ns=edge+1)["target"])

    def test_original_protocol_tracks_extra_delay_not_absolute_camera_age(self):
        self.feed.begin_connection()
        # The initial constant delay is unknowable with independent clocks.
        for i in range(3):
            r = self.local + (300 + 10*i)*self.ms
            self.feed.accept(payload(stamp_ns=self.source+10*i*self.ms), receipt_ns=r)
            obs = self.feed.observation(now_ns=r)
            self.assertEqual((obs.reason, obs.backlog_ms, obs.age_ms), ("", 0, None))
        # Two small increases can build up without a single >200 ms gap.
        for i in (1, 2):
            receipt = r+100*i*self.ms
            self.feed.accept(payload(stamp_ns=self.source+(20+10*i)*self.ms), receipt_ns=receipt)
        edge = receipt+20*self.ms
        obs = self.feed.observation(now_ns=edge)
        self.assertEqual((obs.backlog_ms, obs.rx_age_ms, obs.age_ms), (180, 20, None))
        self.assertEqual(obs.rejection(edge, 200), "")
        self.assertEqual(obs.rejection(edge+1, 200), "STALE_BACKLOG")
        self.assertEqual(obs.rejection(edge, 200, not_before_ns=r+21*self.ms), "BACKLOG_BEFORE_GATE")
        self.feed.accept(payload(stamp_ns=self.source+50*self.ms), receipt_ns=receipt+50*self.ms)
        self.assertEqual(self.feed.observation(now_ns=receipt+50*self.ms).reason, "STALE_BACKLOG")
        self.feed.end_connection()
        self.feed.begin_connection()
        self.feed.accept(payload(stamp_ns=1), receipt_ns=receipt+51*self.ms)
        restarted = self.feed.observation(now_ns=receipt+51*self.ms)
        self.assertEqual((restarted.reason, restarted.backlog_ms), ("", 0.))
        self.assertNotEqual(restarted.continuity, obs.continuity)

    def test_malformed_ambiguous_or_cached_clock_headers_fail_closed(self):
        self.assertIsNone(CaptureClock.from_headers({}, 1, 2))
        self.assertRaises(ValueError, CaptureClock.from_headers, {"Age": "0"}, 1, 2)
        for value in ("-1", "1.5", "٠", "NaN", "0,1", " 1", "1000000", str(2**64), ""):
            headers = self.headers()
            headers.replace_header("X-Vision-Clock-Rate-Error-Ppm", value)
            self.assertRaises(ValueError, CaptureClock.from_headers, headers, 1, 2)
        for name in ("X-Vision-Capture-Clock-Ns", "X-Vision-Clock-Rate-Error-Ppm"):
            headers = self.headers()
            headers[name] = "50"
            self.assertRaises(ValueError, CaptureClock.from_headers, headers, 1, 2)
            del headers[name]
            self.assertRaises(ValueError, CaptureClock.from_headers, headers, 1, 2)
        headers = self.headers()
        self.assertRaises(ValueError, CaptureClock.from_headers, headers, 3, 2)
        headers["Age"] = "1"
        self.assertRaises(ValueError, CaptureClock.from_headers, headers, 1, 2)

    def test_pre_session_future_and_impossible_source_intervals(self):
        for fields in (dict(stamp_ns=self.source-1), dict(stamp_ns=self.source+11),
                       dict(sent_ns=self.source-1), dict(sent_ns=self.source+11),
                       dict(sent_ns=self.source+4, processing_ns=5),
                       dict(processing_ns=11), dict(processing_ns=True), dict(sent_ns=1.0)):
            with self.subTest(fields=fields):
                self.feed.begin_connection(clock=CaptureClock(self.source, self.local, self.local, 0))
                self.feed.accept(payload(**({"stamp_ns": self.source} | fields)), receipt_ns=self.local+10)
                obs = self.feed.observation(now_ns=self.local+10)
                self.assertEqual(obs.reason, "INVALID_FRAME_TIMING")
                self.assertIsNone(obs.sample)
        self.assertEqual(timing_issue(FrameTiming.simulated(11), 10, 12, 200), "INVALID_FRAME_TIMING")

    def test_real_reader_does_not_downgrade_invalid_clock_or_cached_response(self):
        for name, value in (("Age", "0"), ("X-Vision-Capture-Clock-Ns", "10"),
                            ("X-Vision-Clock-Rate-Error-Ppm", "1")):
            with self.subTest(name=name):
                headers = Message()
                headers["Content-Type"] = "text/event-stream"
                headers[name] = value
                stream = io.BytesIO(("event: target\ndata: "+payload()+"\n\n").encode())
                stream.headers = headers
                receiver = ReadOnlyVisionReceiver(self.feed)
                with patch("vision.read_only_receiver.build_opener") as build, \
                        patch.object(receiver.stop_event, "wait", side_effect=lambda _: receiver.stop_event.set()), \
                        patch.object(self.feed, "accept") as accept:
                    build.return_value.open.return_value = stream
                    receiver._run()
                    accept.assert_not_called()
                self.assertEqual(self.feed.observation().reason, "DISCONNECTED")

    def test_real_reader_frames_in_memory_and_brackets_each_new_response(self):
        seen = []
        receiver = ReadOnlyVisionReceiver(self.feed)
        original = self.feed.accept
        def record(event):
            receipt = self.local + 310*self.ms
            original(event, receipt_ns=receipt)
            seen.append(self.feed.observation(now_ns=receipt))
        for headers in (self.headers(), Message()):
            if not headers.get("Content-Type"):
                headers["Content-Type"] = "text/event-stream"
            body = b": test\n" + b"".join(
                ("event: target\r\ndata: " + payload(stamp_ns=self.source+i*self.ms)
                 + "\r\n\r\n").encode() for i in (10, 300))
            stream = io.BytesIO(body)
            stream.headers = headers
            receiver.stop_event.clear()
            with patch("vision.read_only_receiver.build_opener") as build, \
                    patch("vision.read_only_receiver.time") as clock, \
                    patch.object(receiver.stop_event, "wait", side_effect=lambda _: receiver.stop_event.set()), \
                    patch.object(self.feed, "accept", side_effect=record):
                build.return_value.open.return_value = stream
                clock.monotonic_ns.side_effect = [self.local, self.local+5*self.ms]
                receiver._run()
                self.assertEqual(build.return_value.open.call_count, 1)
        self.assertEqual([o.reason for o in seen], ["STALE_CAPTURE", "", "", ""])
        self.assertEqual([o.timing_mode for o in seen], ["CAPTURE", "CAPTURE", "RECEIPT", "RECEIPT"])
        self.assertEqual((seen[1].age_ms, seen[1].rx_age_ms), (10, 0))
        self.assertEqual(seen[1].timing.latest_ns, self.local+305*self.ms)
        self.assertFalse(self.feed.observation(now_ns=self.local+311*self.ms).connected)


if __name__=="__main__":
    unittest.main()
