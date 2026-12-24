"""Exercise the web operator and real controller with a clock, no transport."""
import csv
from copy import deepcopy
from dataclasses import replace
from functools import partial
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from communication.mavlink_client import MAVLinkClient, ReceivedMessage
from state.vehicle_state import DataTimestamp, EulerAngles, Vector3
from scripts.relative_flight_log import RelativeFlightLog
from vision.target_stream import LatestVisionTarget
from web import flight_session as live
from web.flight_handover import HandoverRegistry
from web.flight_tuning import flight_defaults, point_rules
from web.workbench_plans import PlanLibrary
from web.workbench_profile import default_profile
from tests.workbench_fixtures import legacy_profile

runner = live.runner


class FlightSessionTests(unittest.TestCase):
    def setUp(self):
        self.profile = default_profile(visual_docking=True)
        self.folder = TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.now = 1_000_000_000
        self.poll_ns = 50_000_000
        self.events = []
        self.sent = []
        self.unload_tx = []
        self.collective = .4
        self.unload_fail = False
        self.abort_at = None
        self.bad_leader = False
        self.leader_mode = "ground"
        self.offboard_mode = "manual"
        self.unload_mode = "manual"
        self.power_event = None
        self.requests = []
        self.request_ok = True
        self.ack = None
        self.follower_delay_ns = 0
        self.early = False
        self.no_switch = False
        self.wait_before_switch_s = 0
        self.wait_start_ns = None
        self.wait_samples = []
        self.hover_start_ns = None
        self.disturb_wait = False
        self.stale_switch = False
        self.hover_speed = 0.
        self.switch_speed = None
        self.no_tag = False
        self.sse_off = False
        self.lost = False
        self.low = False
        self.nav_ticks = 0
        self.on_snapshot = None
        self.telemetry = None
        self.camera_event = None
        self.exit_during_recovery = True
        self.drop_tag = True
        self.tag_error = 8
        self.tracking_fault = False

    def test_reject_invalid_profile_before_any_connection(self):
        for edit in (lambda p: p.update(startup="invalid"),
                     lambda p: p["ground"].update(ground_ip="127.0.0.1"),
                     lambda p: p["aircraft"]["body_4"].update(translation_m=[1, 0, 0]),
                     lambda p: p.update(vision={"enabled": True}),
                     lambda p: p["aircraft"][p["leader"]].update(camera={}),
                     lambda p: p["points"][-1].update(yaw="hold"),
                     lambda p: p["aircraft"]["body_4"].update(tag=dict(tag_id=42))):
            profile = default_profile(visual_docking=True)
            edit(profile)
            with self.assertRaises(ValueError):
                live.saved_route(profile)

    def _request_mode(self):
        self.assertEqual(self.offboard_mode, "auto")
        self.assertTrue(self.run_.authorized)
        self.assertFalse(self.requests)
        self.assertGreaterEqual(len(self.sent), 30)
        self.assertGreaterEqual(self.now-self.sent[0][0], 1_500_000_000)
        self.requests.append(self.now)
        return self.request_ok

    def _sender(self, x, y, z, *, yaw):
        self.assertTrue(self.run_.release.is_set())
        self.assertIn("HOVER_CHECK", self.events)
        self.sent.append((self.now, Vector3(x, -y, -z), -yaw))
        return True

    def _poll(self, **unused):
        self.now += self.poll_ns
        self.assertLess(self.now, 85_000_000_000)
        snap = self.run_.snapshot()
        phase = snap["phase"]
        self.events.append(phase)
        if self.on_snapshot:
            self.on_snapshot(snap)
        if phase == "HOVER_CHECK" and self.hover_start_ns is None:
            self.hover_start_ns = self.now
        if phase == "WAIT_OFFBOARD" and self.wait_start_ns is None:
            self.wait_start_ns = snap["stamp"]
        if phase in ("WAIT_OFFBOARD", "HOVER_RECHECK") and self.wait_start_ns is not None:
            self.wait_samples.append((phase, snap["remaining_s"]))
        if phase == self.abort_at:
            self.run_.cancel()
        if phase == "GROUND_REVIEW" and not self.run_.cancelled() and not self.run_.authorized:
            self.assertFalse(self.sent)
            if self.sse_off:
                self.assertFalse(snap["can_start"])
                with self.assertRaises(ValueError):
                    self.run_.confirm(dict.fromkeys(live.CONFIRMATIONS, True), snap["review"])
                self.run_.abort.set()
                return ()
            self.assertTrue(snap["can_start"])
            checks = dict.fromkeys(live.CONFIRMATIONS, True)
            if self.run_.unload.enabled:
                with self.assertRaises(ValueError):
                    self.run_.confirm(checks, snap["review"])
                checks["unload"] = True
            if self.leader_mode == "airborne_position":
                with self.assertRaises(ValueError):
                    self.run_.confirm(checks, snap["review"])
                self.assertFalse(self.run_.authorized)
                checks["airborne_position"] = True
            if self.offboard_mode == "auto":
                with self.assertRaises(ValueError):
                    self.run_.confirm(checks, snap["review"])
                self.assertFalse(self.run_.authorized)
                checks["auto_offboard"] = True
            if self.leader_mode == "airborne_position" and self.run_.unload.enabled:
                for bad in (checks, dict(checks, airborne_unload=False), dict(checks, airborne_unload=1)):
                    with self.assertRaisesRegex(ValueError, "单独授权"):
                        self.run_.confirm(bad, snap["review"])
                    self.assertFalse(self.run_.authorized)
                checks["airborne_unload"] = True
            if self.unload_mode == "auto":
                for bad in (checks, dict(checks, auto_unload=False), dict(checks, auto_unload=1)):
                    with self.assertRaisesRegex(ValueError,"板卡自动卸力"):
                        self.run_.confirm(bad, snap["review"])
                    self.assertFalse(self.run_.authorized)
                checks["auto_unload"] = True
            self.run_.confirm(checks, snap["review"])
        if ((phase == "WAIT_OFFBOARD" and not self.no_switch
             and (self.offboard_mode == "manual" or self.requests)
             and self.now-self.wait_start_ns >= self.wait_before_switch_s*1e9)
                or (self.early and phase == "PRESTREAM")):
            self.switched = True
        if ((phase == "TAKEOVER_HOLD" and self.events.count(phase) >= 5)
                or (phase == "WAIT_VISUAL_RECOVERY" and self.exit_during_recovery and self.events.count(phase) >= 5)):
            self.switched = False
        if phase == "NAVIGATING":
            self.nav_ticks += 1
        tag = not self.no_tag and (phase in ("WAIT_VISUAL_TARGET", "VISUAL_YAW", "VISUAL_COMBINED", "VISUAL_POSITION", "WAIT_VISUAL_RECOVERY", "TAKEOVER_HOLD"))
        if self.drop_tag and phase in ("VISUAL_YAW", "VISUAL_COMBINED", "VISUAL_POSITION") and self.events.count(phase) == 6:
            tag = False
            self.lost = True
        event = dict(valid=tag, frame_id=len(self.events), stamp_ns=self.now, tag_id=0,
                     tag_xyz_mm=[0, 0, 300], arm_yaw_deg=0, aircraft_yaw_deg=self.tag_error,
                     yaw_error_deg=self.tag_error, yaw_ok=False)
        if self.camera_event and tag:
            self.camera_event(event, snap)
        if self.power_event:
            self.power_event(event, snap)
        self.feed.accept(json.dumps(event), receipt_ns=self.now-1)
        if self.sse_off:
            self.feed.end_connection()
        stamp = DataTimestamp(self.now, time_boot_ms=self.now//1_000_000)
        for name in self.fleet.vehicle_names:
            s = self.world.get_state(name)
            leader = name == self.profile["leader"]
            flying = self.hover_start_ns is not None and (
                self.leader_mode=="airborne_position" if leader else
                self.now-self.hover_start_ns >= self.follower_delay_ns)
            armed = flying or (leader and self.bad_leader and self.nav_ticks >= 4)
            offboard = flying and not leader and self.switched
            pos, yaw = Vector3(0, 0, 0), 0.
            if flying and leader:
                pos = Vector3(0, 0, .8)
            if flying and not leader:
                pos, yaw = Vector3(-1, 0, .7), .1
                if self.sent and offboard:
                    _, pos, yaw = self.sent[-1]
                    if self.tracking_fault and phase == "VISUAL_YAW" and self.events.count(phase) == 3:
                        pos = replace(pos, x=pos.x+.201)
                    if self.low and snap["active"] == len(self.profile["points"])-1:
                        pos = replace(pos, z=pos.z-.082)
                        if self.nav_ticks > 700:
                            self.switched = offboard = False
            if leader and (phase == "TAKEOVER_HOLD" or (phase == "WAIT_VISUAL_RECOVERY" and self.exit_during_recovery)):
                pos = Vector3(.25, 0, .1)
            s.flight = replace(s.flight, armed=armed, base_mode=1, custom_mode=(6 if offboard else 3)<<16,
                               landed_state=2 if flying else 1, heartbeat_timestamp=stamp, landed_timestamp=stamp)
            moving = (not leader and self.disturb_wait and self.wait_start_ns is not None
                      and self.now-self.wait_start_ns == 10_000_000_000)
            frozen = not leader and self.stale_switch and phase in ("WAIT_OFFBOARD", "HOVER_RECHECK")
            pos_stamp = DataTimestamp(self.wait_start_ns) if frozen else stamp
            speed = self.hover_speed if flying and not offboard else 0.
            if offboard and phase == "WAIT_OFFBOARD" and self.switch_speed is not None:
                speed = self.switch_speed
            s.local = replace(s.local, position=Vector3(pos.x, -pos.y, -pos.z),
                              velocity=Vector3(.151 if moving else speed, 0, 0), timestamp=pos_stamp)
            s.attitude = replace(s.attitude, euler=EulerAngles(0, 0, -yaw), euler_timestamp=stamp)
            s.reset = replace(s.reset, timestamp=stamp, odometry_reset_counter=0)
            s.estimator = replace(s.estimator, timestamp=stamp, horizontal_position_valid=True,
                vertical_position_valid=True, horizontal_velocity_valid=True, vertical_velocity_valid=True,
                attitude_valid=True, heading_valid=True)
            if self.telemetry:
                self.telemetry(s, phase)
            if self.world.is_active(name):
                self.world._update_world_position(name, self.now)
        if self.ack is not None and self.requests and self.now-self.requests[0] == 50_000_000:
            msg = live.mav.MAVLink_command_ack_message(live.mav.MAV_CMD_DO_SET_MODE, self.ack)
            return (ReceivedMessage(self.profile["follower"], self.now, msg),)
        if self.run_.unload.enabled and self.collective is not None:
            client = self.fleet.get_client(self.profile["follower"])
            msg = live.mav.MAVLink_attitude_target_message(
                self.now//1_000_000, 0, [1,0,0,0], 0, 0, 0, self.collective)
            msg._header.srcSystem = client.target_system_id
            msg._header.srcComponent = client.target_component_id
            return (ReceivedMessage(client.name, self.now, msg),)
        return ()

    def _unload_sender(self, value):
        self.unload_tx.append((self.now, value))
        return not self.unload_fail

    def simulate(self, records=None):
        self.switched = False
        self.run_ = live.FlightRun(live.saved_route(self.profile, records), {}, "test",
                                   self.profile["points"], Path(self.folder.name),
                                   hover=self.profile.get("flight_hover"), xyz=self.profile.get("flight_xyz"),
                                   tuning=self.profile.get("flight_tuning"),
                                   unload=self.profile.get("flight_unload"),
                                   unload_mode=self.unload_mode,
                                   leader_mode=self.leader_mode, offboard_mode=self.offboard_mode)
        self.fleet, self.world = self.run_.plan.managers(runner)
        self.assertEqual(set(self.fleet.vehicle_names), {self.profile["leader"], self.profile["follower"]})
        self.fleet.open = Mock()
        self.fleet.close = Mock()
        self.fleet.poll = self._poll
        for name in self.fleet.vehicle_names:
            client = self.fleet.get_client(name)
            client.set_message_interval = Mock(return_value=True)
            client.send_unload_target = Mock(side_effect=self._unload_sender if name==self.profile["follower"]
                                             else AssertionError("leader unload target"))
            client.request_px4_offboard = Mock(side_effect=self._request_mode if name==self.profile["follower"]
                                              else AssertionError("leader mode request"))
            client.send_local_position_target = Mock(side_effect=self._sender if name==self.profile["follower"] else
                                                      AssertionError("leader setpoint"))
        def feed(**options):
            self.feed = LatestVisionTarget(**options)
            self.feed.begin_connection()
            return self.feed
        clock = SimpleNamespace(monotonic_ns=lambda: self.now, monotonic=lambda: self.now/1e9)
        # The virtual 20 Hz clock can enqueue the entire 85 s test in a burst.
        # Keep every row for assertions without changing the live writer's capacity.
        test_log = partial(RelativeFlightLog, capacity=85*20)
        with patch.object(runner, "time", clock), patch.object(live, "time", clock), \
             patch("scripts.relative_flight_log.RelativeFlightLog", test_log), \
             patch("vision.target_stream.time", clock), \
             patch.object(runner, "FleetManager", return_value=self.fleet), \
             patch.object(runner, "WorldStateManager", return_value=self.world), \
             patch("vision.target_stream.LatestVisionTarget", side_effect=feed), \
             patch("vision.read_only_receiver.ReadOnlyVisionReceiver") as receiver:
            try:
                result = self.run_.execute()
            finally:
                receiver.assert_called_once_with(self.feed, timeout_s=self.run_.settings.sse_timeout_s,
                                                 reconnect_s=self.run_.settings.sse_reconnect_s)
                receiver.return_value.stop.assert_called_once()
                self.fleet.close.assert_called_once()
                self.fleet.get_client(self.profile["leader"]).send_local_position_target.assert_not_called()
                self.fleet.get_client(self.profile["leader"]).send_unload_target.assert_not_called()
                self.fleet.get_client(self.profile["leader"]).request_px4_offboard.assert_not_called()
                if self.offboard_mode == "manual":
                    self.fleet.get_client(self.profile["follower"]).request_px4_offboard.assert_not_called()
        with self.run_.log.open() as f:
            self.rows = list(csv.DictReader(f))
        self.assertEqual(len(self.rows), len(self.sent)+len(self.unload_tx))
        return result

    def enable_unload(self, **changes):
        self.profile["flight_unload"] = dict(flight_defaults()["unload"], **{"enabled": True, **changes})

    def test_web_target_is_fixed_not_a_route_or_editable_visual_setting(self):
        plan = live.saved_route(self.profile)
        self.assertFalse(hasattr(plan, "tag_id"))
        self.assertEqual(live.FlightSettings().tag_id, 0)
        with self.assertRaises(TypeError):
            live.FlightSettings(tag_id=12)
        with self.assertRaises(ValueError):
            replace(live.SETTINGS, tag_id=12)
        for value in (0, 12):
            with self.subTest(value=value), self.assertRaises(ValueError):
                live.FlightRun(plan, {}, "旧设置", self.profile["points"], Path(self.folder.name),
                               xyz=dict(live.xyz_defaults(), tag_id=value))

    def test_only_tag_zero_activates_and_wrong_tag_still_triggers_takeover(self):
        self.drop_tag = False
        def camera(event, snap):
            if (snap["phase"] == "VISUAL_YAW" or
                    self.events.count("WAIT_VISUAL_TARGET") <= 8):
                event["tag_id"] = 12
        self.camera_event = camera
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertGreater(self.events.count("WAIT_VISUAL_TARGET"), 8)
        self.assertIn("VISUAL_YAW", self.events)
        self.assertIn("TAKEOVER_HOLD", self.events)
        self.assertEqual(self.rows[-1]["takeover_detail"], "WRONG_TAG")
        self.assertEqual(self.archive_record()["plan"]["settings"]["tag_id"], 0)
        self.assertNotIn("tag_id", self.run_.summary["xyz"])

    def test_combined_control_rejects_nonzero_marker_after_activation(self):
        self.board_config()
        self.drop_tag = False
        def camera(event, snap):
            if snap["phase"] == "VISUAL_COMBINED":
                event["tag_id"] = 12
        self.camera_event = camera
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_COMBINED", self.events)
        self.assertIn("TAKEOVER_HOLD", self.events)
        self.assertEqual(self.rows[-1]["takeover_detail"], "WRONG_TAG")
        self.assertEqual(self.run_.settings.tag_id, 0)

    def test_legacy_tuning_preserves_values_and_rejects_partial_navigation(self):
        from web.flight_tuning import LEGACY_TUNING_KEYS
        defaults = flight_defaults()["tuning"]
        legacy = {k:defaults[k] for k in LEGACY_TUNING_KEYS}
        self.assertEqual(len(legacy), 22)
        legacy.update(vision_age_ms=445, position_age_ms=4001)
        self.profile["flight_tuning"] = legacy
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(), "MODE_EXIT")
        locked = self.archive_record()["plan"]["settings"]
        self.assertEqual({k:locked[k] for k in defaults}, dict(defaults, **legacy))
        self.assertEqual(self.profile["flight_tuning"], legacy)
        with self.assertRaises(ValueError):
            live.flight_tuning(dict(legacy, setpoint_hz=10))

    def test_prior_navigation_plan_gets_only_new_final_yaw_defaults(self):
        from web.flight_tuning import FINAL_YAW_KEYS
        full = dict(flight_defaults()["tuning"], yaw_age_ms=2000, position_age_ms=1800, speed=.28)
        old = {k:v for k,v in full.items() if k not in FINAL_YAW_KEYS}
        self.profile["flight_tuning"] = old
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(), "MODE_EXIT")
        locked = self.archive_record()["plan"]["settings"]
        self.assertEqual({k:locked[k] for k in full}, full)
        self.assertEqual((locked["final_yaw_max_age_ms"], locked["final_yaw_max_gap_ms"]), (100, 100))
        self.assertTrue(FINAL_YAW_KEYS.isdisjoint(old))
        for k in FINAL_YAW_KEYS:
            for bad in (.99, 1e306):
                with self.subTest(key=k, value=bad), self.assertRaises(ValueError):
                    live.flight_tuning(dict(full, **{k:bad}))

    def test_reject_inconsistent_clock_and_stage_thresholds_before_connect(self):
        base = flight_defaults()["tuning"]
        for change in (dict(setpoint_hz=2), dict(setpoint_hz=2e9), dict(setpoint_hz=5),
                       dict(send_gap_ms=50), dict(prestream_count=3.5), dict(prestream_duration_s=1),
                       dict(prestream_timeout_s=1.5), dict(prestream_count=101),
                       dict(setpoint_hz=10,integration_gap_ms=99), dict(setpoint_hz=4,send_gap_ms=300,prestream_count=8),
                       dict(hover_timeout_s=1.5), dict(reset_yaw_deg=0), dict(entry_yaw_deg=-1),
                       dict(reset_position_m=1e-9), dict(ground_review_ms=1e-7)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                live.saved_route(dict(self.profile, flight_tuning=dict(base, **change)))
        self.enable_unload(duration_s=.15)
        self.profile["flight_tuning"] = dict(base, setpoint_hz=10)
        with self.assertRaisesRegex(ValueError, "两个发送周期"):
            live.saved_route(self.profile)
        self.enable_unload(duration_s=.2)
        live.saved_route(self.profile)

    def test_custom_limits_above_old_caps_reach_authorization_and_final_gate(self):
        d = flight_defaults()
        self.now = 5_000_000_000
        settings = dict(d["tuning"], final_yaw_max_age_ms=1200.5, final_yaw_max_gap_ms=1600,
                        yaw_age_ms=2000, gain_per_s=1.4, max_yaw_rate_deg_s=8, max_offset_deg=240,
                        yaw_no_progress_s=60, xyz_max_rate_mm_s=65, integration_gap_ms=430,
                        tracking_limit_m=.32, takeover_timeout_s=25, reset_yaw_deg=230,
                        entry_yaw_deg=240, yaw_rate=200, send_gap_ms=650)
        self.profile["flight_tuning"] = settings
        self.profile["flight_hover"] = dict(d["hover"], hover_max_age_ms=1200,
                                            hover_max_gap_ms=1500, handover_max_age_ms=1700,
                                            hover_yaw_max_age_ms=1200, handover_yaw_max_age_ms=1700)
        for i, p in enumerate(self.profile["points"]):
            p["arrival"] = dict(d["final" if i==3 else "intermediate"], max_gap_ms=2300,
                                max_age_ms=2100, yaw_tolerance_deg=200 if i==3 else 5)
        def delayed(state, phase):
            if state.name == self.profile["follower"]:
                state.attitude = replace(state.attitude, euler_timestamp=DataTimestamp(self.now-1_100_000_000))
        self.telemetry = delayed
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_YAW", self.events)
        active = next(r for r in self.rows if r["vision_phase"]=="VISUAL_YAW")
        self.assertEqual(float(active["follower_yaw_age_ms"]), 1100)
        self.assertEqual(float(active["final_yaw_max_age_ms"]), 1200.5)
        self.assertEqual(float(active["final_yaw_max_gap_ms"]), 1600)
        plan = self.archive_record()["plan"]
        self.assertEqual({k:plan["settings"][k] for k in settings}, settings)
        self.assertEqual(plan["arrivals"], [p["arrival"] for p in self.profile["points"]])
        self.assertAlmostEqual(self.run_.settings.period_ns, 50_000_000)

    def test_high_frequency_uses_requested_period_and_still_trips_on_late_send(self):
        self.poll_ns = 8_000_000
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], setpoint_hz=125, send_gap_ms=24)
        def change(s):
            if s["phase"] == "NAVIGATING":
                self.poll_ns = 32_000_000
        self.on_snapshot = change
        with self.assertRaisesRegex(RuntimeError, "SETPOINT_STREAM_LOST"):
            self.simulate()
        self.assertGreater(len(self.sent), 180)
        self.assertEqual({b[0]-a[0] for a,b in zip(self.sent,self.sent[1:])},{8_000_000})

    def test_directions_wrap_while_angle_thresholds_keep_the_input(self):
        self.board_config(yaw_target_deg=721.5, camera_rpy_deg=[360,450,-720])
        self.profile["points"][-1]["yaw"] = 270
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], deadband_deg=190,
                                               max_offset_deg=350, heartbeat_timeout_ms=1e15)
        saved = live.validate_profile(self.profile)
        self.assertEqual(saved["points"][-1]["yaw"], -90)
        self.assertEqual(self.profile["points"][-1]["yaw"], 270)
        self.assertEqual(saved["flight_xyz"]["yaw_target_deg"], 1.5)
        self.assertEqual(saved["flight_xyz"]["camera_rpy_deg"], [0,90,0])
        self.assertEqual(saved["flight_tuning"], self.profile["flight_tuning"])
        self.assertEqual(live.saved_route(saved), live.saved_route(self.profile))

    def test_custom_control_clock_and_slew_keep_original_telemetry(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], setpoint_hz=10,
            prestream_duration_s=1.2, prestream_count=18, prestream_timeout_s=2.2,
            speed=.4, yaw_rate=25, entry_xy_m=.073, entry_z_m=.044, entry_yaw_deg=6)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_YAW", self.events)
        self.assertEqual(self.run_.settings.tolerance, (.073,.044,6))
        self.assertGreaterEqual(self.wait_start_ns-self.sent[0][0], 1_700_000_000)
        self.assertLess(self.wait_start_ns-self.sent[0][0], 2_200_000_000)
        pairs = list(zip(self.sent,self.sent[1:]))
        self.assertEqual({b[0]-a[0] for a,b in pairs},{100_000_000})
        self.assertAlmostEqual(max(math.dist(a[1].as_tuple(), b[1].as_tuple()) for a,b in pairs), .04)
        self.assertAlmostEqual(max(abs(math.degrees(math.remainder(b[2]-a[2], 2*math.pi)))
                                   for a,b in pairs), 2.5)
        for name in self.fleet.vehicle_names:
            calls = self.fleet.get_client(name).set_message_interval.call_args_list
            self.assertEqual([c.args for c in calls], [(live.mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,5),
                (live.mav.MAVLINK_MSG_ID_ODOMETRY,20), (live.mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,5)])

    def test_fast_stream_and_tighter_gap_fail_before_another_send(self):
        self.poll_ns = 25_000_000
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], setpoint_hz=40, send_gap_ms=40)
        def change(s):
            if s["phase"] == "NAVIGATING":
                self.poll_ns = 50_000_000
        self.on_snapshot = change
        # Once in Offboard the FSM rechecks stream validity before any new TX.
        with self.assertRaisesRegex(RuntimeError, "SETPOINT_STREAM_LOST"):
            self.simulate()
        self.assertGreater(len(self.sent), 60)
        self.assertEqual({b[0]-a[0] for a,b in zip(self.sent,self.sent[1:])},{25_000_000})

    def test_custom_auto_confirmation_has_its_own_deadline(self):
        self.offboard_mode, self.no_switch = "auto", True
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], auto_confirm_s=4.5)
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_TIMEOUT"):
            self.simulate()
        self.assertEqual(len(self.requests), 1)
        self.assertEqual(self.now-self.requests[0], 4_500_000_000)

    def test_ground_preparation_timeout_uses_saved_limit_without_authorizing(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], prepare_timeout_s=.35)
        def missing(s,phase):
            s.flight = replace(s.flight,heartbeat_timestamp=DataTimestamp())
        self.telemetry = missing
        start = self.now
        with self.assertRaisesRegex(RuntimeError,"Pair preparation timeout"):
            self.simulate()
        self.assertEqual(self.now-start,350_000_000)
        self.assertFalse(self.sent)
        self.assertFalse(self.run_.authorized)

    def test_independent_web_operation_deadlines(self):
        self.now = 3_000_000_000
        self.enable_unload()
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], ground_review_ms=250,
                                             trim_review_ms=400, unload_review_ms=1500)
        self.run_ = live.FlightRun(live.saved_route(self.profile), {}, "test", self.profile["points"],
                                   Path(self.folder.name), tuning=self.profile["flight_tuning"],
                                   unload=self.profile["flight_unload"])
        run = self.run_
        with patch.object(live.time, "monotonic_ns", return_value=self.now):
            run.latest = dict(phase="GROUND_REVIEW", stamp=self.now, active=-1, can_start=True)
            checks = dict.fromkeys(run.required_confirmations,True)
            with self.assertRaisesRegex(ValueError,"启动确认已失效"):
                run.confirm(checks,str(self.now-250_000_001))
            run.confirm(checks,str(self.now-250_000_000))
            run.latest = dict(phase="WAIT_VISUAL_TARGET",stamp=self.now,
                              active=len(self.profile["points"])-1,unload_review="review")
            run._unload_review = "review"
            snap = run.snapshot()
            with self.assertRaisesRegex(ValueError,"微调已过期"):
                self.trim(snap,"x",.001,stamp=self.now-400_000_000)
            body = self._capture_body(snap)
            with self.assertRaisesRegex(ValueError,"夹持确认已失效"):
                run.request_unload(dict(body,stamp=self.now-1_500_000_000))
            run.request_unload(dict(body,stamp=self.now-1_499_999_999))
            self.assertTrue(run.snapshot()["capture"]["pending"])

    def test_tighter_hover_window_prevents_prestream(self):
        self.hover_speed = .3
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], hover_timeout_s=2)
        with self.assertRaisesRegex(RuntimeError,"Follower hover timeout"):
            self.simulate()
        self.assertFalse(self.sent)
        self.assertLessEqual(self.now-self.hover_start_ns, 2_000_000_000)

    def test_longer_heartbeat_estimator_odometry_and_land_age_apply_during_prepare_and_navigation(self):
        self.now = 10_000_000_000
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], heartbeat_timeout_ms=4000,
            estimator_timeout_ms=4100, landed_timeout_ms=4200, reset_timeout_ms=4300)
        def age(s,phase):
            if phase in ("CONNECTING","GROUND_REVIEW","NAVIGATING"):
                s.flight = replace(s.flight,heartbeat_timestamp=DataTimestamp(self.now-4_000_000_000),
                    landed_timestamp=DataTimestamp(self.now-4_200_000_000))
                s.estimator = replace(s.estimator,timestamp=DataTimestamp(self.now-4_100_000_000))
                s.reset = replace(s.reset,timestamp=DataTimestamp(self.now-4_300_000_000))
        self.telemetry = age
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_YAW", self.events)

    def test_shorter_heartbeat_stops_in_navigation(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], heartbeat_timeout_ms=750)
        def delayed(s,phase):
            if phase == "NAVIGATING" and s.name == self.profile["leader"]:
                s.flight = replace(s.flight,heartbeat_timestamp=DataTimestamp(self.now-750_000_001))
        self.telemetry = delayed
        with self.assertRaisesRegex(RuntimeError, "body_5: HEARTBEAT_STALE"):
            self.simulate()

    def test_relaxed_reset_preserves_stream_and_uses_new_log_reason(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], reset_position_m=.15)
        injected = self.inject_reset("follower", "NAVIGATING", .15)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.rows[injected[0]]["follower_reset_reason"], "RESET_WITHIN_LIMIT")
        self.assertTrue(self.archive_record()["reset_events"][0]["continued"])

    def test_tighter_reset_stops_without_reporting_ten_centimeters(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], reset_position_m=.05)
        injected = self.inject_reset("follower", "NAVIGATING", .051)
        with self.assertRaisesRegex(RuntimeError, "body_4: RESET_POSITION_EXCEEDS_LIMIT"):
            self.simulate()
        self.assertEqual(injected, [len(self.sent)])
        self.assertNotIn("10 cm", self.archive_record()["exit_message"])

    def test_unload_has_own_displacement_and_timeout_at_10hz(self):
        self.enable_unload()
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], setpoint_hz=10,
            tracking_limit_m=.18, unload_displacement_m=.25, unload_takeover_s=1.25)
        def operator(s):
            if s["phase"]=="VISUAL_YAW" and not s["capture"]["pending"]:
                self.run_.request_unload(self._capture_body(s))
        displaced=[]
        def move(s,phase):
            if s.name==self.profile["follower"] and 2<=len(self.unload_tx)<=6:
                delta = .25 if len(self.unload_tx)<6 else .251
                if delta>.25 and not displaced:
                    displaced.append(self.now)
                s.local=replace(s.local,position=replace(s.local.position,x=s.local.position.x+delta))
        self.on_snapshot,self.telemetry=operator,move
        with self.assertRaisesRegex(RuntimeError,"UNLOAD_TAKEOVER_TIMEOUT"):
            self.simulate()
        self.assertEqual(self.now-displaced[0], 1_250_000_000)
        self.assertLess(self.unload_tx[5][1], self.unload_tx[2][1])
        self.assertEqual(len(set(v for _,v in self.unload_tx[5:])), 1)
        self.assertEqual({b[0]-a[0] for a,b in zip(self.unload_tx,self.unload_tx[1:])}, {100_000_000})
        calls=self.fleet.get_client(self.profile["follower"]).set_message_interval.call_args_list
        self.assertIn((live.mav.MAVLINK_MSG_ID_ATTITUDE_TARGET,20), [c.args for c in calls])

    def test_web_shared_feedback_above_three_seconds_and_archive(self):
        self.now = 10_000_000_000
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"],position_age_ms=4200,
                                             yaw_age_ms=5100, sse_timeout_s=.85, sse_reconnect_s=.3)
        def telemetry(s,phase):
            if phase in ("CONNECTING","GROUND_REVIEW"):
                s.local = replace(s.local,timestamp=DataTimestamp(self.now-4_200_000_000))
                s.attitude = replace(s.attitude,euler_timestamp=DataTimestamp(self.now-5_100_000_000))
        self.telemetry = telemetry
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(),"MODE_EXIT")
        settings = self.archive_record()["plan"]["settings"]
        self.assertEqual((settings["position_age_ms"],settings["yaw_age_ms"]),(4200,5100))

    def test_leader_position_timeout_does_not_borrow_yaw_limit(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"],position_age_ms=120,
                                             yaw_age_ms=7500)
        def telemetry(s,phase):
            if phase=="NAVIGATING" and s.name==self.profile["leader"]:
                s.local = replace(s.local,timestamp=DataTimestamp(self.now-120_000_001))
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError,"body_5: POSITION_STALE"):
            self.simulate()

    def test_follower_yaw_timeout_does_not_borrow_position_limit(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"],position_age_ms=8000,
                                             yaw_age_ms=270)
        def telemetry(s,phase):
            if phase=="NAVIGATING" and s.name==self.profile["follower"]:
                s.attitude = replace(s.attitude,euler_timestamp=DataTimestamp(self.now-270_000_001))
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError,"body_4: YAW_STALE"):
            self.simulate()

    def test_web_gap_break_holds_even_with_recent_frame_and_long_age(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"],vision_rx_ms=500,
                                            vision_age_ms=600,vision_gap_ms=49,takeover_timeout_s=.6)
        self.drop_tag=False
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.rows[-1]["takeover_detail"],"RECEIPT_GAP")
        hold = [r for r in self.rows if r["vision_phase"]=="WAIT_VISUAL_RECOVERY"]
        self.assertTrue(hold)
        self.assertEqual(float(hold[0]["vision_receipt_gap_ms"]),50)
        self.assertLess(float(hold[0]["vision_rx_plus_backlog_ms"]),.001)
        self.assertEqual(self.events.count("VISUAL_YAW"),1)

    def test_custom_yaw_limit_and_bounded_takeover_hold(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"],gain_per_s=.75,
                                             max_yaw_rate_deg_s=4,max_offset_deg=.1,
                                             yaw_no_progress_s=.15,takeover_timeout_s=.1)
        self.drop_tag = False
        with self.assertRaisesRegex(RuntimeError,"VISUAL_TAKEOVER_TIMEOUT"):
            self.simulate()
        data = self.archive_record()
        self.assertEqual(data["takeover_reason"],"YAW_SATURATION_TAKEOVER")
        self.assertAlmostEqual(data["transitions"][-1]["elapsed_s"]-data["transitions"][-2]["elapsed_s"],.1)
        with self.run_.log.open() as log:
            last = list(csv.DictReader(log))[-1]
        self.assertEqual(float(last["yaw_limit_required_s"]),.15)

    def test_feedback_and_control_fields_fail_closed(self):
        defaults=flight_defaults()["tuning"]
        for key in defaults:
            for value in (0,-1,True,None,float("inf"),float("nan"),"200"):
                with self.subTest(key=key,value=value), self.assertRaises(ValueError):
                    live.flight_tuning(dict(defaults,**{key:value}))
            with self.assertRaises(ValueError):
                live.flight_tuning({k:v for k,v in defaults.items() if k!=key})
        for changes in (dict(deadband_deg=.49),dict(filter_tau_s=.24),dict(xyz_deadband_mm=4),
                        dict(integration_gap_ms=49),dict(integration_gap_ms=1e306),
                        dict(takeover_timeout_s=1e301),dict(yaw_no_progress_s=1e301)):
            with self.assertRaises(ValueError):
                live.flight_tuning(dict(defaults,**changes))

    @staticmethod
    def _capture_body(snap):
        return dict(id=snap["id"], index=snap["active"], phase=snap["phase"],
                    stamp=snap["stamp"], review=snap.get("unload_review"), confirmed=True)

    def _board_case(self, *, hold_ms=100):
        self.enable_unload(auto_hold_ms=hold_ms, duration_s=2, remaining_pct=10)
        self.unload_mode = "auto"
        self.exit_during_recovery = self.drop_tag = False
        self.tag_error = 0
        def operator(s):
            if s.get("unload_status"):
                self.assertIsNone(s.get("reference"))
                self.assertFalse(s.get("unload_review"))
                self.assertIsNone(s.get("recovery"))
            if self.events.count("UNLOAD_HOLD") == 8:
                self.switched = False
        self.on_snapshot = operator

    def test_board_false_then_true_when_no_pose_and_no_image_stamp_ground(self):
        self._board_case(hold_ms=125)
        self.no_tag = True
        high = []
        def event(e, s):
            e.clear()
            # 100 Hz SSE, five separate events per control tick.
            for dt in (40,30,20,10,0):
                now = self.now-dt*1_000_000-1
                on = self.events.count("WAIT_VISUAL_TARGET") >= 2
                e.update(valid=False, stamp_ns=None, tag_id=None, child_power_off=on)
                if on:
                    high.append(now)
                if dt:
                    self.feed.accept(json.dumps(e), receipt_ns=now)
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertNotIn("VISUAL_YAW", self.events)
        self.assertEqual(self.unload_tx[0][0]-high[0], 140_000_001)
        self.assertEqual(self.unload_tx[0][0]-self.sent[-1][0], self.poll_ns)
        self.assertAlmostEqual(self.unload_tx[0][1], .4)
        self.assertAlmostEqual(self.unload_tx[40][1], .04)
        self.assertEqual(len(set(v for t,v in self.unload_tx[40:])),1)
        self.assertEqual(self.rows[-1]["unload_source"],"board")
        self.assertEqual(self.rows[-1]["unload_frame"],"WORLD_FLU")
        row = next(r for r in self.rows if r["unload_phase"])
        self.assertEqual((row["child_power_off"],row["child_power_off_ms"]), ("True","140.0"))
        self.assertEqual(row["tag_camera_x_mm"],"")
        self.assertEqual(row["auto_unload_state"],"CAPTURED")

    def test_board_airborne_combined_unloads_in_recovery_then_ignores_sse(self):
        self._board_case()
        self.enable_xyz()
        self.leader_mode, self.offboard_mode = "airborne_position", "auto"
        def event(e, s):
            e["child_power_off"] = False
            if s.get("unload_status"):
                self.sse_off = True
            elif self.events.count("VISUAL_COMBINED") >= 3:
                e.clear()
                e.update(valid=False, stamp_ns=None, child_power_off=True)
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("WAIT_VISUAL_RECOVERY", self.events)
        self.assertTrue(self.run_.summary["airborne_unload_authorized"])
        self.assertTrue(self.run_.summary["auto_unload_authorized"])
        self.assertEqual(self.rows[-1]["unload_frame"], "LEADER_FLU")
        self.assertEqual(self.rows[-1]["unload_source"], "board")
        self.assertAlmostEqual(self.unload_tx[-1][1], .04)
        self.assertLess(self.sent[-1][0], self.unload_tx[0][0])
        self.assertEqual({b[0]-a[0] for a,b in zip(self.unload_tx,self.unload_tx[1:])},{self.poll_ns})

    def test_board_active_sse_at_threshold_and_tag_loss_on_same_send_tick(self):
        self._board_case()
        def event(e, s):
            n = self.events.count("VISUAL_YAW")
            e["child_power_off"] = n >= 2
            if n == 4:
                e.update(valid=False, stamp_ns=None)
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.events.count("VISUAL_YAW"),4)
        self.assertEqual(self.rows[-1]["unload_source"], "board")
        self.assertNotIn("WAIT_VISUAL_RECOVERY",self.events)

    def test_board_residual_true_missing_signal_and_reconnect_cannot_release(self):
        self._board_case()
        def event(e, s):
            n = self.events.count("VISUAL_YAW")
            e["child_power_off"] = n not in (9,17)
            if n == 11:
                e.pop("child_power_off")
            if n == 19:
                self.feed.end_connection()
                self.feed.begin_connection()
            if self.events.count("WAIT_VISUAL_RECOVERY") == 5:
                self.switched = False
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertFalse(self.unload_tx)
        self.assertIn("WAIT_FALSE", {r["auto_unload_state"] for r in self.rows})

    def test_board_failed_thrust_check_needs_new_low_and_full_dwell(self):
        self._board_case()
        def event(e, s):
            n = self.events.count("VISUAL_YAW")
            self.collective = None if 1 <= n <= 10 else .4
            e["child_power_off"] = 7 <= n < 17 or n >= 18
            if n == 15:
                self.assertEqual(s["auto_unload_state"],"REJECTED")
                self.assertIn("过期",s["capture"]["result"])
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.events.count("VISUAL_YAW"),20)
        self.assertEqual(self.rows[-1]["unload_source"], "board")

    def test_board_takeover_and_tracking_fault_preempt_dwell(self):
        self._board_case(hold_ms=50)
        self.tracking_fault = True
        def event(e, s):
            e["child_power_off"] = self.events.count("VISUAL_YAW") >= 2
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("TAKEOVER_HOLD", self.events)
        self.assertFalse(self.unload_tx)

    def test_board_cancel_preempts_dwell(self):
        self._board_case()
        def event(e, s):
            n = self.events.count("VISUAL_YAW")
            e["child_power_off"] = n>=2
            if n==4:
                self.run_.cancel()
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertFalse(self.unload_tx)
        self.assertIn("TAKEOVER_HOLD",self.events)

    def test_board_manual_fallback_without_switch(self):
        self._board_case()
        operator = self.on_snapshot
        def confirm(s):
            operator(s)
            if s.get("unload_review") and s["phase"]=="VISUAL_YAW":
                self.run_.request_unload(self._capture_body(s))
        self.on_snapshot = confirm
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.rows[-1]["unload_source"], "manual")

    def test_board_no_opt_in_ignores_valid_trigger(self):
        self.enable_unload()
        self.drop_tag = False
        def event(e, s):
            n = self.events.count("VISUAL_YAW")
            e["child_power_off"] = n>=2
            if n==10:
                self.switched = False
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertFalse(self.unload_tx)
        self.assertFalse(self.run_.summary["auto_unload_authorized"])
        self.assertEqual(self.rows[-1]["child_power_off"],"True")

    def test_board_prearrival_low_and_subsequent_high_do_not_arm(self):
        self._board_case()
        def event(e, s):
            e["child_power_off"] = s["phase"] in ("WAIT_VISUAL_TARGET", "VISUAL_YAW")
            if self.events.count("VISUAL_YAW") == 10:
                self.assertEqual(s["auto_unload_state"], "WAIT_FALSE")
                self.switched = False
        self.power_event = event
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertFalse(self.unload_tx)

    def test_board_true_longer_than_request_lifetime_and_manual_priority(self):
        self._board_case(hold_ms=500)
        def event(e, s):
            n = self.events.count("VISUAL_YAW")
            e["child_power_off"] = n>=2
            if s["phase"] == "VISUAL_YAW" and n == 12:
                self.run_.request_unload(self._capture_body(s))
        self.power_event = event
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.events.count("VISUAL_YAW"),12)
        self.assertEqual(self.rows[-1]["unload_source"], "manual")
        self.assertEqual(self.rows[-1]["auto_unload_state"],"MANUAL")
        self.assertEqual(self.unload_tx[0][0]-self.sent[-1][0],self.poll_ns)

    def test_board_high_cannot_start_on_trim_or_retry_on_next_tick(self):
        self._board_case()
        def event(e, s):
            n = self.events.count("VISUAL_YAW")
            e["child_power_off"] = n>=2
            if n==4:
                self.trim(s,"tag_yaw",.1)
            if n==9:
                self.assertEqual(s["auto_unload_state"],"REJECTED")
                self.switched=False
        self.power_event=event
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertFalse(self.unload_tx)

    def test_board_exit_offboard_at_threshold_never_sends_thrust(self):
        self._board_case()
        def event(e, s):
            n = self.events.count("VISUAL_YAW")
            e["child_power_off"] = n>=2
            if n==4:
                self.switched=False
        self.power_event=event
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertFalse(self.unload_tx)

    def test_manual_capture_while_waiting_no_tag_smooth_hold_until_exit(self):
        self.enable_unload()
        self.no_tag = True
        reviews = []
        def operator(s):
            if s["phase"] == "NAVIGATING" and not reviews:
                self.assertFalse(s.get("unload_review"))
            if s.get("unload_review") and not reviews:
                self.assertEqual(s["phase"], "WAIT_VISUAL_TARGET")
                body = self._capture_body(s)
                for change in (dict(confirmed=1),dict(index=0),dict(phase="VISUAL_YAW"),
                               dict(review="old"),dict(id="other"),dict(stamp=s["stamp"]-10**9),
                               dict(thrust=.8)):
                    with self.assertRaises(ValueError):
                        self.run_.request_unload(dict(body,**change))
                self.run_.request_unload(body)
                reviews.append(body)
                with self.assertRaises(ValueError):
                    self.trim(s,"x",.001)
                with self.assertRaises(ValueError):
                    self.run_.request_unload(body)
            if s.get("unload_status"):
                self.assertIsNone(s.get("reference"))
                self.assertEqual(len(s["completed"]),len(s["points"]))
                self.collective = .9
                self.assertFalse(s.get("unload_review"))
                if self.events.count("UNLOAD_HOLD") == 40:
                    self.switched = False
        self.on_snapshot = operator
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(len(reviews),1)
        self.assertEqual(len(self.unload_tx), 100)
        self.assertEqual(self.unload_tx[0][0]-self.sent[-1][0], 50_000_000)
        self.assertEqual(len(set(t for t,_ in self.unload_tx)),100)
        values = [v for _,v in self.unload_tx]
        self.assertEqual(values,sorted(values,reverse=True))
        self.assertAlmostEqual(values[0],.4)
        self.assertAlmostEqual(values[30],.24)
        self.assertAlmostEqual(values[60],.08)
        self.assertEqual(len(set(values[60:])),1)
        self.assertLess(values[0]-values[1],values[29]-values[30])
        self.assertEqual(self.rows[-1]["setpoint_kind"],"BODY_RATES_THRUST")
        self.assertEqual(self.rows[-1]["reference_z"],"")
        self.assertAlmostEqual(float(self.rows[-1]["unload_command"]),.08)
        self.assertEqual(self.rows[-1]["unload_phase"],"UNLOAD_HOLD")
        self.assertEqual(self.rows[-1]["unload_frame"],"WORLD_FLU")
        self.fleet.get_client(self.profile["follower"]).set_message_interval.assert_any_call(
            live.mav.MAVLINK_MSG_ID_ATTITUDE_TARGET,20)

    def test_capture_from_visual_then_disarm_stops_without_resuming(self):
        self.enable_unload(duration_s=1.5, remaining_pct=40)
        self.enable_xyz()
        self.offboard_mode = "auto"
        def operator(s):
            if s["phase"]=="VISUAL_COMBINED" and s.get("unload_review"):
                self.run_.request_unload(self._capture_body(s))
        def telemetry(state, phase):
            if state.name==self.profile["follower"] and phase=="UNLOAD_HOLD":
                state.flight=replace(state.flight,armed=False)
        self.on_snapshot, self.telemetry = operator, telemetry
        self.assertEqual(self.simulate(),"UNLOAD_DISARMED")
        self.assertEqual(len(self.unload_tx),31)
        self.assertAlmostEqual(self.unload_tx[-1][1],.16)
        self.assertEqual(len(self.requests),1)
        self.assertLess(self.sent[-1][0],self.unload_tx[0][0])

    def _terminal_hold(self, telemetry, *, airborne=False):
        self.leader_mode = "airborne_position" if airborne else "ground"
        self.enable_unload(duration_s=2, remaining_pct=10)
        self.drop_tag = False
        def operator(s):
            if s.get("unload_review") and s["phase"] == "VISUAL_YAW":
                self.run_.request_unload(self._capture_body(s))
        def follower(state, phase):
            if state.name == self.profile["follower"]:
                telemetry(state, phase)
        self.on_snapshot, self.telemetry = operator, follower
        return self.simulate()

    def test_airborne_capture_landing_report_then_in_air_keeps_terminal_thrust_until_disarm(self):
        # Replay the order reported on Dec 23. For about one second PX4
        # reported ON_GROUND while still armed in Offboard, then IN_AIR.
        samples = []
        def telemetry(state, phase):
            if phase != "UNLOAD_HOLD":
                return
            n = len(samples)
            samples.append(self.run_.snapshot()["follower"]["airborne"])
            state.flight = replace(state.flight, landed_state=1 if n < 20 else 2, armed=n < 130)
        self.assertEqual(self._terminal_hold(telemetry, airborne=True), "UNLOAD_DISARMED")
        self.assertEqual(samples[1:21], [False]*20)
        self.assertTrue(all(samples[21:]))
        self.assertEqual(len(self.unload_tx), 41+130)
        self.assertTrue(all(math.isclose(v,.04) for _,v in self.unload_tx[40:]))
        self.assertEqual({b[0]-a[0] for a,b in zip(self.unload_tx,self.unload_tx[1:])}, {self.poll_ns})
        self.assertLess(self.sent[-1][0], self.unload_tx[0][0])
        self.assertNotIn("UNLOAD_TAKEOVER", self.events)
        self.assertFalse(self.requests)

    def test_ground_capture_landed_remains_armed_until_operator_mode_exit(self):
        def telemetry(state, phase):
            if phase == "UNLOAD_HOLD":
                mode = 3 if self.events.count(phase) == 6 else 6
                state.flight = replace(state.flight, landed_state=1, custom_mode=mode << 16)
        self.assertEqual(self._terminal_hold(telemetry), "MODE_EXIT")
        self.assertEqual(len(self.unload_tx), 41+5)
        self.assertFalse(self.requests)
        self.assertLess(self.sent[-1][0], self.unload_tx[0][0])

    def test_landing_during_ramp_still_stops_before_last_command(self):
        def telemetry(state, phase):
            if phase == "UNLOADING" and len(self.unload_tx) == 40:
                state.flight = replace(state.flight, landed_state=1)
        with self.assertRaisesRegex(RuntimeError, "FLIGHT_FEEDBACK_INVALID"):
            self._terminal_hold(telemetry)
        self.assertNotIn("UNLOAD_HOLD", self.events)
        self.assertEqual(len(self.unload_tx), 40)

    def test_terminal_hold_rejects_unknown_landed_state(self):
        def telemetry(state, phase):
            if phase == "UNLOAD_HOLD":
                state.flight = replace(state.flight, landed_state=0)
        with self.assertRaisesRegex(RuntimeError, "FLIGHT_FEEDBACK_INVALID"):
            self._terminal_hold(telemetry)
        self.assertEqual(len(self.unload_tx),41)

    def test_terminal_hold_rejects_stale_ground_report(self):
        def telemetry(state, phase):
            if phase == "UNLOAD_HOLD":
                state.flight = replace(state.flight, landed_state=1,
                                       landed_timestamp=DataTimestamp(self.now-3_000_000_001))
        with self.assertRaisesRegex(RuntimeError, "FLIGHT_FEEDBACK_INVALID"):
            self._terminal_hold(telemetry)
        self.assertEqual(len(self.unload_tx),41)

    def test_terminal_hold_ground_report_cannot_cancel_takeover_deadline(self):
        def telemetry(state, phase):
            if phase in ("UNLOAD_HOLD", "UNLOAD_TAKEOVER"):
                state.flight = replace(state.flight, landed_state=1)
                if phase == "UNLOAD_HOLD":
                    self.run_.cancel()
        with self.assertRaisesRegex(RuntimeError, "UNLOAD_TAKEOVER_TIMEOUT"):
            self._terminal_hold(telemetry)
        self.assertIn("UNLOAD_TAKEOVER",self.events)
        self.assertEqual(self.unload_tx[-1][0] - self.unload_tx[40][0],10_000_000_000)
        self.assertLess(self.sent[-1][0], self.unload_tx[0][0])

    def test_capture_pending_lost_tag_on_tick_enters_relative_tracking(self):
        self.enable_unload()
        def operator(s):
            if s["phase"]=="VISUAL_YAW" and self.events.count("VISUAL_YAW")==6:
                self.run_.request_unload(self._capture_body(s))
        self.on_snapshot = operator
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertIn("WAIT_VISUAL_RECOVERY",self.events)
        self.assertFalse(self.unload_tx)

    def test_capture_cancel_on_same_tick_precedes_first_thrust(self):
        self.enable_unload()
        self.no_tag=True
        def operator(s):
            if s["phase"]=="WAIT_VISUAL_TARGET":
                self.run_.request_unload(self._capture_body(s))
                self.run_.cancel()
        self.on_snapshot=operator
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertIn("TAKEOVER_HOLD",self.events)
        self.assertFalse(self.unload_tx)

    def test_capture_rejects_invalid_sample_on_confirmation_tick(self):
        self.enable_unload()
        self.no_tag=True
        def operator(s):
            if s["phase"]=="WAIT_VISUAL_TARGET":
                if self.events.count("WAIT_VISUAL_TARGET")==1:
                    self.run_.request_unload(self._capture_body(s))
                    self.collective=0.
                else:
                    self.assertIn("未开始卸力",s["capture"]["result"])
                    self.collective=.3
                    if self.events.count("WAIT_VISUAL_TARGET")==5:
                        self.run_.cancel()
        self.on_snapshot=operator
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.events.count("WAIT_VISUAL_TARGET"),5)
        self.assertFalse(self.unload_tx)

    def test_capture_stale_thrust_alone_blocks_request_and_recovery_requires_new_review(self):
        self.enable_unload()
        self.no_tag=True
        seen=[]
        def operator(s):
            if s["phase"]!="WAIT_VISUAL_TARGET":
                return
            count=self.events.count(s["phase"])
            if count==1:
                seen.append(self._capture_body(s))
                self.assertTrue(seen[0]["review"])
                self.collective=None
            if count==7:
                self.assertIn("过期",s["unload_issue"])
                self.assertFalse(s["unload_review"])
                with self.assertRaises(ValueError):
                    self.run_.request_unload(seen[0])
                self.collective=.31
            if count==8:
                self.assertTrue(s["unload_review"])
                self.assertNotEqual(s["unload_review"],seen[0]["review"])
                with self.assertRaises(ValueError):
                    self.run_.request_unload(seen[0])
                self.run_.cancel()
        self.on_snapshot=operator
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertTrue(seen)
        self.assertFalse(self.unload_tx)

    def test_capture_no_implicit_trigger_or_bypass_of_pending_trim(self):
        self.enable_unload()
        self.no_tag=True
        def operator(s):
            if s["phase"]=="WAIT_VISUAL_TARGET" and self.events.count("WAIT_VISUAL_TARGET")==3:
                self.trim(s,"x",.001)
                with self.assertRaises(ValueError):
                    self.run_.request_unload(self._capture_body(s))
            if self.events.count("WAIT_VISUAL_TARGET")==40:
                self.run_.cancel()
        self.on_snapshot=operator
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertGreaterEqual(self.events.count("WAIT_VISUAL_TARGET"),40)
        self.assertFalse(self.unload_tx)

    def test_unload_motion_over_limit_freezes_until_timeout_no_position_resume(self):
        self.enable_unload()
        def operator(s):
            if s["phase"]=="VISUAL_YAW":
                self.run_.request_unload(self._capture_body(s))
        def telemetry(state, phase):
            if state.name==self.profile["follower"] and len(self.unload_tx)==5:
                pos=state.local.position
                state.local=replace(state.local,position=replace(pos,x=pos.x+.201))
        self.on_snapshot,self.telemetry=operator,telemetry
        with self.assertRaisesRegex(RuntimeError,"UNLOAD_TAKEOVER_TIMEOUT"):
            self.simulate()
        self.assertIn("UNLOAD_TAKEOVER",self.events)
        self.assertLess(self.sent[-1][0],self.unload_tx[0][0])
        self.assertEqual(len(set(v for _,v in self.unload_tx[4:])),1)
        data=json.loads((self.run_.log.parent/"summary.json").read_text())
        self.assertEqual(data["takeover_reason"],"POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertEqual(data["exit_reason"],"UNLOAD_TAKEOVER_TIMEOUT")

    def test_unload_failed_send_does_not_retry_or_resume_position(self):
        self.enable_unload()
        def operator(s):
            if s["phase"]=="VISUAL_YAW":
                self.run_.request_unload(self._capture_body(s))
            if len(self.unload_tx)==3:
                self.unload_fail=True
        self.on_snapshot=operator
        with self.assertRaisesRegex(RuntimeError,"TX_FAILED"):
            self.simulate()
        self.assertEqual(len(self.unload_tx),4)
        self.assertLess(self.sent[-1][0],self.unload_tx[0][0])

    def test_leader_arm_during_unload_stops_before_next_send(self):
        self.enable_unload()
        def operator(s):
            if s["phase"]=="VISUAL_YAW":
                self.run_.request_unload(self._capture_body(s))
            if len(self.unload_tx)==2:
                self.bad_leader=True
        self.on_snapshot=operator
        with self.assertRaisesRegex(RuntimeError,"Ground leader state invalid"):
            self.simulate()
        self.assertEqual(len(self.unload_tx),2)

    def test_capture_rejected_on_unstable_wait_and_stale_thrust(self):
        self.no_tag=True
        self.enable_unload()
        def operator(s):
            if s["phase"]=="WAIT_VISUAL_TARGET":
                if self.events.count(s["phase"])==1:
                    self.run_.request_unload(self._capture_body(s))
                    self.low=True
                    self.collective=None
                if self.events.count(s["phase"])==8:
                    self.assertIsNone(s["unload_review"])
                    self.run_.cancel()
        self.on_snapshot=operator
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertIn("TAKEOVER_HOLD",self.events)
        self.assertFalse(self.unload_tx)

    def test_capture_takeover_freezes_thrust_never_reenters_position(self):
        self.enable_unload()
        def operator(s):
            if s["phase"]=="VISUAL_YAW":
                self.run_.request_unload(self._capture_body(s))
            if len(self.unload_tx)==10:
                self.run_.cancel()
            if len(self.unload_tx)==18:
                self.switched=False
        self.on_snapshot=operator
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertIn("UNLOAD_TAKEOVER",self.events)
        self.assertEqual(len(set(v for _,v in self.unload_tx[9:])),1)
        self.assertLess(self.sent[-1][0],self.unload_tx[0][0])

    def test_airborne_unload_requires_final_grip_even_after_preflight_grant(self):
        self.leader_mode="airborne_position"
        self.enable_unload()
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertTrue(self.run_.unload.enabled)
        self.assertIn("airborne_unload", self.run_.confirmations)
        self.assertIn("VISUAL_YAW", self.events)
        self.assertFalse(self.unload_tx)
        child = self.fleet.get_client(self.profile["follower"])
        child.set_message_interval.assert_any_call(live.mav.MAVLINK_MSG_ID_ATTITUDE_TARGET,20)
        self.assertEqual(self.fleet.get_client(self.profile["leader"]).set_message_interval.call_count,3)

    def test_airborne_unload_off_needs_no_extra_grant_or_telemetry(self):
        self.leader_mode = "airborne_position"
        self.enable_unload(enabled=False)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertNotIn("airborne_unload", self.run_.confirmations)
        self.assertIsNone(self.run_.thrust)
        self.assertFalse(self.unload_tx)
        for name in self.fleet.vehicle_names:
            self.assertEqual(self.fleet.get_client(name).set_message_interval.call_count,3)

    def test_airborne_grip_comotion_across_yaw_wrap_and_height_then_hold(self):
        self.leader_mode, self.no_tag = "airborne_position", True
        self.enable_unload(duration_s=2, remaining_pct=10)
        def operator(s):
            if s.get("unload_review"):
                self.assertEqual(s["phase"], "WAIT_VISUAL_TARGET")
                self.assertEqual(s["unload_frame"], "LEADER_FLU")
                self.assertTrue(s["airborne_unload_authorized"])
                self.run_.request_unload(self._capture_body(s))
            if len(self.unload_tx)==48:
                self.switched=False
        def telemetry(state, phase):
            n=len(self.unload_tx)
            if not n:
                return
            # Rotate the clasp about the moving leader. Both world paths
            # exceed 20 cm while the measured relative vector stays fixed.
            a=math.radians(6*n)
            x,y,z=.02*n, -.012*n, .8+.006*n
            if state.name==self.profile["leader"]:
                state.attitude=replace(state.attitude,euler=EulerAngles(0,0,-math.atan2(math.sin(a),math.cos(a))))
            else:
                p=self.sent[-1][1]
                x+=math.cos(a)*p.x-math.sin(a)*p.y
                y+=math.sin(a)*p.x+math.cos(a)*p.y
                z+=p.z-.8
            state.local=replace(state.local,position=Vector3(x,-y,-z))
        self.on_snapshot,self.telemetry=operator,telemetry
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertIn("UNLOAD_HOLD",self.events)
        self.assertNotIn("UNLOAD_TAKEOVER",self.events)
        self.assertEqual(len(self.unload_tx),48)
        self.assertAlmostEqual(self.unload_tx[0][1],.4)
        self.assertAlmostEqual(self.unload_tx[40][1],.04)
        self.assertEqual(len(set(v for _,v in self.unload_tx[40:])),1)
        self.assertLess(self.sent[-1][0],self.unload_tx[0][0])
        rows=[row for row in self.rows if row["unload_phase"]]
        self.assertEqual({row["unload_frame"] for row in rows},{"LEADER_FLU"})
        self.assertLess(max(float(row["unload_displacement_m"]) for row in rows),1e-9)
        self.assertTrue(self.archive_record()["plan"]["airborne_unload_authorized"])

    def test_airborne_auto_reversed_pair_slip_freezes_despite_world_stationary_child(self):
        self.leader_mode,self.offboard_mode="airborne_position","auto"
        self.select_pair("body_4","body_5")
        self.enable_xyz()
        self.enable_unload()
        self.profile["flight_tuning"]=dict(flight_defaults()["tuning"],unload_displacement_m=.15,
                                           unload_takeover_s=.6)
        def operator(s):
            if s["phase"]=="VISUAL_COMBINED" and s.get("unload_review"):
                self.run_.request_unload(self._capture_body(s))
        def telemetry(state,phase):
            n=len(self.unload_tx)
            if state.name==self.profile["leader"] and 2<=n<=6:
                # At the configured edge continue. One mm past it latches,
                # even when the relative geometry recovers on the next tick.
                d=.15 if n<6 else .151
                state.local=replace(state.local,position=Vector3(0,0,-.8-d))
        self.on_snapshot,self.telemetry=operator,telemetry
        with self.assertRaisesRegex(RuntimeError,"UNLOAD_TAKEOVER_TIMEOUT"):
            self.simulate()
        self.assertEqual(len(self.requests),1)
        self.assertLess(self.unload_tx[5][1],self.unload_tx[2][1])
        self.assertEqual(len(set(v for _,v in self.unload_tx[5:])),1)
        self.assertLess(self.sent[-1][0],self.unload_tx[0][0])
        self.assertEqual(self.archive_record()["takeover_reason"],"UNLOAD_RELATIVE_DISPLACEMENT")

    def test_airborne_unload_lost_leader_position_mode_stops_before_next_command(self):
        self.leader_mode="airborne_position"
        self.enable_unload()
        def operator(s):
            if s["phase"]=="VISUAL_YAW" and s.get("unload_review"):
                self.run_.request_unload(self._capture_body(s))
        def telemetry(state,phase):
            if state.name==self.profile["leader"] and len(self.unload_tx)==4:
                state.flight=replace(state.flight,custom_mode=4<<16)
        self.on_snapshot,self.telemetry=operator,telemetry
        with self.assertRaisesRegex(RuntimeError,"Leader Position feedback lost"):
            self.simulate()
        self.assertEqual(len(self.unload_tx),4)
        self.assertLess(self.sent[-1][0],self.unload_tx[0][0])

    def trim(self, snap, key, step, **overrides):
        body = dict(id=snap["id"], phase=snap["phase"], stamp=snap["stamp"],
                    index=snap["active"], revision=snap["trim"]["revision"], axis=key, delta=step)
        self.run_.request_trim(dict(body, **overrides))

    def enable_xyz(self, **changes):
        config = dict(enabled=True, verified=True, axes=[True]*3,
                      target_mm=[0., 0., 300.], camera_rpy_deg=[0., 0., 0.])
        self.profile["flight_xyz"] = dict(config, **changes)

    def board_config(self, **changes):
        options = dict(live.xyz_defaults(), enabled=True, verified=True, target_mm=[12,-8,None],
                       camera_rpy_deg=[0,90,0])
        self.profile["flight_xyz"] = dict(options, **changes)

    def assert_frozen_offsets(self, start, end):
        """Check every CSV row from interruption through the supplied last tick."""
        previous = self.rows[start-1]
        self.assertEqual(previous["vision_phase"], "VISUAL_YAW")
        keys = ("xyz_offset_f_mm", "xyz_offset_l_mm", "xyz_offset_u_mm", "visual_offset_deg")
        expected = tuple(previous[k] for k in keys)
        self.assertTrue(any(v and float(v) != 0 for v in expected))
        self.assertGreaterEqual(end, start)
        for r in self.rows[start:end+1]:
            self.assertEqual(tuple(r[k] for k in keys), expected, r["elapsed_s"])
            if r["vision_phase"] == "WAIT_VISUAL_RECOVERY" and r["xyz_status"]:
                self.assertEqual(r["xyz_status"], "FROZEN")
                self.assertFalse(r["xyz_error_norm_mm"])

    def inject_reset(self, role, phase, jump):
        # The other simulated feedback fields continue on their usual clock.
        name = self.profile[role]
        injected = []
        def telemetry(state, current):
            if state.name != name:
                return
            if injected:
                state.reset = replace(state.reset, odometry_reset_counter=3)
                return
            if current != phase:
                return
            count = self.events.count(current)
            if count not in (1, 2):
                return
            msg = live.mav.MAVLink_odometry_message(
                self.now//1000, 1, 1, 0, 0, jump if count==2 else 0, [1,0,0,0],
                0, 0, 0, 0, 0, 0, [0.]*21, [0.]*21, reset_counter=3 if count==2 else 0)
            msg._header.srcSystem, msg._header.srcComponent = state.sys_id, state.comp_id
            self.world.update(ReceivedMessage(name, self.now, msg))
            if count == 2:
                injected.append(len(self.sent))
        self.telemetry = telemetry
        return injected

    def test_small_follower_reset_keeps_stream_and_logs_event_before_vision(self):
        injected = self.inject_reset("follower", "NAVIGATING", .10)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_YAW", self.events)
        before, after = self.rows[injected[0]-1:injected[0]+1]
        self.assertEqual(before["follower_reset_event_id"], "")
        self.assertEqual(after["follower_reset_event_id"], "1")
        self.assertEqual(after["follower_reset_counter"], "3")
        self.assertEqual(after["follower_reset_reason"], "RESET_WITHIN_10CM")
        self.assertEqual(float(after["follower_reset_jump_m"]), .10)
        self.assertEqual(float(after["tx_gap_ms"]), 50.)
        record = self.archive_record()
        self.assertEqual(record["reset_event_count"], 1)
        event, = record["reset_events"]
        self.assertTrue(event["continued"])
        self.assertEqual((event["vehicle_name"],event["counter_before"],event["counter_after"]),
                         (self.profile["follower"],0,3))

    def test_airborne_leader_reset_preserves_active_vision_and_tag_loss_protection(self):
        self.leader_mode = "airborne_position"
        self.board_config()
        injected = self.inject_reset("leader", "VISUAL_COMBINED", .01737)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        row = self.rows[injected[0]]
        self.assertEqual(row["leader_reset_reason"], "RESET_WITHIN_10CM")
        self.assertEqual(row["vision_phase"], "VISUAL_YAW")
        self.assertEqual(row["follower_reset_event_id"], "")
        self.assertEqual(self.rows[-1]["takeover_detail"], "INVALID_TARGET")

    def test_large_reset_stops_before_next_target_and_archives_without_extra_csv_row(self):
        injected = self.inject_reset("follower", "NAVIGATING", .101)
        with self.assertRaisesRegex(RuntimeError, "body_4: RESET_POSITION_EXCEEDS_10CM"):
            self.simulate()
        self.assertEqual(injected, [len(self.sent)])
        record = self.archive_record()
        self.assertEqual(record["exit_reason"], "body_4: RESET_POSITION_EXCEEDS_10CM")
        self.assertIn("10 cm", record["exit_message"])
        event, = record["reset_events"]
        self.assertFalse(event["continued"])
        self.assertAlmostEqual(event["jump_m"], .101)
        with self.run_.log.open() as f:
            self.assertEqual(len(list(csv.DictReader(f))), len(self.sent))

    def test_camera_signs_apply_to_residual_before_mount_rotation(self):
        from itertools import product
        for sx,sy,sz in product((-1,1),repeat=3):
            self.board_config(polarity=[sx,sy,sz,-1],target_mm=[10,20,300],axes=[True]*3,
                              camera_axes=[True]*3,camera_rpy_deg=[0,0,0])
            run = live.FlightRun(live.saved_route(self.profile), {}, "test", self.profile["points"],
                                 Path(self.folder.name), xyz=self.profile["flight_xyz"])
            pos = run.position_alignment
            for t in (1, 50_000_001):
                pos.update((12,23,304),pos.config["target_mm"],t,200)
            self.assertEqual(pos.error_mm, (sz*4,-sx*2,-sy*3))
            self.assertLess(math.dist(pos.offset_mm,(-.24*sz,.12*sx,.18*sy)),1e-8)

    def test_visual_configuration_rejects_invalid_signs_and_unconfirmed_yaw(self):
        for invalid in (dict(polarity=[1,1,1,1]),dict(polarity=[True,1,1,-1]),
                        dict(polarity=[0,1,1,-1]),dict(polarity=[-1,1,-1]),dict(yaw_target_deg=math.inf),
                        dict(yaw_enabled=False,enabled=False),dict(camera_axes=[True,True,True]),
                        dict(camera_axes=[False]*3),dict(yaw_target_deg=True),
                        dict(camera_axes=[False,False,True],target_mm=[0,0,300])):
            self.board_config(**invalid)
            with self.subTest(invalid=invalid),self.assertRaises(ValueError):
                live.saved_route(self.profile)

    def test_board_targets_and_signs_live_trim_fault_priority_and_session_isolation(self):
        self.board_config(polarity=[-1,1,1,1],yaw_verified=True,yaw_target_deg=179.)
        self.tag_error=-179
        def adjust(s):
            if s["phase"] != "VISUAL_COMBINED":
                return
            tick=self.events.count("VISUAL_COMBINED")
            self.assertEqual(s["visual_axes"],(True,True,False,True))
            if tick==1:
                self.assertEqual(s["visual_targets"],(12,-8,None,179))
                for axis,step in (("tag_z",5),("tag_x",.005),("tag_yaw",2),("polarity",1)):
                    with self.assertRaises(ValueError):
                        self.trim(s,axis,step)
                self.trim(s,"tag_x",5)
                with self.assertRaises(ValueError):
                    self.trim(s,"tag_x",5)
            elif tick==2:
                self.assertEqual(s["visual_targets"][0],17)
                self.trim(s,"tag_y",-1)
            elif tick==3:
                self.trim(s,"tag_yaw",.5)
            elif tick==6:
                self.assertEqual(s["visual_targets"],(17,-9,None,179.5))
                self.trim(s,"tag_x",-10)  # lost Tag on this very tick
        self.on_snapshot=adjust
        self.assertEqual(self.simulate(),"MODE_EXIT")
        rows=[r for r in self.rows if r["vision_phase"]=="VISUAL_YAW"]
        self.assertAlmostEqual(float(rows[0]["xyz_error_f_mm"]),8)
        self.assertAlmostEqual(float(rows[0]["xyz_error_l_mm"]),-12)
        self.assertEqual(float(rows[0]["signed_error_deg"]),2)
        self.assertLess(float(rows[-1]["visual_offset_deg"]),0)
        self.assertEqual(float(rows[-1]["vision_yaw_target_deg"]),179.5)
        self.assertEqual(float(rows[-1]["xyz_offset_u_mm"]),0)
        self.assertEqual(self.rows[-1]["trim_count"],"3")
        self.assertEqual(self.rows[-1]["vision_reason"],"VISION_INTERRUPTED")
        self.assertEqual(self.profile["flight_xyz"]["target_mm"],[12,-8,None])
        self.assertEqual(self.run_.snapshot()["visual_targets"],(17,-9,None,179.5))

    def test_position_only_without_yaw_and_without_visual_height(self):
        self.board_config(yaw_enabled=False)
        self.tag_error=90
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertIn("VISUAL_POSITION",self.events)
        self.assertTrue(all(float(r["visual_offset_deg"])==0 for r in self.rows))
        self.assertTrue(any(float(r["xyz_offset_l_mm"]) != 0 for r in self.rows))
        lost = next(i for i,r in enumerate(self.rows) if r["vision_phase"]=="WAIT_VISUAL_RECOVERY")
        self.assert_frozen_offsets(lost, len(self.rows)-1)
        self.assertNotEqual(float(self.rows[-1]["xyz_offset_l_mm"]),0)
        self.assertEqual(float(self.rows[-1]["xyz_offset_u_mm"]),0)
        self.assertEqual(self.rows[-1]["vision_reason"],"VISION_INTERRUPTED")

    def test_live_reading_trim_does_not_extend_trial_or_change_saved_targets(self):
        self.board_config(limit_duration=True,target_mm=[0,0,300],camera_axes=[True]*3,axes=[True]*3)
        self.drop_tag=False
        self.tag_error=0
        def adjust(s):
            if s["phase"]=="VISUAL_COMBINED":
                n=self.events.count(s["phase"])
                if n in (30,45):
                    self.trim(s,"tag_z",1)
                if n==40:
                    self.assertEqual(s["visual_targets"][2],301)
                    self.assertEqual(s["xyz_status"]["offset_mm"][2],0)  # 1 mm deadband
                if n==290:
                    self.trim(s,"tag_yaw",-1)
        self.on_snapshot=adjust
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.rows[-1]["vision_reason"],"TRIAL_DURATION_TAKEOVER")
        self.assertEqual(sum(r["vision_phase"]=="VISUAL_YAW" for r in self.rows),300)
        self.assertEqual(self.rows[-1]["xyz_target_camera_z_mm"],"302")
        self.assertGreater(float(self.rows[-1]["xyz_offset_u_mm"]),0)
        self.assertGreater(float(self.rows[-1]["visual_offset_deg"]),0)
        self.assertEqual(self.run_.snapshot()["xyz"]["target_mm"],(0,0,300))

    def test_combined_feedback_converges_from_82mm_bias_without_changing_prearrival(self):
        self.enable_xyz(limit_wait=False, limit_duration=True)
        self.drop_tag = False
        self.tag_error = .8
        end = self.profile["points"][-1]
        # Independent geometric plant: forward-facing camera on a level leader.
        # The last transmitted pose becomes the next observed pose.
        def camera(event, snap):
            _, p, _ = self.sent[-1]
            event["tag_xyz_mm"] = [15-1000*(p.y-end["y"]), -82-1000*(p.z-end["z"]),
                                   310+1000*(p.x-end["x"])]
            if snap["phase"]=="VISUAL_COMBINED" and self.events.count("VISUAL_COMBINED")==3:
                with self.assertRaises(ValueError):
                    self.trim(snap,"x",.01)
        self.camera_event = camera
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertIn("VISUAL_COMBINED", self.events)
        active = [r for r in self.rows if r["vision_phase"]=="VISUAL_YAW"]
        self.assertTrue(all(r["xyz_status"]=="WAITING" for r in self.rows[:self.rows.index(active[0])]))
        self.assertEqual(active[0]["xyz_status"],"PRIMED")
        self.assertEqual(active[0]["stage"],"P4")
        offsets = [tuple(float(r[f"xyz_offset_{a}_mm"]) for a in "flu") for r in active]
        self.assertEqual(offsets[0],(0.,0.,0.))
        self.assertTrue(all(math.dist(a,b)<=1.500001 for a,b in zip(offsets,offsets[1:])))
        self.assertLess(math.dist(offsets[-1],(-10,15,-82)),3)
        self.assertEqual(active[-1]["xyz_status"],"ALIGNED")
        self.assertLessEqual(float(active[-1]["xyz_error_norm_mm"]),3)
        self.assertNotEqual(float(active[-1]["visual_offset_deg"]),0)
        self.assertEqual(self.rows[-1]["vision_reason"],"TRIAL_DURATION_TAKEOVER")

    def test_combined_upward_camera_masks_held_axis_and_freezes_on_loss(self):
        self.enable_xyz(camera_rpy_deg=[0,90,0],target_mm=[10,-15,280])
        self.profile["points"][-1]["y"]="hold"
        self.assertEqual(self.simulate(),"MODE_EXIT")
        active = [r for r in self.rows if r["vision_phase"]=="VISUAL_YAW"]
        self.assertAlmostEqual(float(active[0]["xyz_error_f_mm"]),15)
        self.assertLess(float(active[-1]["xyz_offset_f_mm"]),0)
        self.assertEqual(float(active[-1]["xyz_offset_l_mm"]),0)
        self.assertLess(float(active[-1]["xyz_offset_u_mm"]),0)
        held = [r for r in self.rows if r["vision_phase"]=="WAIT_VISUAL_RECOVERY"]
        self.assertGreater(len(held),1)
        self.assertTrue(all(r["vision_reason"]=="VISION_INTERRUPTED" for r in held))
        self.assert_frozen_offsets(self.rows.index(held[0]), len(self.rows)-1)
        self.assertEqual(len(set(r["target_y"] for r in held)),1)  # held leg axis
        self.assertAlmostEqual(float(held[-1]["target_x"])-float(held[0]["target_x"]),.25)
        self.assertAlmostEqual(float(held[-1]["target_z"])-float(held[0]["target_z"]),.1)
        self.assertAlmostEqual(float(held[-1]["target_z"]), float(active[-1]["target_z"])+.1)

    def test_combined_rejects_overrange_and_invalid_calibration(self):
        for bad in (dict(verified=False),dict(camera_rpy_deg=[None]*3),dict(target_mm=[0,0,0]),
                    dict(axes=[False]*3),dict(target_mm=[False,0,300]),dict(gain_per_s=5)):
            self.enable_xyz(**bad)
            with self.assertRaises(ValueError):
                live.saved_route(self.profile)
        self.enable_xyz(limit_wait=True,limit_duration=False,target_mm=[0,0,500])
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertNotIn("VISUAL_COMBINED",self.events)
        self.assertEqual(self.rows[-1]["vision_reason"],"VISION_WAIT_TIMEOUT_TAKEOVER")

    def test_combined_limit_is_latched_at_100mm(self):
        self.enable_xyz(target_mm=[0,0,355])
        self.drop_tag = False
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.rows[-1]["vision_reason"],"XYZ_SATURATION_TAKEOVER")
        self.assertAlmostEqual(float(self.rows[-1]["xyz_offset_f_mm"]),100)
        for key in ("max_offset_mm","max_error_mm"):
            self.assertNotIn(key, self.profile["flight_xyz"])
            self.assertEqual(self.run_.snapshot()["xyz"][key], 100)

    def test_custom_offset_limit_independent_of_error_and_speed(self):
        # 30/40 is exactly on the error boundary. Repeated observations can
        # accumulate a larger correction, but must stop at the configured norm.
        self.board_config(max_offset_mm=250.5, max_error_mm=50, target_mm=[30,40,None])
        self.drop_tag = False
        self.tag_error = 0
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_COMBINED", self.events)
        offsets = [tuple(float(r[f"xyz_offset_{a}_mm"]) for a in "flu") for r in self.rows]
        self.assertTrue(all(math.dist(a,b) <= 1.500001 for a,b in zip(offsets, offsets[1:])))
        self.assertAlmostEqual(math.hypot(*offsets[-1]), 250.5)
        self.assertEqual(self.rows[-1]["vision_reason"], "XYZ_SATURATION_TAKEOVER")
        archived = self.archive_record()["plan"]["xyz"]
        for key, value in (("max_offset_mm",250.5), ("max_error_mm",50)):
            self.assertEqual(archived[key], value)
            self.assertEqual(float(self.rows[-1]["xyz_"+key]), value)

    def test_small_offset_limit_does_not_reject_larger_valid_error(self):
        self.board_config(max_offset_mm=12.5, max_error_mm=150, target_mm=[90,120,None])
        self.drop_tag = False
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_COMBINED", self.events)
        last = self.rows[-1]
        self.assertEqual(last["vision_reason"], "XYZ_SATURATION_TAKEOVER")
        self.assertAlmostEqual(math.hypot(*(float(last[f"xyz_offset_{a}_mm"]) for a in "flu")), 12.5)

    def test_error_limit_blocks_activation_even_with_larger_offset_limit(self):
        self.board_config(max_offset_mm=500, max_error_mm=49.9, target_mm=[30,40,None], limit_wait=True, wait_s=.4)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertNotIn("VISUAL_COMBINED", self.events)
        self.assertIn("XYZ_OUT_OF_RANGE", [r["vision_reason"] for r in self.rows])
        self.assertEqual(self.rows[-1]["vision_reason"], "VISION_WAIT_TIMEOUT_TAKEOVER")

    def test_error_limit_rejects_trim_and_latches_out_of_range_frame(self):
        self.board_config(max_offset_mm=500, max_error_mm=50, target_mm=[30,40,None])
        self.drop_tag = False
        attempted = []
        def adjust(s):
            if s["phase"] == "VISUAL_COMBINED" and not attempted:
                self.trim(s, "tag_x", 5)
                attempted.append(True)
        def camera(event, s):
            if s["phase"] == "VISUAL_COMBINED" and self.events.count(s["phase"]) == 4:
                event["tag_xyz_mm"] = [-.1,0,300]
        self.on_snapshot = adjust
        self.camera_event = camera
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertTrue(attempted)
        self.assertEqual(self.rows[-1]["trim_count"], "0")
        self.assertEqual(self.rows[-1]["xyz_target_camera_x_mm"], "30")
        self.assertEqual(self.rows[-1]["vision_reason"], "VISION_LOST_TAKEOVER")
        self.assertEqual(self.rows[-1]["takeover_detail"], "XYZ_OUT_OF_RANGE")

    def test_position_limits_must_be_a_complete_pair_of_finite_positive_numbers(self):
        for key in ("max_offset_mm", "max_error_mm"):
            for bad in (0, -1, True, None, "100", float("inf"), float("nan"), 10**400):
                with self.subTest(key=key, bad=bad), self.assertRaises(ValueError):
                    self.board_config(**{key:bad})
                    live.saved_route(self.profile)
            self.board_config()
            del self.profile["flight_xyz"][key]
            with self.assertRaises(ValueError):
                live.saved_route(self.profile)
        self.board_config(max_offset_mm=1e15, max_error_mm=1e16)
        live.saved_route(self.profile)

    def test_combined_invalid_depth_hidden_between_ticks_breaks_continuity(self):
        self.enable_xyz()
        def camera(event,snap):
            if self.events.count("VISUAL_COMBINED")==3:
                bad = dict(event,tag_xyz_mm=[0,0,0], stamp_ns=self.now-2)
                self.feed.accept(json.dumps(bad),receipt_ns=self.now-2)
        self.camera_event=camera
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.rows[-1]["takeover_detail"],"NONPOSITIVE_DEPTH")
        self.assertEqual(self.rows[-1]["xyz_status"],"FROZEN")

    def takeoff(self, s, phase, *, land=3, lift=1.5, leader_z=.35, ground=.03):
        if s.name == "body_5":
            s.local = replace(s.local, position=Vector3(0, 0, -leader_z))
        elif not self.switched and phase not in ("TAKEOVER_HOLD", "WAIT_VISUAL_RECOVERY"):
            s.flight = replace(s.flight, custom_mode=(4 << 16) | (2 << 24),
                               landed_state=land if s.flight.armed else 1)
            s.local = replace(s.local, position=Vector3(-1, 0, -ground-(lift if s.flight.armed else 0)))

    def test_takeoff_hover_then_delayed_in_air_holds_until_manual_handover_confirmed(self):
        seen = []
        def feedback(s, phase):
            # Slow climb below the height band must not qualify, even if
            # velocity and displacement pass throughout a complete dwell.
            low = self.hover_start_ns is None or self.now-self.hover_start_ns < 2_000_000_000
            self.takeoff(s, phase, lift=1.3 if low else 1.5)
            if s.name == "body_4" and self.switched and self.now-self.wait_start_ns < 200_000_000:
                s.flight = replace(s.flight, landed_state=3, landed_timestamp=DataTimestamp(self.wait_start_ns))
        self.telemetry = feedback
        self.on_snapshot = seen.append
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_YAW", self.events)
        self.assertTrue(any(s.get("reason")=="TAKEOFF_HEIGHT" for s in seen))
        self.assertTrue(any(s["phase"]=="WAIT_OFFBOARD" and s["follower"]["mode"]=="AUTO_TAKEOFF"
                            for s in seen))
        pending = [s for s in seen if s.get("awaiting_in_air")]
        self.assertTrue(pending)
        self.assertTrue(all(s["active"] == -1 and s["phase"]=="HOLD" for s in pending))
        self.assertGreaterEqual(self.sent[0][0]-self.hover_start_ns, 3_500_000_000)
        self.assertAlmostEqual(self.sent[0][1].z, 1.53)
        self.assertAlmostEqual(next(float(r["target_z"]) for r in self.rows if r["stage"]=="P1"),1.53)

    def test_position_ground_to_takeoff_in_air_with_configured_height(self):
        self.profile["flight_hover"] = dict(flight_defaults()["hover"], takeoff_height_m=1.2)
        def feedback(s, phase):
            if phase in ("HOVER_CHECK", "PRESTREAM", "WAIT_OFFBOARD"):
                self.takeoff(s, phase, land=2, lift=1.2, ground=0)
        self.telemetry = feedback
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("NAVIGATING", self.events)
        self.assertAlmostEqual(self.sent[0][1].z, 1.2)

    def check_p2_height(self, hover_z, target_z):
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(len(self.requests), int(self.offboard_mode == "auto"))
        stages = {p: [r for r in self.rows if r["stage"] == p] for p in ("P1", "P2", "P3")}
        self.assertTrue(all(stages.values()))
        for r in stages["P1"]:
            self.assertAlmostEqual(float(r["reference_z"]), hover_z)
        previous = hover_z
        step = self.run_.settings.speed * self.poll_ns / 1e9
        for r in stages["P2"]:
            self.assertAlmostEqual(float(r["target_z"]), target_z)
            self.assertAlmostEqual(float(r["reference_x"]), -1.)
            self.assertAlmostEqual(float(r["reference_y"]), 0.)
            current = float(r["reference_z"])
            self.assertLessEqual(abs(current - previous), step + 1e-9)
            self.assertLessEqual(abs(current - target_z), abs(previous - target_z))
            previous = current
        self.assertAlmostEqual(previous, target_z, delta=self.run_.point_rules[1].z_tolerance_m)
        self.assertIn("VISUAL_YAW", self.events)

    def test_p2_original_docking_waypoints_allow_descent_after_takeoff(self):
        self.profile["points"][1]["name"] = "上升"  # Name from older saved plans.
        self.telemetry = lambda s, phase: self.takeoff(s, phase, leader_z=.21, ground=.10)
        self.check_p2_height(1.60, 1.51)

    def test_p2_descent_with_both_yaws_edited_and_auto_offboard(self):
        self.offboard_mode = "auto"
        for point in self.profile["points"][:2]:
            point["yaw"] = 166.52
        self.telemetry = lambda s, phase: self.takeoff(s, phase, leader_z=.21, ground=.10)
        self.check_p2_height(1.60, 1.51)

    def test_p2_equal_height_needs_no_vertical_motion_or_extra_rise(self):
        self.offboard_mode = "auto"
        self.telemetry = lambda s, phase: self.takeoff(s, phase, leader_z=.30, ground=.10)
        self.check_p2_height(1.60, 1.60)

    def test_p2_still_climbs_from_below_target(self):
        self.telemetry = lambda s, phase: self.takeoff(s, phase, leader_z=.39, ground=.10)
        self.check_p2_height(1.60, 1.69)

    def test_p2_airborne_leader_descent_tracks_current_relative_target(self):
        self.leader_mode = "airborne_position"
        self.offboard_mode = "auto"
        def feedback(s, phase):
            if s.name == self.profile["leader"] and self.nav_ticks:
                s.local = replace(s.local, position=Vector3(0, 0, -.78))
            elif s.name == self.profile["follower"] and s.flight.armed and not self.switched:
                s.local = replace(s.local, position=Vector3(-1, 0, -2.19))
        self.telemetry = feedback
        self.check_p2_height(2.19, 2.08)

    def test_p2_descent_keeps_endpoint_guard(self):
        plan = live.saved_route(self.profile)
        leader = runner.IllustrativePose(plan.leader_vehicle_id, plan.frame_id, Vector3(0, 0, .21), 0.)
        follower = runner.IllustrativePose(plan.follower_vehicle_id, plan.frame_id, Vector3(-1, 0, 1.60), 0.)
        guard = Mock()
        guard.check_target.side_effect = (SimpleNamespace(accepted=True),
                                         SimpleNamespace(accepted=False, reasons=("TARGET_FRAME_MISMATCH",)))
        with self.assertRaisesRegex(RuntimeError, "P2: TARGET_FRAME_MISMATCH"):
            runner.check_hover_endpoints(plan, leader, follower, guard)
        self.assertAlmostEqual(guard.check_target.call_args.args[0].z, 1.51)

    def test_takeoff_height_recheck_and_legacy_hover_settings(self):
        legacy = flight_defaults()["hover"]
        del legacy["takeoff_height_m"], legacy["takeoff_tolerance_m"]
        self.profile["flight_hover"] = legacy
        self.wait_before_switch_s = .5
        self.abort_at = "NAVIGATING"
        def feedback(s, phase):
            outside = self.wait_start_ns is not None and self.now-self.wait_start_ns==100_000_000
            self.takeoff(s, phase, lift=1.56 if outside else 1.5)
        self.telemetry = feedback
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("HOVER_RECHECK", self.events)
        self.assertLess(self.wait_samples[-1][1],58.5)

    def test_takeoff_height_lost_on_switch_is_rejected(self):
        def feedback(s, phase):
            self.takeoff(s,phase)
            if s.name=="body_4" and self.switched:
                s.local = replace(s.local,position=Vector3(-1,0,-1.43))
        self.telemetry = feedback
        with self.assertRaisesRegex(RuntimeError, "HANDOVER_HOVER_LOST"):
            self.simulate()
        self.assertNotIn("NAVIGATING", self.events)

    def test_takeoff_landed_or_unknown_or_landing_does_not_count(self):
        def feedback(s, phase):
            land = (1,0,4)[min(2,self.events.count("HOVER_CHECK")//40)]
            self.takeoff(s, phase, land=land)
        self.telemetry = feedback
        self.on_snapshot = lambda snap: self.run_.abort.set() if len(self.events)>130 else None
        self.assertEqual(self.simulate(), "GROUND_CANCELLED")
        self.assertFalse(self.sent)

    def test_takeoff_does_not_authorize_other_auto_modes(self):
        def feedback(s, phase):
            if s.name=="body_4" and phase=="HOVER_CHECK":
                s.flight = replace(s.flight, custom_mode=(4 << 16) | (5 << 24))
        self.telemetry = feedback
        with self.assertRaisesRegex(RuntimeError, "Unexpected follower mode"):
            self.simulate()
        self.assertFalse(self.sent)

    def test_takeoff_state_cannot_persist_in_offboard(self):
        def feedback(s, phase):
            self.takeoff(s, phase)
            if s.name=="body_4" and self.switched:
                s.flight = replace(s.flight, landed_state=3, landed_timestamp=DataTimestamp(self.wait_start_ns))
        self.telemetry = feedback
        with self.assertRaisesRegex(RuntimeError, "FLIGHT_FEEDBACK_INVALID"):
            self.simulate()
        self.assertNotIn("NAVIGATING", self.events)

    def test_per_leg_timing_and_hover_options_reach_actual_runner(self):
        default = flight_defaults()
        self.profile["flight_hover"] = dict(default["hover"], hover_dwell_s=.5, offboard_wait_s=37,
                                            hover_max_speed_mps=.17)
        self.hover_speed = .16
        self.profile["points"][1]["arrival"] = dict(default["intermediate"], dwell_s=.65)
        self.profile["points"][-1]["arrival"] = dict(default["final"], dwell_s=.4, max_age_ms=130)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.sent[0][0]-self.hover_start_ns, 550_000_000)
        self.assertEqual(self.wait_samples[0], ("WAIT_OFFBOARD", 37))
        points = [[r for r in self.rows if r["stage"] == "P"+str(i)] for i in range(1,5)]
        self.assertEqual([float(p[0]["point_dwell_s"]) for p in points], [0,.65,0,.4])
        self.assertGreaterEqual(max(float(r["point_stable_s"]) for r in points[1]), .65)
        first = next(r for r in points[3] if r["vision_phase"] == "WAIT_VISUAL_TARGET")
        self.assertEqual(float(first["final_required_s"]), .4)
        self.assertEqual(float(first["point_age_ms"]), 130)
        self.assertEqual(self.run_.snapshot()["settings"]["gain_per_s"], live.SETTINGS.gain_per_s)

    def test_delayed_heading_after_handover_blocks_only_final_qualification_until_fresh(self):
        self.now = 5_000_000_000
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], yaw_age_ms=2000)
        self.profile["points"][-1]["arrival"] = dict(flight_defaults()["final"], dwell_s=.01)
        blocked = []
        def telemetry(state, phase):
            if phase == "NAVIGATING" and state.name == self.profile["follower"] and len(blocked) < 5:
                state.attitude = replace(state.attitude, euler_timestamp=DataTimestamp(self.now-1_100_000_000))
        def observe(s):
            if (s.get("arrival") or {}).get("reason") == "YAW_SAMPLE_STALE":
                self.assertEqual((s["phase"], s["active"]), ("NAVIGATING", 3))
                self.assertEqual(s["arrival"]["stable_s"], 0.)
                self.assertEqual(s["follower"]["yaw_ms"], 1100)
                blocked.append(s)
        self.telemetry, self.on_snapshot = telemetry, observe
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(len(blocked), 5)
        self.assertIn("VISUAL_YAW", self.events)
        self.assertNotIn("TAKEOVER_HOLD", self.events)
        stale = [r for r in self.rows if r["final_arrival_reason"] == "YAW_SAMPLE_STALE"]
        self.assertEqual(len(stale), 5)
        self.assertTrue(all(not r["final_qualified_ns"] for r in stale))
        self.assertTrue(all(float(r["final_yaw_max_age_ms"]) == 100 for r in stale))

    def test_waiting_tag_rejects_reused_leader_yaw_and_gap_despite_new_tag(self):
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"],
                                              final_yaw_max_age_ms=400, final_yaw_max_gap_ms=75)
        self.profile["points"][-1]["arrival"] = dict(flight_defaults()["final"], dwell_s=.1)
        waiting = []
        def observe(s):
            if s["phase"] == "WAIT_VISUAL_TARGET":
                waiting.append(s)
        def telemetry(state, phase):
            if state.name == self.profile["leader"] and phase == "WAIT_VISUAL_TARGET" and len(waiting) <= 3:
                state.attitude = replace(state.attitude, euler_timestamp=DataTimestamp(waiting[0]["stamp"]))
        self.telemetry, self.on_snapshot = telemetry, observe
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual([s["arrival"]["reason"] for s in waiting[1:5]],
                         ["WAIT_NEW_YAW"]*3 + ["YAW_SAMPLE_GAP"])
        self.assertEqual(waiting[4]["arrival"]["yaw_gap_ms"], dict(leader=200, follower=50))
        gap = next(r for r in self.rows if r["final_arrival_reason"] == "YAW_SAMPLE_GAP")
        self.assertEqual([float(gap[k]) for k in ("final_yaw_max_age_ms", "final_yaw_max_gap_ms",
                         "final_leader_yaw_gap_ms", "final_follower_yaw_gap_ms")], [400,75,200,50])
        self.assertFalse(gap["final_qualified_ns"])
        active = next(r for r in self.rows if r["vision_phase"] == "VISUAL_YAW")
        self.assertGreaterEqual(int(active["final_qualified_ns"])-int(gap["tick_ns"]), 100_000_000)
        self.assertGreaterEqual(int(active["vision_receipt_ns"]), int(active["final_qualified_ns"]))

    def test_async_final_feedback_gates_first_tag_and_recovery_on_complete_groups(self):
        self.leader_mode, self.offboard_mode = "airborne_position", "auto"
        self.board_config()
        self.exit_during_recovery = False
        self.profile["points"][-1]["arrival"] = dict(flight_defaults()["final"], dwell_s=.1)
        previous = {}
        final_ticks = 0

        def observe(snapshot):
            nonlocal final_ticks
            if snapshot["active"] == len(self.profile["points"])-1:
                final_ticks += 1
            if snapshot["phase"] == "VISUAL_COMBINED" and "WAIT_VISUAL_RECOVERY" in self.events:
                self.switched = False

        def stagger(state, phase):
            if not final_ticks:
                return
            # Both aircraft report at 10 Hz. Alternate leader position +
            # follower attitude with follower position + leader attitude.
            if state.name in previous:
                if (final_ticks%2 == 0) == (state.name == self.profile["leader"]):
                    state.local = previous[state.name][0]
                else:
                    state.attitude = previous[state.name][1]
            previous[state.name] = state.local, state.attitude

        self.telemetry, self.on_snapshot = stagger, observe
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(len(self.requests), 1)
        self.assertNotIn("TAKEOVER_HOLD", self.events)
        waiting = [r for r in self.rows if r["vision_phase"]=="WAIT_VISUAL_TARGET"]
        self.assertEqual([r["final_arrival_reason"] for r in waiting], ["STABLE", "WAIT_NEW_POSITION"])
        self.assertEqual(waiting[1]["tag_xyz_reason"], "")
        self.assertEqual(waiting[1]["final_sample_pairs"], waiting[0]["final_sample_pairs"])
        active = next(r for r in self.rows if r["vision_phase"]=="VISUAL_YAW")
        self.assertEqual(int(active["tick_ns"])-int(waiting[0]["tick_ns"]), 100_000_000)
        self.assertGreaterEqual(int(active["vision_receipt_ns"]), int(active["final_qualified_ns"]))
        self.assertEqual(int(active["final_sample_pairs"]), int(waiting[0]["final_sample_pairs"])+1)
        lost = next(i for i,r in enumerate(self.rows) if r["vision_phase"]=="WAIT_VISUAL_RECOVERY")
        resumed = next(i for i,r in enumerate(self.rows) if r["vision_reason"]=="VISION_RESUMED")
        self.assert_frozen_offsets(lost, resumed)
        self.assertTrue(any(r["final_arrival_reason"]=="STABLE" for r in self.rows[lost:resumed]))
        self.assertGreaterEqual(int(self.rows[resumed]["tick_ns"])-int(self.rows[lost]["tick_ns"]),
                                500_000_000)
        self.assertTrue(all(b[0]-a[0]==self.poll_ns for a,b in zip(self.sent,self.sent[1:])))

    def test_airborne_recovery_requires_fresh_yaw_before_new_frames_can_count(self):
        self.leader_mode, self.offboard_mode = "airborne_position", "auto"
        self.board_config()
        self.exit_during_recovery = False
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"],
                                              final_yaw_max_age_ms=65, final_yaw_max_gap_ms=500)
        self.profile["points"][-1]["arrival"] = dict(flight_defaults()["final"], dwell_s=.05)
        waiting = []
        def observe(s):
            if s["phase"] == "WAIT_VISUAL_RECOVERY":
                waiting.append(s)
            if waiting and s["phase"] == "VISUAL_COMBINED":
                self.switched = False
        def telemetry(state, phase):
            if state.name == self.profile["leader"] and phase == "WAIT_VISUAL_RECOVERY" and 4 <= len(waiting) <= 20:
                state.attitude = replace(state.attitude, euler_timestamp=DataTimestamp(waiting[3]["stamp"]))
        self.telemetry, self.on_snapshot = telemetry, observe
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertNotIn("TAKEOVER_HOLD", self.events)
        self.assertGreater(len(waiting), 30)
        for s in waiting[5:21]:
            self.assertEqual(s["arrival"]["reason"], "YAW_SAMPLE_STALE")
            self.assertEqual(s["recovery"]["frames"], 0)
        start = next(i for i,r in enumerate(self.rows) if r["vision_phase"] == "WAIT_VISUAL_RECOVERY")
        resumed = next(i for i,r in enumerate(self.rows) if r["vision_reason"] == "VISION_RESUMED")
        self.assert_frozen_offsets(start, resumed)
        self.assertEqual(self.rows[resumed]["vision_phase"], "VISUAL_YAW")

    def test_reject_invalid_motion_limits_and_hover_override(self):
        d = flight_defaults()
        for bad in (dict(dwell_s=0),dict(max_gap_ms=.99),dict(max_age_ms=False),
                    dict(z_tolerance_m=float("nan")),dict(max_relative_speed_mps=-.1),
                    dict(yaw_tolerance_deg=0),dict(gain_per_s=1)):
            with self.assertRaises(ValueError):
                point_rules([dict(arrival=dict(d["final"], **bad))])
        for bad in (dict(hover_max_age_ms=181),dict(offboard_wait_s=0),
                    dict(handover_max_age_ms=.1),dict(hover_max_speed_mps=True),dict(vision_sign=1),
                    dict(takeoff_height_m=0),dict(takeoff_tolerance_m=1.5)):
            self.profile["flight_hover"] = dict(d["hover"], **bad)
            with self.assertRaises(ValueError):
                live.saved_route(self.profile)

    def test_trim_held_axes_reject_duplicate_stale_wrong_point_and_reset_at_next(self):
        done = set()
        def adjust(s):
            if s["phase"] == "NAVIGATING" and s["active"] in (0,1) and s["active"] not in done:
                done.add(s["active"])
                for bad in (dict(index=3), dict(id="old"), dict(stamp=self.now-1_000_000_000),
                            dict(delta=.02), dict(axis="mode"), dict(revision=-1),dict(delta=True)):
                    with self.assertRaises(ValueError):
                        self.trim(s, "x", .01, **bad)
                k, step = ("y",.01) if not s["active"] else ("yaw",-1)
                self.trim(s,k,step)
                with self.assertRaises(ValueError):
                    self.trim(s,k,step)
        self.on_snapshot = adjust
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(done, {0,1})
        p1 = [r for r in self.rows if r["stage"]=="P1"]
        self.assertEqual(float(p1[-1]["target_y"]), .01)
        p2 = [r for r in self.rows if r["stage"]=="P2"]
        self.assertEqual(float(p2[-1]["trim_y_m"]), 0.)
        self.assertAlmostEqual(float(p2[-1]["target_yaw_world_deg"])-float(p2[0]["target_yaw_world_deg"]),-1)
        self.assertEqual(self.rows[-1]["trim_count"], "2")
        self.assertEqual(self.rows[-1]["trim_yaw_deg"], "0.0")

    def test_visual_xyz_trim_preserves_elapsed_time_and_latched_protection(self):
        self.profile["flight_xyz"] = dict(live.xyz_defaults(), limit_duration=True)
        self.drop_tag = False
        self.tag_error = 1
        def adjust(s):
            if s["phase"] == "VISUAL_YAW" and self.events.count("VISUAL_YAW") in (4,100,280):
                with self.assertRaises(ValueError):
                    self.trim(s,"yaw",1)
                self.trim(s,"x",.01)
            if s["phase"] == "TAKEOVER_HOLD":
                with self.assertRaises(ValueError):
                    self.trim(s,"z",-.005)
        self.on_snapshot = adjust
        self.assertEqual(self.simulate(), "MODE_EXIT")
        active = [r for r in self.rows if r["vision_phase"]=="VISUAL_YAW"]
        self.assertEqual(len(active),300)
        self.assertAlmostEqual(float(active[-1]["target_x"])-float(active[0]["target_x"]),.03)
        self.assertEqual(self.rows[-1]["vision_reason"],"TRIAL_DURATION_TAKEOVER")
        for a,b in zip(active,active[1:]):
            self.assertLessEqual(abs(float(b["visual_offset_deg"])-float(a["visual_offset_deg"])),.100001)
            self.assertAlmostEqual(float(b["elapsed_s"])-float(a["elapsed_s"]),.05)

    def test_trimming_cannot_restart_saturation_timer(self):
        self.drop_tag = False
        def adjust(s):
            if s["phase"] == "VISUAL_YAW" and self.events.count("VISUAL_YAW") in (153,161,168):
                self.trim(s,"z",.001)
        self.on_snapshot = adjust
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.rows[-1]["trim_count"], "3")
        self.assertEqual(self.rows[-1]["vision_reason"],"YAW_SATURATION_TAKEOVER")
        self.assertEqual(sum(r["vision_phase"]=="VISUAL_YAW" for r in self.rows), 171)

    def test_yaw_only_reading_trim_cannot_clear_saturation_watch(self):
        self.drop_tag=False
        def adjust(s):
            if s["phase"]=="VISUAL_YAW" and self.events.count("VISUAL_YAW") in (153,161,168):
                self.trim(s,"tag_yaw",.5)
        self.on_snapshot=adjust
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.rows[-1]["trim_count"],"0")
        self.assertEqual(self.rows[-1]["vision_reason"],"YAW_SATURATION_TAKEOVER")
        self.assertEqual(sum(r["vision_phase"]=="VISUAL_YAW" for r in self.rows),171)

    def test_yaw_only_reading_trim_is_not_a_waypoint_edit(self):
        self.tag_error=0
        def adjust(s):
            if s["phase"]=="VISUAL_YAW" and self.events.count("VISUAL_YAW")==1:
                self.trim(s,"tag_yaw",1)
        self.on_snapshot=adjust
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.rows[-1]["trim_count"],"1")
        active = [r for r in self.rows if r["vision_phase"]=="VISUAL_YAW"]
        self.assertLess(float(active[-1]["visual_offset_deg"]),0)
        self.assertEqual(self.rows[-1]["vision_phase"],"WAIT_VISUAL_RECOVERY")
        self.assertEqual(self.rows[-1]["visual_offset_deg"],active[-1]["visual_offset_deg"])
        self.assertEqual(float(self.rows[-1]["vision_yaw_target_deg"]),1)
        self.assertEqual(float(self.rows[-1]["trim_yaw_deg"]),0)
        self.assertEqual(self.run_.snapshot()["visual_targets"][-1],1)

    def test_trim_on_lost_tag_tick_is_not_applied_to_relative_target(self):
        def adjust(s):
            if s["phase"]=="VISUAL_YAW" and self.events.count("VISUAL_YAW")==6:
                self.trim(s,"x",.01)
        self.on_snapshot = adjust
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.rows[-1]["trim_count"],"0")
        self.assertEqual(self.rows[-1]["vision_reason"],"VISION_INTERRUPTED")
        self.assertEqual(self.run_.snapshot()["trim"]["result"],"微调未应用")

    def test_trim_on_arrival_tick_preempts_auto_advance_and_requalifies(self):
        self.profile["points"][0]["arrival"] = dict(flight_defaults()["intermediate"],dwell_s=.2)
        def adjust(s):
            if (s["phase"]=="NAVIGATING" and s["active"]==0 and not s["trim"]["revision"]
                    and s["arrival"]["stable_s"] >= .2):
                self.trim(s,"x",.005)
        self.on_snapshot = adjust
        self.assertEqual(self.simulate(),"MODE_EXIT")
        trimmed = [r for r in self.rows if r["stage"]=="P1" and r["trim_count"]=="1"]
        self.assertTrue(trimmed)
        self.assertEqual(float(trimmed[0]["point_stable_s"]),0.)
        self.assertGreaterEqual(float(trimmed[-1]["point_stable_s"]),.2)
        self.assertAlmostEqual(float(trimmed[0]["target_x"]),-.995)
        self.assertTrue(all(float(r["trim_x_m"])==0 for r in self.rows if r["stage"]=="P2"))

    def test_operator_takeover_beats_queued_trim(self):
        self.abort_at="NAVIGATING"
        def adjust(s):
            if s["phase"]=="NAVIGATING" and not s["cancel_pending"]:
                self.trim(s,"z",.01)
        self.on_snapshot = adjust
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.rows[-1]["vision_reason"],"OPERATOR_TAKEOVER")
        self.assertEqual(self.rows[-1]["trim_count"],"0")

    def test_tracking_fault_on_trim_tick_preserves_measured_pose(self):
        self.tracking_fault=True
        def adjust(s):
            if s["phase"]=="VISUAL_YAW" and self.events.count("VISUAL_YAW")==3:
                self.trim(s,"x",.01)
        self.on_snapshot=adjust
        self.assertEqual(self.simulate(),"MODE_EXIT")
        hold=next(r for r in self.rows if r["vision_phase"]=="TAKEOVER_HOLD")
        self.assertEqual(hold["vision_reason"],"POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertEqual(hold["trim_count"],"0")
        self.assertAlmostEqual(float(hold["target_x"]),float(hold["follower_x"]))

    def test_last_point_trim_restarts_dwell_and_wait_does_not_extend_tag_timeout(self):
        self.profile["flight_xyz"] = dict(live.xyz_defaults(), limit_wait=True)
        self.no_tag = True
        def adjust(s):
            if s["phase"] == "WAIT_VISUAL_TARGET" and self.events.count("WAIT_VISUAL_TARGET")==3:
                self.trim(s,"z",-.005)
        self.on_snapshot = adjust
        self.assertEqual(self.simulate(), "MODE_EXIT")
        wait = [r for r in self.rows if r["vision_phase"] == "WAIT_VISUAL_TARGET"]
        self.assertEqual(len(wait),1200)
        hold = next(r for r in self.rows if r["vision_phase"]=="TAKEOVER_HOLD")
        self.assertEqual(int(hold["tick_ns"])-int(wait[0]["tick_ns"]), 60_000_000_000)
        self.assertEqual(float(wait[3]["final_stable_s"]),0.)
        self.assertEqual(wait[3]["final_qualified_ns"],"")
        self.assertAlmostEqual(float(wait[-1]["target_z"])-float(wait[0]["target_z"]),-.005)
        self.assertEqual(self.rows[-1]["vision_reason"],"VISION_WAIT_TIMEOUT_TAKEOVER")

    def test_combined_tag_on_last_tick_before_sixty_seconds_can_activate(self):
        self.board_config(limit_wait=True)
        self.no_tag = True
        countdown = []
        def delayed_tag(s):
            if s["phase"] == "WAIT_VISUAL_TARGET":
                countdown.append(s["remaining_s"])
                if len(countdown) == 1199:
                    self.no_tag = False
        self.on_snapshot = delayed_tag
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(countdown[0],60.)
        self.assertEqual(countdown[200],50.)
        self.assertEqual(countdown[-1],.1)
        start = next(r for r in self.rows if r["vision_phase"]=="WAIT_VISUAL_TARGET")
        first = next(r for r in self.rows if r["vision_phase"]=="VISUAL_YAW")
        self.assertEqual(int(first["tick_ns"])-int(start["tick_ns"]),59_950_000_000)
        self.assertEqual(first["xyz_status"],"PRIMED")
        self.assertEqual(self.rows[-1]["vision_reason"],"VISION_INTERRUPTED")

    def test_saved_wait_timeout_wins_at_configured_deadline_even_with_new_tag(self):
        self.profile["flight_xyz"] = dict(live.xyz_defaults(), limit_wait=True, wait_s=.35, duration_s=30)
        self.no_tag = True
        countdown = []
        def at_deadline(s):
            if s["phase"] == "WAIT_VISUAL_TARGET":
                countdown.append(s["remaining_s"])
                if len(countdown) == 7:
                    self.no_tag = False
        self.on_snapshot = at_deadline
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(countdown,[.35,.30,.25,.20,.15,.10,.05])
        self.assertNotIn("VISUAL_YAW",self.events)
        self.assertEqual(self.rows[-1]["vision_reason"],"VISION_WAIT_TIMEOUT_TAKEOVER")

    def test_combined_duration_starts_on_activation_and_trim_does_not_extend(self):
        self.board_config(limit_wait=True,limit_duration=True,wait_s=.5,duration_s=.75)
        self.no_tag = True
        self.drop_tag = False
        countdown = []
        def adjust(s):
            if s["phase"] == "WAIT_VISUAL_TARGET" and s["remaining_s"] == .1:
                self.no_tag = False
            if s["phase"] == "VISUAL_COMBINED":
                countdown.append(s["remaining_s"])
                if len(countdown) == 4:
                    self.trim(s,"tag_x",1)
        self.on_snapshot = adjust
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(countdown,[i/20 for i in range(15,0,-1)])
        self.assertEqual(self.rows[-1]["trim_count"],"1")
        self.assertEqual(self.rows[-1]["vision_reason"],"TRIAL_DURATION_TAKEOVER")

    def test_legacy_clocks_disabled_airborne_tracks_corrected_goal_and_resumes_from_frozen_offsets(self):
        self.board_config(wait_s=.1, duration_s=.1)
        old = self.profile["flight_xyz"]
        del old["limit_wait"], old["limit_duration"]
        self.leader_mode, self.offboard_mode = "airborne_position", "auto"
        self.enable_unload()
        self.exit_during_recovery = False
        self.no_tag = True
        waiting = []
        def telemetry(state, phase):
            if state.name == self.profile["leader"] and waiting:
                # A step over the tracking threshold in the destination alone is
                # not a follower tracking fault. World yaw crosses +180 degrees.
                state.local = replace(state.local, position=Vector3(.3, .1, -.95))
                state.attitude = replace(state.attitude, euler=EulerAngles(0, 0, -math.radians(26)))
        def operator(s):
            phase = s["phase"]
            if phase in ("WAIT_VISUAL_TARGET", "VISUAL_COMBINED", "WAIT_VISUAL_RECOVERY"):
                self.assertIsNone(s["remaining_s"])
            if phase == "WAIT_VISUAL_TARGET" and self.events.count(phase) == 18:
                self.no_tag = False
            if phase == "WAIT_VISUAL_TARGET" and self.events.count(phase) == 2:
                self.trim(s,"x",.01)
            if phase == "VISUAL_COMBINED" and self.events.count(phase) == 1:
                self.trim(s,"tag_x",5)
            if phase == "VISUAL_COMBINED" and self.events.count(phase) == 2:
                self.trim(s,"tag_yaw",.5)
            if phase == "WAIT_VISUAL_RECOVERY":
                waiting.append(s)
                self.no_tag = 26 <= len(waiting) < 250
                self.assertIsNone(s["unload_review"])
                if len(waiting) == 6:
                    with self.assertRaises(ValueError):
                        self.trim(s, "tag_x", 1)
            if phase == "VISUAL_COMBINED" and self.events.count(phase) == 11:
                self.switched = False
        self.telemetry, self.on_snapshot = telemetry, operator
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(len(self.requests), 1)
        self.assertFalse(self.unload_tx)
        self.assertNotIn("TAKEOVER_HOLD", self.events)
        self.assertNotIn("limit_wait", old)
        self.assertEqual((self.run_.settings.wait_s,self.run_.settings.duration_s),(.1,.1))
        self.assertGreater(waiting[-1]["recovery"]["elapsed_s"], 12.9)
        point = self.profile["points"][-1]
        lost = next(j for j,r in enumerate(self.rows) if r["vision_phase"]=="WAIT_VISUAL_RECOVERY")
        prev = self.rows[lost-1]
        frozen = tuple(float(prev["xyz_offset_"+axis+"_mm"]) for axis in "flu")
        heading = float(prev["visual_offset_deg"])
        self.assertGreater(heading,0)
        self.assertNotEqual(frozen[1],0)
        for s in waiting:
            leader, target = s["leader"], s["target"]
            a = math.radians(leader["yaw"])
            dx, dy = target["x"]-leader["x"], target["y"]-leader["y"]
            self.assertAlmostEqual(math.cos(a)*dx+math.sin(a)*dy, point["x"]+.01+frozen[0]/1000)
            self.assertAlmostEqual(-math.sin(a)*dx+math.cos(a)*dy, point["y"]+frozen[1]/1000)
            self.assertAlmostEqual(target["z"]-leader["z"], point["z"]+frozen[2]/1000)
            self.assertAlmostEqual(math.remainder(target["yaw"]-leader["yaw"]-point["yaw"]-heading,360), 0)
            self.assertEqual(s["visual_targets"], (17,-8,None,.5))
            self.assertEqual(s["target"],s["recovery"]["goal"])
            self.assertEqual(s["vision"]["vision_offset_deg"],heading)
            self.assertEqual(s["xyz_status"]["offset_mm"],frozen)
        self.assertEqual(waiting[12]["arrival"]["reason"], "OUTSIDE_TOLERANCE")
        self.assertEqual(waiting[12]["recovery"]["frames"], 0)
        self.assertNotEqual(waiting[1]["reference"],waiting[1]["target"])
        self.assertNotEqual(waiting[0]["target"],waiting[-1]["target"])
        self.assertEqual(waiting[210]["reference"],waiting[210]["target"])
        self.assertEqual(waiting[210]["recovery"]["frames"], 0)
        self.assertEqual(waiting[-1]["arrival"]["reason"], "STABLE")
        self.assertAlmostEqual(waiting[-1]["recovery"]["stable_s"], .45)
        i = next(i for i,r in enumerate(self.rows) if r["vision_reason"] == "VISION_RESUMED")
        self.assert_frozen_offsets(lost, i)
        self.assertEqual(self.rows[i-1]["vision_phase"], "WAIT_VISUAL_RECOVERY")
        self.assertEqual(self.rows[i-1]["recovery_frames"], "10")
        self.assertEqual(self.rows[i]["xyz_status"], "PRIMED")
        self.assertEqual(self.rows[i]["filter_status"], "PRIMED_NO_INTEGRATION")
        self.assertEqual(self.sent[i][1:], self.sent[i-1][1:])
        self.assertTrue(all(b[0]-a[0] == 50_000_000 for a,b in zip(self.sent,self.sent[1:])))
        for a,b in zip(self.sent[lost-1:i+1], self.sent[lost:i+2]):
            self.assertLessEqual(math.dist(a[1].as_tuple(), b[1].as_tuple()), .015001)
            self.assertLessEqual(abs(math.remainder(a[2]-b[2],2*math.pi)), math.radians(1.00001))
        self.assertGreater(float(self.rows[i+1]["visual_offset_deg"]), float(self.rows[i]["visual_offset_deg"]))
        next_xyz = tuple(float(self.rows[i+1]["xyz_offset_"+axis+"_mm"]) for axis in "flu")
        self.assertGreater(math.dist(next_xyz,frozen),0)
        self.assertLessEqual(math.dist(next_xyz,frozen),1.500001)

    def test_large_offsets_qualify_at_corrected_goal_and_zero_error_preserves_them(self):
        self.board_config(target_mm=[70,50,None])
        self.drop_tag = self.exit_during_recovery = False
        def camera(event,s):
            count = self.events.count("VISUAL_COMBINED")
            if count == 52 and s["phase"]=="VISUAL_COMBINED":
                event["valid"] = False
            elif count >= 52:
                # Already aligned at the corrected pose. Old filter history
                # must not change any offset when the fresh residual is zero.
                event.update(tag_xyz_mm=[70,50,300],yaw_error_deg=0,aircraft_yaw_deg=0)
        def operator(s):
            if s["phase"]=="VISUAL_COMBINED" and self.events.count(s["phase"]) == 58:
                self.switched = False
        self.camera_event, self.on_snapshot = camera, operator
        self.assertEqual(self.simulate(),"MODE_EXIT")
        lost = next(i for i,r in enumerate(self.rows) if r["vision_phase"]=="WAIT_VISUAL_RECOVERY")
        resumed = next(i for i,r in enumerate(self.rows) if r["vision_reason"]=="VISION_RESUMED")
        prev = self.rows[lost-1]
        offsets = ("xyz_offset_f_mm","xyz_offset_l_mm","xyz_offset_u_mm")
        self.assertGreater(math.hypot(*(float(prev[k]) for k in offsets)),60)
        self.assertGreater(float(prev["visual_offset_deg"]),5)
        self.assert_frozen_offsets(lost, len(self.rows)-1)
        # Both offsets exceed the uncorrected leg's arrival tolerances.
        # It must qualify where the last valid frame placed it, without a
        # single retreat toward the nominal goal or a double application.
        for i in range(lost,len(self.rows)):
            self.assertEqual(self.sent[i][1:], self.sent[lost-1][1:])
            for k in ("target_x","target_y","target_z","target_yaw_world_deg"):
                self.assertEqual(self.rows[i][k], prev[k])
        self.assertGreater(resumed-lost,30)
        self.assertEqual(self.rows[resumed]["filter_status"],"PRIMED_NO_INTEGRATION")
        self.assertEqual(self.rows[resumed]["xyz_status"],"PRIMED")

    def test_custom_duration_counts_only_active_time_after_recovery(self):
        self.profile["flight_xyz"] = dict(live.xyz_defaults(), limit_duration=True, duration_s=.75)
        self.exit_during_recovery = False
        seconds = []
        def operator(s):
            if s["phase"] == "VISUAL_YAW":
                seconds.append(s["remaining_s"])
            if s["phase"] == "WAIT_VISUAL_RECOVERY":
                self.assertIsNone(s["remaining_s"])
        self.on_snapshot = operator
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(seconds, [i/20 for i in range(15,0,-1)])
        self.assertGreater(self.events.count("WAIT_VISUAL_RECOVERY"), 25)
        self.assertEqual(self.rows[-1]["vision_reason"], "TRIAL_DURATION_TAKEOVER")

    def test_explicit_duration_expiry_wins_on_simultaneous_loss(self):
        self.profile["flight_xyz"] = dict(live.xyz_defaults(), limit_duration=True, duration_s=.3)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertTrue(self.lost)
        self.assertNotIn("WAIT_VISUAL_RECOVERY", self.events)
        self.assertEqual(self.rows[-1]["vision_reason"], "TRIAL_DURATION_TAKEOVER")

    def test_missing_tag_in_hold_does_not_expire_or_restart_offboard(self):
        self.exit_during_recovery = False
        self.offboard_mode = "auto"
        def operator(s):
            if s["phase"] == "WAIT_VISUAL_RECOVERY":
                self.no_tag = True
                if s["recovery"]["elapsed_s"] >= 12:
                    self.switched = False
        self.on_snapshot = operator
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(len(self.requests), 1)
        self.assertNotIn("TAKEOVER_HOLD", self.events)
        self.assertEqual(self.rows[-1]["vision_phase"], "WAIT_VISUAL_RECOVERY")
        self.assertEqual(float(self.rows[-1]["recovery_elapsed_s"]), 12)
        self.assertEqual(self.now-self.sent[-1][0], self.poll_ns)

    def test_vision_hold_cannot_override_cancel_or_resume_after_it(self):
        self.exit_during_recovery = False
        self.abort_at = "WAIT_VISUAL_RECOVERY"
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.events.count("WAIT_VISUAL_RECOVERY"), 1)
        self.assertEqual(self.rows[-1]["vision_reason"], "OPERATOR_TAKEOVER")
        self.assertNotIn("VISION_RESUMED", [r["vision_reason"] for r in self.rows])

    def test_vision_hold_still_requires_leader_heartbeat(self):
        self.exit_during_recovery = False
        def telemetry(state, phase):
            if phase == "WAIT_VISUAL_RECOVERY" and state.name == self.profile["leader"]:
                state.flight = replace(state.flight,heartbeat_timestamp=DataTimestamp(self.now-3_000_000_001))
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError, "body_5: HEARTBEAT_STALE"):
            self.simulate()
        self.assertEqual(self.now-self.sent[-1][0], self.poll_ns)

    def test_legacy_visual_settings_keep_live_defaults_and_ignore_rehearsal_timers(self):
        self.board_config()
        old = self.profile["flight_xyz"]
        del old["wait_s"], old["duration_s"]
        self.profile = legacy_profile(self.profile, 7)
        self.profile["vision"].update(wait_s=10,duration_s=5)
        run = live.FlightRun(live.saved_route(self.profile), {}, "legacy", self.profile["points"],
                             Path(self.folder.name), xyz=old)
        self.assertEqual((run.settings.wait_s,run.settings.duration_s),(60,15))
        self.assertFalse(run.settings.limit_wait or run.settings.limit_duration)
        self.assertNotIn("wait_s",old)
        self.assertNotIn("duration_s",old)

    def test_invalid_visual_timers_rejected_before_transport(self):
        for flag in ("limit_wait","limit_duration"):
            self.board_config()
            del self.profile["flight_xyz"][flag]
            with self.assertRaises(ValueError):
                live.saved_route(self.profile)
        for field in ("wait_s","duration_s"):
            for bad in (0,-1,True,None,"60",float("nan"),float("inf"),1e-15,1e308):
                with self.subTest(field=field,bad=bad),self.assertRaises(ValueError):
                    self.board_config(**{field:bad})
                    live.saved_route(self.profile)

    def test_combined_visual_duration_can_cross_thirty_seconds_and_still_expires(self):
        self.board_config(limit_duration=True,duration_s=31.25, target_mm=[0,0,None])
        self.tag_error = 0
        self.drop_tag = False
        countdown = []
        def observe(s):
            if s["phase"] == "VISUAL_COMBINED":
                countdown.append(s["remaining_s"])
        self.on_snapshot = observe
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(len(countdown),625)
        self.assertEqual((countdown[0],countdown[600],countdown[-1]),(31.25,1.25,.05))
        self.assertEqual(self.rows[-1]["vision_reason"],"TRIAL_DURATION_TAKEOVER")

    def test_long_yaw_only_duration_still_freezes_on_tag_loss(self):
        self.profile["flight_xyz"] = dict(live.xyz_defaults(), limit_duration=True,duration_s=3600.25)
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_YAW",self.events)
        self.assertTrue(self.lost)
        self.assertEqual(self.rows[-1]["vision_reason"],"VISION_INTERRUPTED")

    def select_pair(self, leader, follower):
        aircraft = self.profile["aircraft"]
        for role, name in (("leader", leader), ("follower", follower)):
            aircraft[name]["role"] = role
            self.profile[role] = name

    def add_pair(self):
        aircraft = self.profile["aircraft"]
        for i in (6, 7):
            aircraft[f"body_{i}"] = dict(deepcopy(aircraft["body_4"]), sys_id=i,
                                          ip=f"192.168.32.{i}", local_port=14550+i)
        self.select_pair("body_6", "body_7")

    def registered(self, *names):
        library = PlanLibrary(Path(self.folder.name)/"plans.json")
        library.update("save", {}, profile=self.profile)
        registry = HandoverRegistry(library)
        for name in names:
            registry.update(name, True)
        return HandoverRegistry(library).records

    def test_new_hexacopter_uses_own_record_and_never_receives_setpoints(self):
        aircraft = self.profile["aircraft"]
        aircraft["body_8"] = dict(deepcopy(aircraft["body_5"]), sys_id=8,
                                  ip="192.168.32.207", local_port=14553)
        self.select_pair("body_8", "body_4")
        with self.assertRaisesRegex(ValueError, "body_8"):
            self.simulate()
        self.assertFalse(self.sent)
        records = self.registered("body_8")
        self.assertEqual(self.simulate(records), "MODE_EXIT")
        self.assertIn("VISUAL_YAW", self.events)
        self.assertTrue(self.run_.handover_verified("body_8"))
        self.assertFalse(self.run_.handover_verified("body_5"))
        self.assertEqual(self.fleet.get_client("body_8").local_address[1], 14553)
        self.assertEqual(self.rows[0]["leader_sys_id"], "8")
        leader = self.archive_record()["plan"]["pair"]["leader"]
        self.assertEqual(leader["airframe"], "body_8")
        self.assertEqual(leader["handover"]["source"], "manual")

    def test_reversed_pair_only_sends_to_body_5_with_vision_and_takeover(self):
        self.select_pair("body_4", "body_5")
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("VISUAL_YAW", self.events)
        self.assertIn("WAIT_VISUAL_RECOVERY", self.events)
        self.assertEqual(self.run_.snapshot()["pair"]["follower"]["sys_id"], 5)
        self.assertEqual(self.rows[0]["leader_vehicle_id"], "body_4")
        self.assertEqual(self.rows[0]["follower_sys_id"], "5")
        self.assertTrue(self.fleet.get_client("body_5").send_local_position_target.called)

    def test_two_changed_identities_exclude_enabled_spares_and_reach_visual(self):
        self.add_pair()
        self.board_config()
        self.assertEqual(self.simulate(self.registered("body_6", "body_7")), "MODE_EXIT")
        self.assertIn("VISUAL_COMBINED", self.events)
        self.assertEqual(self.fleet.get_client("body_7").remote_address, ("192.168.32.7", 14550))
        self.assertEqual(self.run_.snapshot()["pair"]["leader"]["airframe"], "body_6")
        self.assertTrue(self.sent)

    def test_renumbered_known_aircraft_needs_new_confirmation_and_retains_local_port(self):
        self.profile["aircraft"]["body_4"].update(ip="192.168.32.66", sys_id=66)
        plan = live.saved_route(self.profile)
        with self.assertRaises(ValueError):
            plan.require_handovers()
        self.profile["aircraft"]["body_4"]["sys_id"] = 67
        fleet, _ = plan.managers(runner)
        self.assertEqual(fleet.get_client("body_4").target_system_id, 66)
        self.assertEqual(fleet.get_client("body_4").local_address[1], 14551)
        self.assertEqual(self.simulate(self.registered("body_4")), "MODE_EXIT")
        self.assertEqual(self.run_.snapshot()["pair"]["follower"]["sys_id"], 67)

    def test_alias_cannot_bypass_handover_or_calibration(self):
        self.add_pair()
        records = self.registered("body_6")
        records["body_7"] = records["body_6"]
        with self.assertRaisesRegex(ValueError, "body_7"):
            live.saved_route(self.profile, records).require_handovers()
        with patch.dict(runner.HANDOVER_VERIFIED, {"body_4":False}):
            with self.assertRaises(ValueError):
                live.saved_route(default_profile(visual_docking=True))
        for edit in (dict(enabled=False), dict(frame_check=None), dict(frame_check="1"*64), dict(comp_id=2),
                     dict(translation_m=[1,0,0]), dict(ip="127.0.0.1"), dict(sys_id=5)):
            p = deepcopy(self.profile)
            p["aircraft"]["body_7"].update(edit)
            with self.assertRaises(ValueError):
                live.saved_route(p)

    def test_reversed_pair_uses_tag_zero_without_device_records(self):
        self.profile["flight_xyz"] = live.xyz_defaults()
        self.select_pair("body_4", "body_5")
        route = live.saved_route(self.profile)
        route.require_handovers()
        run = live.FlightRun(route, {}, "交换机组", self.profile["points"], Path(self.folder.name),
                             xyz=self.profile["flight_xyz"])
        self.assertEqual(run.settings.tag_id, 0)
        self.assertNotIn("tag_id", run.summary["xyz"])
        for aircraft in self.profile["aircraft"].values():
            self.assertTrue({"tag", "camera"}.isdisjoint(aircraft))

    def test_offboard_packet_has_only_targeted_px4_mode_command(self):
        client = MAVLinkClient(dict(name="test", sys_id=77, comp_id=1, ip="192.0.2.5",
                                    local_port=10001, remote_port=10002), "127.0.0.1")
        packets = []
        client.sock = Mock()
        def capture(packet):
            packets.append(packet)
            return len(packet)
        client.sock.send.side_effect = capture
        self.assertTrue(client.request_px4_offboard())
        packet, = packets
        msg, = live.mav.MAVLink(None).parse_buffer(packet)
        self.assertEqual((msg.get_type(), msg.command), ("COMMAND_LONG", live.mav.MAV_CMD_DO_SET_MODE))
        self.assertEqual((msg.target_system, msg.target_component), (77, 1))
        self.assertEqual((msg.confirmation, msg.param1, msg.param2, msg.param3), (0, 1, 6, 0))
        self.assertEqual(client.stats["TX_OFFBOARD_REQUEST"], 1)
        client.sock.send.side_effect = OSError()
        self.assertFalse(client.request_px4_offboard())
        self.assertEqual(client.stats["TX_OFFBOARD_REQUEST"], 1)
        client.target_system_id = 0
        with self.assertRaises(ValueError):
            client.request_px4_offboard()

    def test_rehearsal_auto_cannot_select_real_auto(self):
        self.profile = legacy_profile(self.profile, 7)
        self.profile["startup"] = "auto"
        self.no_switch = True
        self.abort_at = "WAIT_OFFBOARD"
        self.assertEqual(self.simulate(), "OPERATOR_STOP")
        self.assertEqual(self.run_.summary["offboard_mode"], "manual")
        self.assertFalse(self.requests)

    def test_entry_yaw_legacy_defaults_and_validation(self):
        from web.flight_tuning import HOVER_YAW_KEYS, flight_hover
        full = dict(flight_defaults()["hover"], hover_max_age_ms=65, handover_max_age_ms=240)
        old = {k:v for k,v in full.items() if k not in HOVER_YAW_KEYS}
        self.profile["flight_hover"] = old
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(), "MODE_EXIT")
        locked = self.archive_record()["plan"]["settings"]
        self.assertEqual({k:locked[k] for k in full}, full)
        self.assertEqual((locked["hover_yaw_max_age_ms"], locked["handover_yaw_max_age_ms"]), (100, 300))
        self.assertTrue(HOVER_YAW_KEYS.isdisjoint(old))
        self.assertEqual(flight_hover({k:v for k,v in old.items() if not k.startswith("takeoff_")}),
                         flight_hover(full))
        for key in HOVER_YAW_KEYS:
            with self.assertRaises(ValueError):
                flight_hover(dict(old, **{key:50}))
            for bad in (0, .999, True, None, "100", math.inf, math.nan, 1e306):
                with self.subTest(key=key, value=bad), self.assertRaises(ValueError):
                    flight_hover(dict(full, **{key:bad}))

    def _age_yaw(self, state, age_ns):
        state.attitude = replace(state.attitude, euler_timestamp=DataTimestamp(self.now-age_ns))

    def test_entry_yaw_ground_leader_interrupts_dwell_even_on_duplicate_position(self):
        self.profile["flight_hover"] = dict(flight_defaults()["hover"], hover_dwell_s=.3,
                                            hover_yaw_max_age_ms=70.5)
        seen = []
        self.on_snapshot = seen.append
        def telemetry(s, phase):
            if phase != "HOVER_CHECK":
                return
            late = self.now-self.hover_start_ns == 150_000_000
            if s.name == self.profile["leader"]:
                self._age_yaw(s, 70_500_000 + int(late))
            elif late:
                s.local = replace(s.local, timestamp=DataTimestamp(self.now-self.poll_ns))
        self.telemetry = telemetry
        self.abort_at = "PRESTREAM"
        self.assertEqual(self.simulate(), "OPERATOR_STOP")
        self.assertGreaterEqual(self.sent[0][0]-self.hover_start_ns, 500_000_000)
        self.assertTrue(any(s.get("reason")=="LEADER_HOVER_YAW_STALE" and s["stable_s"]==0
                            and s["entry_yaw_limit_ms"]==70.5 for s in seen))

    def test_entry_yaw_manual_recheck_needs_new_dwell_without_extending_deadline(self):
        self.profile["flight_hover"] = dict(flight_defaults()["hover"], hover_dwell_s=.3,
                                            handover_yaw_max_age_ms=220.5, offboard_wait_s=2)
        self.wait_before_switch_s = .2
        self.abort_at = "NAVIGATING"
        seen = []
        self.on_snapshot = seen.append
        def telemetry(s, phase):
            if self.wait_start_ns and s.name == self.profile["follower"]:
                elapsed = self.now-self.wait_start_ns
                if elapsed <= 100_000_000 or self.switched:
                    self._age_yaw(s, 220_500_000 + int(elapsed==100_000_000))
        self.telemetry = telemetry
        self.assertEqual(self.simulate(), "MODE_EXIT")
        failed = next(s for s in seen if s["phase"]=="HOVER_RECHECK")
        self.assertEqual(failed["reason"], "FOLLOWER_HOVER_YAW_STALE")
        self.assertEqual(failed["entry_yaw_limit_ms"], 220.5)
        self.assertEqual(failed["stamp"]-self.wait_start_ns, 100_000_000)
        retry = next(s for s in seen if s["phase"]=="WAIT_OFFBOARD" and s["stamp"]>failed["stamp"])
        self.assertGreaterEqual(retry["stamp"]-failed["stamp"], 350_000_000)
        self.assertAlmostEqual(retry["remaining_s"], 2-(retry["stamp"]-self.wait_start_ns)/1e9)
        self.assertFalse(self.requests)

    def test_entry_yaw_manual_no_prompt_on_tighter_switch_limit(self):
        self.profile["flight_hover"] = dict(flight_defaults()["hover"], hover_yaw_max_age_ms=150,
                                            handover_yaw_max_age_ms=50, offboard_wait_s=.4)
        def telemetry(s, phase):
            if s.name == self.profile["follower"]:
                self._age_yaw(s, 50_000_001)
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError, "OFFBOARD_MODE_TIMEOUT"):
            self.simulate()
        self.assertIn("PRESTREAM", self.events)
        self.assertIn("HOVER_RECHECK", self.events)
        self.assertNotIn("WAIT_OFFBOARD", self.events)
        self.assertNotIn("HOLD", self.events)

    def test_entry_yaw_manual_offboard_heartbeat_with_stale_airborne_leader(self):
        self.leader_mode = "airborne_position"
        def telemetry(s, phase):
            if self.switched and s.name==self.profile["leader"]:
                self._age_yaw(s, 300_000_001)
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError, "HANDOVER_HOVER_LOST"):
            self.simulate()
        self.assertNotIn("HOLD", self.events)
        self.assertNotIn("NAVIGATING", self.events)

    def test_entry_yaw_large_stage_limits_do_not_override_global_timeout(self):
        self.profile["flight_hover"] = dict(flight_defaults()["hover"], hover_yaw_max_age_ms=5000,
                                            handover_yaw_max_age_ms=10000)
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], yaw_age_ms=2000)
        def telemetry(s, phase):
            if self.switched and s.name==self.profile["follower"]:
                self._age_yaw(s, 2_000_000_001)
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError, "body_4: YAW_STALE"):
            self.simulate()
        self.assertEqual(self.run_.latest["entry_yaw_limit_ms"], 2000)
        self.assertNotIn("HOLD", self.events)

    def test_entry_yaw_auto_prestream_freeze_blocks_request_with_fresh_position(self):
        self.leader_mode, self.offboard_mode = "airborne_position", "auto"
        self.profile["flight_tuning"] = dict(flight_defaults()["tuning"], yaw_age_ms=2000)
        self.profile["flight_hover"] = dict(flight_defaults()["hover"], offboard_wait_s=.25)
        seen = []
        self.on_snapshot = seen.append
        def telemetry(s, phase):
            if self.sent and s.name==self.profile["leader"]:
                self._age_yaw(s, self.now-self.sent[0][0])
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError, "OFFBOARD_MODE_TIMEOUT"):
            self.simulate()
        self.assertFalse(self.requests)
        self.assertNotIn("WAIT_OFFBOARD", self.events)
        stale = next(s for s in seen if s["phase"]=="HOVER_RECHECK" and s["leader"]["yaw_ms"]>=1550)
        self.assertEqual(stale["leader"]["position_ms"], 0)
        self.assertTrue(stale["hover_pair"]["follower"]["ready"])
        self.assertEqual(stale["hover_pair"]["leader"]["reason"], "LEADER_HOVER_YAW_STALE")

    def test_entry_yaw_auto_revalidates_ground_leader_at_exact_request_time(self):
        self.offboard_mode = "auto"
        self.abort_at = "NAVIGATING"
        def telemetry(s, phase):
            if s.name==self.profile["leader"]:
                self._age_yaw(s, 300_000_000 if self.requests else 100_000_000)
        self.telemetry = telemetry
        original = live.FlightRun.request_offboard_if_ready
        def delayed(run, nav, *args):
            if nav.fsm.phase is live.OffboardPhase.WAIT_OFFBOARD and self.wait_start_ns is None:
                # All feedback passed at the poll. The lock now costs one ns.
                with patch.object(live.time, "monotonic_ns", return_value=self.now+1):
                    original(run, nav, *args)
                self.assertFalse(self.requests)
                self.assertIsNone(run._requested_ns)
            else:
                original(run, nav, *args)
        with patch.object(live.FlightRun, "request_offboard_if_ready", delayed):
            self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.requests, [self.wait_start_ns+self.poll_ns])
        self.assertIn("NAVIGATING", self.events)

    def test_entry_yaw_auto_pending_leader_expiry_stops_without_retry(self):
        self.offboard_mode = "auto"
        self.wait_before_switch_s = .5
        def telemetry(s, phase):
            if self.requests and s.name==self.profile["leader"]:
                self._age_yaw(s, 300_000_001)
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_HOVER_LOST"):
            self.simulate()
        self.assertFalse(self.switched)
        self.assertEqual(len(self.requests), 1)
        self.assertNotIn("NAVIGATING", self.events)

    def test_entry_yaw_auto_on_switch_rejects_stale_child_takeoff(self):
        self.offboard_mode = "auto"
        def telemetry(s, phase):
            self.takeoff(s, phase)
            if self.switched and s.name==self.profile["follower"]:
                self._age_yaw(s, 300_000_001)
        self.telemetry = telemetry
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_HOVER_LOST"):
            self.simulate()
        self.assertTrue(self.switched)
        self.assertEqual(len(self.requests), 1)
        self.assertNotIn("HOLD", self.events)

    def test_auto_ground_takeoff_requests_once_then_waits_for_feedback(self):
        self.offboard_mode = "auto"
        self.telemetry = self.takeoff
        self.wait_before_switch_s = 1.1
        seen = []
        self.on_snapshot = seen.append
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.requests, [self.wait_start_ns])
        waiting = [s for s in seen if s["phase"]=="WAIT_OFFBOARD"]
        self.assertGreater(len(waiting), 10)
        self.assertTrue(all(s["offboard_requested"] and s["active"]==-1 for s in waiting))
        self.assertTrue(all(b[0]-a[0]==50_000_000 for a,b in zip(self.sent,self.sent[1:])))
        self.assertIn("VISUAL_YAW", self.events)

    def test_auto_airborne_reversed_pair_waits_for_both_then_completes_route(self):
        self.leader_mode, self.offboard_mode = "airborne_position", "auto"
        self.select_pair("body_4", "body_5")
        self.follower_delay_ns = 2_000_000_000
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.requests, [self.wait_start_ns])
        self.assertGreaterEqual(self.requests[0]-self.hover_start_ns, 5_000_000_000)
        self.assertIn("VISUAL_YAW", self.events)
        self.assertEqual(list(dict.fromkeys(r["stage"] for r in self.rows)), ["","P1","P2","P3","P4"])

    def test_auto_positive_ack_alone_times_out_without_retry(self):
        self.offboard_mode, self.no_switch = "auto", True
        self.ack = live.mav.MAV_RESULT_ACCEPTED
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_TIMEOUT"):
            self.simulate()
        self.assertEqual(self.now-self.requests[0], live.AUTO_CONFIRM_NS)
        self.assertNotIn("NAVIGATING", self.events)

    def test_auto_rejected_command_never_retries(self):
        self.offboard_mode, self.no_switch = "auto", True
        self.ack = live.mav.MAV_RESULT_DENIED
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_REJECTED"):
            self.simulate()
        self.assertEqual(self.now-self.requests[0], 50_000_000)
        self.assertNotIn("NAVIGATING", self.events)

    def test_auto_failed_send_aborts(self):
        self.offboard_mode, self.request_ok = "auto", False
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_SEND_FAILED"):
            self.simulate()
        self.assertEqual(len(self.requests), 1)
        self.assertNotIn("NAVIGATING", self.events)

    def test_auto_airborne_leader_drift_while_pending_aborts(self):
        self.leader_mode, self.offboard_mode = "airborne_position", "auto"
        self.wait_before_switch_s = .5
        def drift(s, phase):
            if s.name == "body_5" and self.requests:
                s.local = replace(s.local, velocity=Vector3(.17,0,0))
        self.telemetry = drift
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_HOVER_LOST"):
            self.simulate()
        self.assertEqual(len(self.requests), 1)
        self.assertNotIn("NAVIGATING", self.events)

    def test_auto_cancellation_before_prestream_finishes_sends_no_mode(self):
        self.offboard_mode = "auto"
        self.abort_at = "PRESTREAM"
        self.assertEqual(self.simulate(), "OPERATOR_STOP")
        self.assertFalse(self.requests)

    def test_auto_rejects_offboard_before_request(self):
        self.offboard_mode, self.early = "auto", True
        with self.assertRaisesRegex(RuntimeError, "UNEXPECTED_OFFBOARD"):
            self.simulate()
        self.assertFalse(self.requests)

    def test_auto_rejects_old_offboard_heartbeat_even_with_positive_ack(self):
        self.offboard_mode = "auto"
        self.ack = live.mav.MAV_RESULT_ACCEPTED
        def stale(s, phase):
            if s.name == "body_4" and self.switched:
                s.flight = replace(s.flight, heartbeat_timestamp=DataTimestamp(self.requests[0]))
        self.telemetry = stale
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_STALE_HEARTBEAT"):
            self.simulate()
        self.assertNotIn("NAVIGATING", self.events)

    def test_auto_respects_shorter_configured_switch_window(self):
        self.offboard_mode, self.no_switch = "auto", True
        self.profile["flight_hover"] = dict(flight_defaults()["hover"], offboard_wait_s=.5)
        with self.assertRaisesRegex(RuntimeError, "AUTO_OFFBOARD_TIMEOUT"):
            self.simulate()
        self.assertEqual(self.now-self.requests[0], 500_000_000)

    def test_auto_drift_before_request_requires_full_recheck(self):
        self.offboard_mode = "auto"
        def drift(s, phase):
            if (s.name == "body_4" and phase == "PRESTREAM" and self.sent
                    and self.now-self.sent[0][0] == 1_500_000_000):
                s.local = replace(s.local, velocity=Vector3(.16,0,0))
        self.telemetry = drift
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("HOVER_RECHECK", self.events)
        self.assertGreaterEqual(self.requests[0]-self.sent[0][0], 3_000_000_000)

    def test_auto_abort_during_confirmation_never_retries(self):
        self.offboard_mode, self.no_switch = "auto", True
        self.abort_at = "WAIT_OFFBOARD"
        self.assertEqual(self.simulate(), "OPERATOR_STOP")
        self.assertEqual(len(self.requests), 1)
        self.assertNotIn("NAVIGATING", self.events)

    def test_airborne_pair_position_hover_then_auto_four_legs_and_relative_recovery(self):
        self.leader_mode = "airborne_position"
        self.follower_delay_ns = 2_000_000_000
        seen = []
        self.on_snapshot = seen.append
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertFalse(self.run_.settings.leader_on_ground)
        self.assertTrue(all(s["leader_mode"] == self.leader_mode for s in seen))
        self.assertTrue(any(s.get("hover_pair") and s["hover_pair"]["leader"]["ready"]
                            and not s["hover_pair"]["follower"]["ready"] for s in seen))
        self.assertTrue(all(all(h["ready"] for h in s["hover_pair"].values())
                            for s in seen if s["phase"]=="WAIT_OFFBOARD"))
        self.assertEqual(self.sent[0][0]-self.hover_start_ns, 3_550_000_000)
        self.assertEqual(list(dict.fromkeys(r["stage"] for r in self.rows)), ["","P1","P2","P3","P4"])
        self.assertIn("VISUAL_YAW", self.events)
        self.assertTrue(all(float(r["target_z"])==.7 for r in self.rows if r["stage"]=="P1"))
        self.assertTrue(all(abs(float(r["target_z"])-2.1)<1e-6 for r in self.rows if r["stage"]=="P2"))
        held = [s for s in seen if s["phase"]=="WAIT_VISUAL_RECOVERY"]
        self.assertGreater(len(held),2)
        self.assertNotEqual(held[0]["leader"]["x"],held[-1]["leader"]["x"])
        self.assertNotEqual(held[-1]["reference"],held[0]["reference"])
        self.assertAlmostEqual(held[-1]["target"]["x"]-held[0]["target"]["x"],.25)
        self.assertTrue(all(b[0]-a[0]==50_000_000 for a,b in zip(self.sent,self.sent[1:])))

    def test_airborne_reversed_pair_tracks_moving_leader_and_combined_visual(self):
        self.leader_mode = "airborne_position"
        self.select_pair("body_4","body_5")
        self.board_config()
        seen = []
        self.on_snapshot = seen.append
        def move(s, phase):
            if s.name=="body_4" and phase=="NAVIGATING":
                fraction = min(1.,self.nav_ticks/100)
                s.local = replace(s.local, position=Vector3(.1*fraction,-.05*fraction,-.8-.08*fraction))
                s.attitude = replace(s.attitude,euler=EulerAngles(0,0,-math.radians(30)*fraction))
            if s.name=="body_4" and phase in ("WAIT_VISUAL_TARGET","VISUAL_COMBINED"):
                s.local = replace(s.local, position=Vector3(.1,-.05,-.88))
                s.attitude = replace(s.attitude,euler=EulerAngles(0,0,-math.radians(30)))
        self.telemetry = move
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertIn("VISUAL_COMBINED", self.events)
        sample = next(s for s in seen if s["active"]==2)
        point = self.profile["points"][2]
        angle = math.radians(30)
        self.assertAlmostEqual(sample["target"]["x"],.1+point["x"]*math.cos(angle)-point["y"]*math.sin(angle))
        self.assertAlmostEqual(sample["target"]["y"],.05+point["x"]*math.sin(angle)+point["y"]*math.cos(angle))
        self.assertAlmostEqual(sample["target"]["z"],.88+point["z"])
        self.assertTrue(self.fleet.get_client("body_5").send_local_position_target.called)

    def test_airborne_wait_drift_rechecks_only_leader_and_keeps_deadline(self):
        self.leader_mode = "airborne_position"
        self.profile["flight_hover"] = dict(flight_defaults()["hover"], hover_dwell_s=.55,
                                             hover_max_speed_mps=.1, offboard_wait_s=8)
        self.wait_before_switch_s = 1.5
        seen = []
        self.on_snapshot = seen.append
        def drift(s, phase):
            if (s.name=="body_5" and self.wait_start_ns and self.now-self.wait_start_ns==300_000_000):
                s.local = replace(s.local,velocity=Vector3(.101,0,0))
        self.telemetry = drift
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(),"MODE_EXIT")
        self.assertEqual(self.sent[0][0]-self.hover_start_ns,600_000_000)
        recheck = next(s for s in seen if s["phase"]=="HOVER_RECHECK")
        self.assertTrue(recheck["hover_pair"]["follower"]["ready"])
        self.assertTrue(recheck["hover_pair"]["leader"]["reason"].startswith("SPEED_HIGH"))
        self.assertEqual(self.wait_samples[0][1],8)
        self.assertTrue(all(a[1]>b[1] for a,b in zip(self.wait_samples,self.wait_samples[1:])))

    def test_airborne_leader_movement_on_handover_rejected(self):
        self.leader_mode = "airborne_position"
        def move(s, phase):
            if s.name=="body_5" and self.switched:
                s.local = replace(s.local,position=Vector3(.051,0,-.8))
        self.telemetry = move
        with self.assertRaisesRegex(RuntimeError,"HANDOVER_HOVER_LOST"):
            self.simulate()
        self.assertNotIn("NAVIGATING",self.events)

    def test_airborne_stale_leader_position_at_switch_rejected(self):
        self.leader_mode = "airborne_position"
        self.wait_before_switch_s = .35
        def freeze(s, phase):
            if s.name == "body_5" and self.wait_start_ns is not None:
                s.local = replace(s.local, timestamp=DataTimestamp(self.wait_start_ns))
        self.telemetry = freeze
        with self.assertRaisesRegex(RuntimeError, "HANDOVER_HOVER_LOST"):
            self.simulate()
        self.assertNotIn("NAVIGATING", self.events)

    def test_airborne_early_offboard_rejected(self):
        self.leader_mode = "airborne_position"
        self.early = True
        with self.assertRaisesRegex(RuntimeError, "UNEXPECTED_OFFBOARD"):
            self.simulate()
        self.assertNotIn("NAVIGATING", self.events)

    def test_airborne_ground_review_requires_leader_position(self):
        self.leader_mode = "airborne_position"
        seen = []
        self.on_snapshot = seen.append
        self.abort_at = "GROUND_REVIEW"
        def wrong_mode(s, phase):
            if s.name == "body_5":
                s.flight = replace(s.flight, custom_mode=2<<16)
        self.telemetry = wrong_mode
        with self.assertRaisesRegex(RuntimeError, "GROUND_CANCELLED"):
            self.simulate()
        self.assertFalse(next(s for s in seen if s["phase"]=="GROUND_REVIEW")["can_start"])
        self.assertFalse(self.sent)

    def test_airborne_leader_mode_loss_stops_before_another_setpoint(self):
        self.leader_mode = "airborne_position"
        before = []
        def mode_exit(s, phase):
            if s.name=="body_5" and self.nav_ticks>=4:
                before.append(len(self.sent))
                s.flight = replace(s.flight,custom_mode=6<<16)
        self.telemetry = mode_exit
        with self.assertRaisesRegex(RuntimeError,"Leader Position feedback lost"):
            self.simulate()
        self.assertEqual(before,[len(self.sent)])
        self.assertTrue(self.sent)

    def test_airborne_never_prestreams_without_leader_hover(self):
        self.leader_mode = "airborne_position"
        def keep_grounded(s, phase):
            if s.name=="body_5":
                s.flight = replace(s.flight,armed=False,landed_state=1)
        self.telemetry = keep_grounded
        with self.assertRaisesRegex(RuntimeError,"Dual Position hover timeout"):
            self.simulate()
        self.assertFalse(self.sent)
        record = self.archive_record()
        self.assertEqual(record["exit_reason"], "Dual Position hover timeout")
        self.assertEqual(record["last_phase"], "HOVER_CHECK")
        self.assertEqual(record["csv"]["written"], 0)

    def test_airborne_rejects_takeoff_instead_of_dual_position(self):
        self.leader_mode = "airborne_position"
        def takeoff(s, phase):
            if phase=="HOVER_CHECK" and s.name=="body_4":
                s.flight = replace(s.flight,custom_mode=(4<<16)|(2<<24))
        self.telemetry = takeoff
        with self.assertRaisesRegex(RuntimeError,"Unexpected follower mode"):
            self.simulate()
        self.assertFalse(self.sent)

    def archive_record(self):
        self.assertIsNone(self.run_.archive.warning)
        record = json.loads(self.run_.log.with_name("summary.json").read_text(encoding="utf-8"))
        self.assertEqual(record["status"], "CLOSED")
        self.assertEqual(record["id"], self.run_.id)
        self.assertEqual(record["csv"]["written"], len(self.sent)+len(self.unload_tx))
        self.assertFalse(record["csv"]["error"])
        self.assertGreaterEqual(record["elapsed_s"], 0)
        return record

    def test_auto_four_stage_yaw_loss_relative_recovery_and_mode_exit(self):
        self.assertEqual(self.simulate(), "MODE_EXIT")
        record = self.archive_record()
        self.assertEqual(record["exit_reason"], "MODE_EXIT")
        self.assertNotIn("takeover_reason", record)
        self.assertIn("INVALID_TARGET", [e["state"].get("vision_interruption") for e in record["transitions"]])
        self.assertEqual(record["waypoint"], 4)
        self.assertEqual(record["last_phase"], "WAIT_VISUAL_RECOVERY")
        self.assertEqual(record["exit_feedback"]["follower"]["mode"], "POSCTL")
        self.assertIn("VISUAL_YAW", [e["state"]["phase"] for e in record["transitions"]])
        self.assertIsNone(record["stop_request"])
        self.assertTrue(self.lost)
        self.assertIn("WAIT_OFFBOARD", self.events)
        self.assertEqual(list(dict.fromkeys(r["stage"] for r in self.rows)), ["", "P1", "P2", "P3", "P4"])
        for row in self.rows:
            if row["stage"] == "P1":
                self.assertEqual([float(row["target_"+k]) for k in "xyz"], [-1, 0, .7])
            if row["vision_phase"] == "VISUAL_YAW":
                self.assertEqual(row["stage"], "P4")
        self.assertGreater(max(float(r["visual_offset_deg"]) for r in self.rows), 0)
        holds = [r for r in self.rows if r["vision_phase"] == "WAIT_VISUAL_RECOVERY"]
        self.assertGreater(len(holds), 2)
        self.assertEqual(holds[0]["vision_reason"], "VISION_INTERRUPTED")
        self.assertAlmostEqual(float(holds[-1]["target_x"])-float(holds[0]["target_x"]),.25)
        self.assertAlmostEqual(float(holds[-1]["target_z"])-float(holds[0]["target_z"]),.1)
        self.assert_frozen_offsets(self.rows.index(holds[0]),len(self.rows)-1)
        self.assertTrue(all(int(b[0]-a[0]) == 50_000_000 for a,b in zip(self.sent,self.sent[1:])))

    def test_custom_route_and_wait_for_tag_timeout(self):
        self.profile["flight_xyz"] = dict(live.xyz_defaults(), limit_wait=True)
        self.no_tag = True
        self.profile["points"] = [dict(name="横移", x=-.6, y="hold", z="hold", yaw="hold"),
                                  dict(name="末点", x="hold", y=.2, z=.5, yaw=10)]
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(list(dict.fromkeys(r["stage"] for r in self.rows)), ["", "P1", "P2"])
        self.assertNotIn("VISUAL_YAW",self.events)
        self.assertEqual(self.rows[-1]["vision_reason"], "VISION_WAIT_TIMEOUT_TAKEOVER")

    def test_custom_vertical_descent_is_not_assumed_to_be_an_ascent(self):
        self.profile["points"] = [
            dict(name="对齐", x="hold", y="hold", z="hold", yaw=0),
            dict(name="下降", x="hold", y="hold", z=.5, yaw="hold"),
            dict(name="末点", x=-.6, y=.2, z=.5, yaw=10)]
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertTrue(self.lost)
        self.assertEqual(len(self.run_.snapshot()["completed"]), 2)
        self.assertEqual(self.run_.snapshot()["completed"][1]["z"], .5)

    def test_disconnected_sse_does_not_authorize_ground_start(self):
        self.sse_off = True
        with self.assertRaisesRegex(RuntimeError, "GROUND_CANCELLED"):
            self.simulate()
        self.assertFalse(self.sent)

    def test_review_and_executed_points_must_match(self):
        plan = live.saved_route(self.profile)
        self.profile["points"][-1]["x"] += .1
        with self.assertRaises(ValueError):
            live.FlightRun(plan, {}, "test", self.profile["points"], Path(self.folder.name))

    def test_abort_before_manual_switch_only_stops_prestream(self):
        self.no_switch = True
        self.abort_at = "WAIT_OFFBOARD"
        self.assertEqual(self.simulate(), "OPERATOR_STOP")
        self.assertEqual(self.archive_record()["stop_request"], "WEB_TAKEOVER")
        self.assertTrue(self.sent)
        self.assertNotIn("NAVIGATING", self.events)

    def test_82mm_low_cannot_qualify_for_vision(self):
        self.low = True
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("P4", [r["stage"] for r in self.rows])
        self.assertNotIn("WAIT_VISUAL_TARGET",self.events)
        self.assertNotIn("VISUAL_YAW",self.events)

    def test_operator_requests_hold_before_last_point(self):
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertEqual(self.rows[-1]["vision_reason"], "OPERATOR_TAKEOVER")
        self.assertEqual(self.archive_record()["takeover_reason"], "OPERATOR_TAKEOVER")

    def test_cancel_during_ground_review_never_sends_a_target(self):
        self.abort_at = "GROUND_REVIEW"
        with self.assertRaisesRegex(RuntimeError,"GROUND_CANCELLED"):
            self.simulate()
        self.assertFalse(self.sent)
        self.assertFalse(self.run_.archive.root.exists())
        self.assertIsNone(self.run_.snapshot()["log"])

    def test_failed_log_start_stops_before_sending(self):
        with patch("web.flight_archive._write", side_effect=OSError("no space")):
            with self.assertRaisesRegex(OSError, "no space"):
                self.simulate()
        self.assertFalse(self.sent)
        self.assertIn("创建失败", self.run_.snapshot()["log_warning"])

    def test_final_summary_error_does_not_mask_navigation_fault(self):
        self.bad_leader = True
        with patch("web.flight_archive.FlightArchive.finish", side_effect=OSError("no space")):
            with self.assertRaisesRegex(RuntimeError, "Ground leader state invalid"):
                self.simulate()
        self.assertIn("退出摘要写入失败", self.run_.snapshot()["log_warning"])
        self.assertEqual(self.run_.log_result["written"], len(self.sent))

    def test_leader_arm_stops_run(self):
        self.bad_leader = True
        with self.assertRaisesRegex(RuntimeError, "Ground leader state invalid"):
            self.simulate()
        record = self.archive_record()
        self.assertEqual(record["exit_reason"], "Ground leader state invalid")
        self.assertEqual(record["exception_type"], "RuntimeError")
        self.assertTrue(record["exit_feedback"]["leader"]["armed"])

    def test_early_offboard_stops_run(self):
        self.early = True
        with self.assertRaisesRegex(RuntimeError, "UNEXPECTED_OFFBOARD"):
            self.simulate()

    def test_absent_manual_switch_never_advances(self):
        self.no_switch = True
        self.disturb_wait = True
        with self.assertRaisesRegex(RuntimeError, "OFFBOARD_MODE_TIMEOUT"):
            self.simulate()
        self.assertEqual(self.archive_record()["exit_reason"], "OFFBOARD_MODE_TIMEOUT")
        self.assertNotIn("NAVIGATING", self.events)
        # FSM expiry is observed on a poll at the deadline or on the next tick.
        self.assertIn(self.now-self.wait_start_ns, (60_000_000_000, 60_050_000_000))
        self.assertEqual(self.wait_samples[0], ("WAIT_OFFBOARD", 60))
        self.assertIn(("HOVER_RECHECK", 50), self.wait_samples)
        self.assertLessEqual(self.wait_samples[-1][1], .051)
        self.assertTrue(all(a[1] > b[1] for a,b in zip(self.wait_samples, self.wait_samples[1:])))

    def test_late_manual_switch_and_web_hover_duration(self):
        self.wait_before_switch_s = 59
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("NAVIGATING", self.events)
        self.assertEqual(self.sent[0][0]-self.hover_start_ns, 1_550_000_000)
        self.assertAlmostEqual(self.wait_samples[-1][1], 1.05)
        self.assertTrue(all(b[0]-a[0] == 50_000_000 for a,b in zip(self.sent,self.sent[1:])))

    def test_switch_at_300ms_and_speed_limit(self):
        self.hover_speed = self.switch_speed = .15
        self.stale_switch = True
        self.wait_before_switch_s = .30
        self.abort_at = "NAVIGATING"
        self.assertEqual(self.simulate(), "MODE_EXIT")
        self.assertIn("NAVIGATING", self.events)
        self.assertNotIn("HOVER_RECHECK", self.events)
        self.assertEqual(self.wait_samples[-1][1], 59.75)

    def test_switch_over_speed_limit_is_rejected(self):
        self.switch_speed = .151
        with self.assertRaisesRegex(RuntimeError, "HANDOVER_HOVER_LOST"):
            self.simulate()
        self.assertNotIn("NAVIGATING", self.events)

    def test_switch_with_stale_measurement_is_rejected(self):
        self.stale_switch = True
        self.wait_before_switch_s = .35
        with self.assertRaisesRegex(RuntimeError, "HANDOVER_HOVER_LOST"):
            self.simulate()
        self.assertNotIn("NAVIGATING", self.events)

    def test_receive_jitter_and_separate_handover_age(self):
        settings = live.SETTINGS
        hover = runner.HoverReadiness(dwell_s=settings.hover_dwell_s,
            max_gap_ms=settings.hover_max_gap_ms, max_age_ms=settings.hover_max_age_ms,
            handover_max_age_ms=settings.handover_max_age_ms)
        fb = SimpleNamespace(armed=True, airborne=True, main_mode=3, offboard=False,
                             heartbeat_fresh=True, landed_state_fresh=True)
        valid = SimpleNamespace(ready=True, accepted=True)
        def update(ms, age=0, waiting=False, switch=False):
            fb.offboard = switch
            fb.main_mode = 6 if switch else 3
            world = SimpleNamespace(position=Vector3(0,0,.7), velocity=Vector3(0,0,0),
                                    timestamp=DataTimestamp(ms*1_000_000))
            return hover.update(SimpleNamespace(world=world), fb, valid, valid,
                                now_ns=(ms+age)*1_000_000, waiting_offboard=waiting, handover=switch)
        for ms in range(0,1500,50):
            self.assertFalse(update(ms))
        self.assertTrue(update(1500))
        self.assertTrue(update(1500, 100))
        self.assertFalse(update(1500, 101))
        self.assertFalse(hover.stable)
        self.assertTrue(update(1680))
        self.assertTrue(update(1680, 181, waiting=True))
        self.assertFalse(update(1861, waiting=True))
        self.assertTrue(hover.last_rejection.startswith("SAMPLE_GAP"))
        self.assertEqual(hover.stable_time_s, 0)
        self.assertFalse(update(1900, 181))
        self.assertIsNone(hover.anchor)
        for ms in range(2100, 3601, 50):
            update(ms, waiting=True)
        self.assertTrue(update(3600, 300, waiting=True))
        self.assertFalse(update(3600, 301, waiting=True, switch=True))
        self.assertEqual(hover.last_rejection, "SAMPLE_STALE")


if __name__ == "__main__":
    unittest.main()
