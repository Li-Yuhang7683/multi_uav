"""Deterministic workbench tests. These never instantiate an aircraft or an SSE reader."""
from dataclasses import replace
import math
import unittest
from unittest.mock import patch

from controller.airborne_entry_readiness import AirborneEntryReadiness
from controller.relative_visual_yaw import RelativeVisualYawTrial
from state.vehicle_state import Vector3
from state.coordinate_transform import CoordinateTransform
from tests.workbench_fixtures import legacy_profile, start_at
from vision.frame_timing import FrameTiming
from vision.target_stream import VisionObservation, VisionTarget
from tests.synthetic_navigation import NavigationFixture, TICK_NS, resolve_target
from tests.synthetic_vision import SyntheticCamera, VisualPositionPreview
from tests.synthetic_profile import vision_for_pair
from tests.synthetic_profile import default_profile, position_defaults, validate_profile
from tests.synthetic_vision import SyntheticVision


def tick(w, n=1):
    for _ in range(n):
        w.tick()


def until(w, phase, limit=850):
    for _ in range(limit):
        if w.phase == phase:
            return w.snapshot()
        w.tick()
    raise AssertionError((w.phase, phase, w.index))


def event(w, name, **fields):
    return w.action(name, dict(revision=w.revision, **fields))


def launch(p, **poses):
    with start_at(**poses):
        w = NavigationFixture(None)
        event(w, "start", profile=p)
    event(w, "ground_confirmed")
    event(w, "pilot_takeoff")
    return w


def scenario(*, yaw=False, xyz=True):
    # Exactly on a nominal waypoint, so sensor bias is independently testable.
    p = default_profile()
    p["startup"] = "auto"
    p["hover"]["dwell_s"] = .1
    p["points"] = [p["points"][-1]]
    p["vision"]["enabled"] = yaw
    p["vision"]["position"]["enabled"] = xyz
    return p


def legacy_scenario(**options):
    return legacy_profile(scenario(**options))


def set_camera(p, **fields):
    camera = p["aircraft"][p["leader"]]["camera"]
    camera.update(fields)


class ParameterTests(unittest.TestCase):
    def test_hover_tuning_is_per_session_and_uses_fresh_samples(self):
        p = scenario()
        p["hover"].update(dwell_s=.35, max_speed_mps=.33, max_displacement_m=.14, max_gap_ms=150)
        w = launch(p)
        self.assertEqual(w.detector.follower_hover.max_displacement_m, .14)
        self.assertEqual(w.detector.leader_hover.max_speed_mps, .33)
        self.assertEqual(w.detector.leader_hover.max_gap_ns, 150_000_000)
        original = AirborneEntryReadiness(None)
        self.assertEqual(original.leader_hover.dwell_ns, 2_000_000_000)
        self.assertEqual(original.leader_hover.max_speed_mps, .15)
        until(w, "HOVER_CHECK")
        tick(w, 7)
        self.assertEqual(w.phase, "HOVER_CHECK")
        self.assertEqual(w.snapshot()["stable_s"], .3)
        tick(w)
        self.assertEqual(w.phase, "NAVIGATING")
        self.assertEqual(w.snapshot()["stable_s"], .35)

    def test_per_vehicle_velocity_and_displacement_reset(self):
        for speed, disp, reason in ((.09, .1, "SPEED_HIGH"), (.4, .009, "DISPLACEMENT_HIGH")):
            with self.subTest(reason=reason):
                p = scenario()
                p["hover"].update(dwell_s=.5, max_speed_mps=speed, max_displacement_m=disp)
                p["simulation"].update(leader_speed_mps=.2, step_xy_m=.08)
                w = launch(p)
                until(w, "HOVER_CHECK")
                tick(w, 4)
                event(w, "leader_step", direction="x+")
                tick(w)
                metrics = w.snapshot()["hover_status"]
                self.assertEqual(metrics["leader"]["stable_s"], 0)
                self.assertTrue(metrics["leader"]["reason"].startswith(reason))
                self.assertAlmostEqual(metrics["leader"]["speed_mps"], .2)
                self.assertAlmostEqual(metrics["leader"]["displacement_m"], .01)
                self.assertEqual(metrics["follower"]["stable_s"], .2)
                until(w, "NAVIGATING")
                self.assertAlmostEqual(w.leader.position_m.x, .08)

    def test_sample_age_limits_and_50ms_boundary(self):
        for gap, age, delay, reason in ((50, 50, 50, ""), (50, 200, 51, "SAMPLE_STALE"),
                                         (100, 60, 61, "FEEDBACK_STALE")):
            with self.subTest(reason=reason):
                p = scenario()
                p["hover"]["max_gap_ms"] = gap
                p["limits"]["feedback_age_ms"] = age
                p["simulation"]["feedback_delay_ms"] = delay
                w = launch(p)
                until(w, "HOVER_CHECK")
                tick(w, 4)
                self.assertEqual(w.snapshot()["hover_status"]["leader"]["reason"], reason)
                self.assertEqual(w.phase, "HOVER_CHECK" if reason else "NAVIGATING")
                if not reason:
                    self.assertEqual(w.trial.phase, "WAIT_FINAL_ARRIVAL")
                    until(w, "FINAL_HOLD")
                    self.assertEqual(w.trial.phase, "VISUAL_POSITION")

    def test_first_navigation_step_accepts_exact_position_and_wrapped_yaw_limits(self):
        # At 20 Hz the default step closes 15 mm and 1 degree. Use the
        # actual first synthetic sample, including its NED -> WORLD conversion.
        for x, z, yaw, target_yaw, inside in (
            (1.935, 1.5, 90, 90, True), (2.065, 1.5, 90, 90, True),
            (2, 1.455, 90, 90, True), (2, 1.545, 90, 90, True),
            (2, 1.5, -178.5, 175.5, True), (2, 1.5, 175.7, -178.3, True),
            (1.934999999, 1.5, 90, 90, False), (2, 1.545000001, 90, 90, False),
            (2, 1.5, -178.499999, 175.5, False),
        ):
            with self.subTest(x=x, z=z, yaw=yaw, target_yaw=target_yaw):
                p = scenario(yaw=True, xyz=False)
                p["points"][0]["yaw"] = target_yaw
                w = launch(p, follower=(x, 0, z, yaw))
                until(w, "NAVIGATING")
                tick(w)
                self.assertIs(w.final_arrival.reason != "OUTSIDE_TOLERANCE", inside)
                self.assertEqual(w.phase, "NAVIGATING")
                self.assertEqual(w.trial.phase, "WAIT_FINAL_ARRIVAL")
                until(w, "FINAL_HOLD")
                self.assertEqual(w.trial.phase, "VISUAL_YAW")

    def test_arrival_dwell_resets_and_82mm_cannot_start_vision(self):
        p = scenario(yaw=True)
        p["limits"]["arrival_dwell_s"] = .2
        p["vision"]["final_arrival"]["dwell_s"] = .1
        w = launch(p)
        until(w, "NAVIGATING")
        tick(w, 4)
        self.assertAlmostEqual(w.arrival_s, .15)
        w.child = replace(w.child, position_m=Vector3(2, 0, 1.418))
        tick(w)
        self.assertEqual(w.arrival_s, 0)
        self.assertEqual(w.trial.phase, "WAIT_FINAL_ARRIVAL")
        self.assertEqual(w.trial.position.offset_mm, (0., 0., 0.))
        until(w, "FINAL_HOLD")
        self.assertEqual(w.arrival_s, .2)
        self.assertEqual(w.trial.phase, "VISUAL_COMBINED")
        self.assertEqual(w.trial.position.status, "PRIMED")

    def test_invalid_values_do_not_partially_change_a_profile(self):
        w = NavigationFixture(None)
        before = w.snapshot()
        for group, key, value in (
            ("hover", "dwell_s", True), ("hover", "max_speed_mps", 0),
            ("hover", "max_displacement_m", None), ("hover", "max_gap_ms", 49.9),
            ("simulation", "step_yaw_deg", 181), ("simulation", "vision_delay_ms", -2),
            ("limits", "arrival_dwell_s", -.2), ("tag", "tag_id", 1.01),
            ("vision", "wait_s", -2), ("vision", "tracking_limit_m", 0),
            ("vision", "duration_s", 31), ("camera", "rpy_deg", [0, 0, 181]),
            ("position", "axes", [1, True, False]), ("position", "axes", [False]*3),
            ("position", "target_mm", [1, 2, -1]), ("position", "bias_mm", [1, 2]),
            ("position", "target_mode", "raw"), ("position", "max_rate_mm_s", 0),
            ("position", "deadband_mm", 4), ("position", "dwell_s", float("nan")),
        ):
            with self.subTest(group=group, key=key, value=value):
                p = scenario()
                scopes = dict(p, position=p["vision"]["position"], tag=p["aircraft"][p["follower"]]["tag"],
                              camera=p["aircraft"][p["leader"]]["camera"])
                scopes[group][key] = value
                with self.assertRaises(ValueError):
                    event(w, "start", profile=p)
                self.assertEqual(w.snapshot(), before)
        with self.assertRaises(ValueError):
            validate_profile(dict(scenario(), camera_device="/dev/no"))

    def test_parameters_are_locked_during_a_run(self):
        p = scenario()
        w = launch(p)
        p["hover"]["dwell_s"] = .15
        for name in ("save", "start"):
            with self.assertRaises(ValueError):
                event(w, name, profile=p)
        self.assertEqual(w.profile["hover"]["dwell_s"], .1)
        self.assertFalse(w.snapshot()["flight_commands_enabled"])


class FinalArrivalWorkbenchTests(unittest.TestCase):
    def test_a_hold_flag_without_valid_stability_evidence_cannot_start_either_trial(self):
        w = launch(scenario(yaw=True, xyz=False))
        until(w, "NAVIGATING")
        trial = RelativeVisualYawTrial(w.trial.params, tag_id=0, duration_s=15)
        now = w.steps*TICK_NS
        nominal = w._active_target()
        obs, _, _ = w.trial._observe(w.leader, w.child, nominal, now, True)
        for stamp in (None, -1, True, now+1, now):
            args = dict(now_ns=now, qualified_ns=stamp, within=True, tracking_error_m=0)
            trial.step(final_hold=True, observation=obs, **args)
            w.trial.step(leader=w.leader, child=w.child, nominal=nominal, visible=True, **args)
            expected = "VISUAL_YAW" if stamp == now else "WAIT_FINAL_ARRIVAL"
            self.assertEqual(trial.phase, expected)
            self.assertEqual(w.trial.phase, expected)

    def test_all_effective_channels_need_21_fresh_samples_after_a_long_freeze(self):
        for yaw, xyz, phase in ((True, False, "VISUAL_YAW"), (False, True, "VISUAL_POSITION"),
                                (True, True, "VISUAL_COMBINED")):
            with self.subTest(phase=phase):
                w = launch(scenario(yaw=yaw, xyz=xyz))
                until(w, "NAVIGATING")
                tick(w, 20)
                self.assertEqual(w.snapshot()["final_arrival"]["stable_s"], .95)
                event(w, "position_feedback", frozen=True)
                tick(w, 2)
                waiting = w.snapshot()["final_arrival"]
                self.assertTrue(waiting["feedback_frozen"])
                self.assertEqual(waiting["reason"], "WAIT_NEW_POSITION")
                self.assertEqual(waiting["samples"], 20)
                self.assertEqual(waiting["stable_s"], .95)
                event(w, "position_feedback", frozen=True)
                tick(w)
                self.assertEqual(w.final_arrival.reason, "SAMPLE_STALE")
                self.assertEqual(w.arrival_s, 0)
                tick(w, 225)
                self.assertIsNone(w.trial.arrived_ns)
                self.assertEqual(w.trial.phase, "WAIT_FINAL_ARRIVAL")
                self.assertEqual(w.trial.offset_deg, 0.)
                self.assertIsNone(w.takeover)
                event(w, "position_feedback", frozen=False)
                tick(w, 20)
                self.assertEqual(w.arrival_s, .95)
                self.assertEqual(w.phase, "NAVIGATING")
                tick(w)
                self.assertEqual(w.phase, "FINAL_HOLD")
                self.assertEqual(w.trial.phase, phase)
                self.assertEqual(w.trial.offset_deg, 0.)
                self.assertEqual(w.final_arrival.samples, 21)
                self.assertIsNone(w.snapshot()["final_arrival"])
                with self.assertRaises(ValueError):
                    event(w, "position_feedback", frozen=True)

    def test_short_excursion_even_if_next_tick_recovers_and_82mm_repeat(self):
        w = launch(scenario(yaw=True))
        until(w, "NAVIGATING")
        for mm in (-31, -82):
            tick(w, 20)
            self.assertIsNone(w.trial.arrived_ns)
            s = event(w, "simulated_drift", offset_mm=[0, 0, mm])
            self.assertEqual(s["final_arrival"]["reason"], "OUTSIDE_TOLERANCE")
            self.assertEqual(s["final_arrival"]["stable_s"], 0.)
            self.assertAlmostEqual(s["distance_m"], abs(mm)/1000)
            tick(w)
            self.assertEqual(w.trial.phase, "WAIT_FINAL_ARRIVAL")
            self.assertIsNone(w.trial.active_ns)
        until(w, "FINAL_HOLD")
        self.assertEqual(w.trial.phase, "VISUAL_COMBINED")

    def test_requalification_clears_old_delayed_tag_and_preserves_wait_start(self):
        p = scenario(yaw=True)
        p["simulation"]["vision_delay_ms"] = 100
        w = launch(p)
        until(w, "FINAL_HOLD")
        original = w.trial.arrived_ns
        self.assertEqual(len(w.trial.frames), 1)
        event(w, "simulated_drift", offset_mm=[0, 0, -82])
        tick(w)
        self.assertFalse(w.trial.frames)
        self.assertIsNone(w.final_arrival.qualified_ns)
        tick(w, 20)
        self.assertIsNone(w.trial.active_ns)
        while w.final_arrival.qualified_ns is None and w.steps*TICK_NS-original < 2_000_000_000:
            tick(w)
        self.assertEqual(w.final_arrival.qualified_ns, w.steps*TICK_NS)
        self.assertEqual(w.trial.arrived_ns, original)
        tick(w)
        self.assertEqual(w.trial.phase, "WAIT_VISUAL_TARGET")
        tick(w)
        self.assertEqual(w.trial.phase, "VISUAL_COMBINED")
        self.assertEqual(w.trial.last_capture_ns, w.final_arrival.qualified_ns)
        self.assertEqual(w.trial.last_receipt_ns, w.final_arrival.qualified_ns + 100_000_000)
        self.assertEqual(w.trial.offset_deg, 0)

    def test_frozen_sample_cannot_activate_on_tag_return_or_extend_wait(self):
        p = scenario(yaw=True)
        p["vision"]["wait_s"] = .4
        w = launch(p)
        until(w, "NAVIGATING")
        event(w, "tag", visible=False)
        until(w, "FINAL_HOLD")
        event(w, "position_feedback", frozen=True)
        event(w, "tag", visible=True)
        tick(w, 7)
        self.assertIsNone(w.trial.active_ns)
        self.assertEqual(w.trial.phase, "WAIT_VISUAL_TARGET")
        self.assertEqual(w.snapshot()["final_arrival"]["reason"], "SAMPLE_STALE")
        tick(w)
        self.assertEqual(w.phase, "TAKEOVER_HOLD")
        self.assertEqual(w.trial.reason, "VISION_WAIT_TIMEOUT_TAKEOVER")
        self.assertIsNone(w.snapshot()["final_arrival"])
        with self.assertRaises(ValueError):
            event(w, "position_feedback", frozen=False)
        self.assertEqual(event(w, "reset")["phase"], "PLANNING")
        self.assertIsNone(w.frozen_sample_ns)

    def test_pending_window_is_not_inherited_by_an_identical_appended_point(self):
        p = scenario(yaw=True)
        w = launch(p)
        until(w, "NAVIGATING")
        tick(w, 20)
        event(w, "pause")
        before = w.snapshot()
        tick(w, 200)
        self.assertEqual(w.snapshot(), before)
        with self.assertRaises(ValueError):
            event(w, "position_feedback", frozen=True)
        points = [*p["points"], dict(p["points"][0], name="同位置追加")]
        s = event(w, "future", active=0, points=points)
        self.assertIsNone(s["final_arrival"])
        event(w, "resume")
        tick(w)
        self.assertEqual(w.index, 1)
        self.assertEqual(w.snapshot()["final_arrival"]["samples"], 0)
        tick(w, 20)
        self.assertEqual(w.trial.phase, "WAIT_FINAL_ARRIVAL")
        tick(w)
        self.assertEqual(w.trial.phase, "VISUAL_COMBINED")

    def test_old_draft_upgrades_in_memory_and_invalid_gate_is_rejected(self):
        p = legacy_scenario(yaw=True)
        expected = p["vision"].pop("final_arrival")
        loaded = validate_profile(p)
        self.assertNotIn("final_arrival", p["vision"])
        self.assertEqual(loaded["vision"]["final_arrival"], expected)
        self.assertEqual(loaded["limits"]["arrival_dwell_s"], 0.)
        for key, v in (("max_gap_ms", 49.9), ("dwell_s", 0), ("max_relative_speed_mps", False),
                       ("max_relative_yaw_rate_deg_s", float("nan")), ("unknown", 1)):
            with self.subTest(key=key), self.assertRaises(ValueError):
                loaded["vision"]["final_arrival"] = dict(expected, **{key:v})
                validate_profile(loaded)

    def test_no_channel_or_held_axes_preserve_ordinary_arrival(self):
        for yaw, xyz in ((False,False), (True,False), (False,True), (True,True)):
            p = scenario(yaw=yaw, xyz=xyz)
            p["points"][0].update(x="hold", y="hold", z="hold", yaw="hold")
            w = launch(p)
            until(w, "NAVIGATING")
            self.assertIsNone(w.snapshot()["final_arrival"])
            tick(w)
            self.assertEqual(w.phase, "FINAL_HOLD")
            if w.trial:
                self.assertIn(w.trial.phase, ("YAW_HELD", "AXES_HELD"))
                self.assertIsNone(w.trial.arrived_ns)


class YawDirectionWorkbenchTests(unittest.TestCase):
    def test_legacy_profile_does_not_copy_controller_sign_into_camera(self):
        p = legacy_scenario(yaw=True, xyz=False)
        p["vision"]["parameters"]["sign"] = 1
        del p["vision"]["sensor_sign"]
        upgraded = validate_profile(p)
        self.assertNotIn("sensor_sign", p["vision"])
        self.assertEqual(vision_for_pair(upgraded)["sensor_sign"], -1)
        self.assertEqual(upgraded["vision"]["parameters"], p["vision"]["parameters"])
        for invalid in (True, False, None, 0, 1., 2, "-1"):
            p["vision"]["sensor_sign"] = invalid
            with self.assertRaises(ValueError):
                validate_profile(p)

    def test_same_pose_same_raw_sensor_error_for_both_controller_signs(self):
        # The follower faces 95° in WORLD, 5° beyond the nominal heading.
        # A controller change must not change the board's observation.
        for camera, raw in ((-1, 3), (1, 13)):
            for control in (-1, 1):
                p = scenario(yaw=True, xyz=False)
                set_camera(p, sensor_sign=camera)
                p["vision"]["parameters"]["sign"] = control
                w = launch(p)
                until(w, "FINAL_HOLD")
                measured = replace(w.child, yaw_rad=math.radians(95))
                obs, _, _ = w.trial._observe(w.leader, measured, w._active_target(),
                                             (w.steps+1)*TICK_NS, True)
                self.assertAlmostEqual(obs.sample.yaw_error_deg, raw)

    @patch("tests.synthetic_navigation.EXAMPLE_FRAME", CoordinateTransform(math.radians(37), Vector3(0,0,0)))
    def test_sign_matrix_physical_feedback_and_px4_goal_with_nonzero_transform(self):
        for camera in (-1, 1):
            for control in (-1, 1):
                for error in (-8, 8):
                    with self.subTest(camera=camera, control=control, error=error):
                        p = scenario(yaw=True, xyz=False)
                        set_camera(p, sensor_sign=camera)
                        p["vision"]["error_deg"] = error
                        p["vision"]["parameters"]["sign"] = control
                        w = launch(p)
                        first = until(w, "FINAL_HOLD")
                        v = first["vision"]
                        self.assertEqual(v["offset_deg"], 0)
                        self.assertAlmostEqual(v["error_deg"], error)
                        self.assertAlmostEqual(v["signed_error_deg"], control*error)
                        self.assertAlmostEqual(v["filtered_error_deg"], control*error)
                        self.assertAlmostEqual(first["effective_target_px4_yaw_deg"], -53)
                        tick(w)
                        second = w.snapshot()
                        correction = -control*math.copysign(.25, error)
                        self.assertAlmostEqual(second["vision"]["offset_deg"], correction)
                        self.assertAlmostEqual(second["effective_target"]["yaw"], 90+correction)
                        self.assertAlmostEqual(second["effective_target_px4_yaw_deg"], -53-correction)
                        tick(w, 99 if control == camera else 78)
                        v = w.snapshot()["vision"]
                        self.assertEqual(v["phase"], "VISUAL_YAW")
                        self.assertAlmostEqual(v["error_deg"], error+camera*v["offset_deg"])
                        self.assertEqual(w.child.position_m, Vector3(2, 0, 1.5))
                        if control == camera:
                            self.assertLess(abs(v["error_deg"]), .5)
                            self.assertIsNone(v["yaw_limit"])
                        else:
                            self.assertAlmostEqual(abs(v["error_deg"]), 23.)
                            self.assertAlmostEqual(abs(v["offset_deg"]), 15.)
                            self.assertEqual(v["yaw_limit"]["no_progress_s"], .95)
                            tick(w)
                            locked = w.snapshot()
                            self.assertEqual(locked["phase"], "TAKEOVER_HOLD")
                            self.assertEqual(locked["vision"]["reason"], "YAW_SATURATION_TAKEOVER")
                            limit = locked["vision"]["yaw_limit"]
                            self.assertEqual((limit["no_progress_s"], limit["samples"]), (1., 21))
                            self.assertAlmostEqual(limit["raw_error_deg"], math.copysign(23., error))
                            self.assertIsNone(locked["vision"]["signed_error_deg"])
                            self.assertAlmostEqual(locked["effective_target_px4_yaw_deg"], -53-v["offset_deg"])
                            tick(w, 20)
                            self.assertEqual(w.snapshot()["vision"]["yaw_limit"], limit)
                            self.assertEqual(w.snapshot()["vision"]["offset_deg"], v["offset_deg"])

    def test_relative_motion_wrap_and_delay_use_geometry_at_capture(self):
        p = scenario(yaw=True, xyz=False)
        w = launch(p)
        camera = SyntheticVision(vision_for_pair(p), 100)
        point = p["points"][-1]
        camera.reset_for_next(point)
        # Mother turns +5° across the wrap, child turns with her, then
        # mother alone turns +5°. Relative errors are +5°, +5°, 0°.
        poses = [(177,-88), (-178,-83), (-173,-83), (-173,-83), (-173,-83)]
        readings = []
        for i, (mother, child) in enumerate(poses, 1):
            leader = replace(w.leader, yaw_rad=math.radians(mother))
            follower = replace(w.child, yaw_rad=math.radians(child))
            nominal = resolve_target(leader, follower, point)
            obs, _, _ = camera._observe(leader, follower, nominal, i*TICK_NS, True)
            if obs:
                readings.append(round(obs.sample.yaw_error_deg, 8))
                self.assertEqual(obs.age_ms, 100)
        self.assertEqual(readings, [3., 3., 8.])

    def test_exact_half_turn_waits_before_activation_and_latches_after_it(self):
        p = scenario(yaw=True, xyz=False)
        p["vision"]["error_deg"] = 0
        w = launch(p)
        point = p["points"][-1]
        nominal = resolve_target(w.leader, w.child, point)
        camera = SyntheticVision(vision_for_pair(p), 0)
        camera.reset_for_next(point)
        real = RelativeVisualYawTrial(camera.params, tag_id=0, duration_s=15)
        # Opposite headings give an ambiguous raw error. Exercise both
        # endpoint encodings on the board side, and geometry on the UI side.
        cases = ((-90, 180, "WAIT_VISUAL_TARGET", 0),
                 (82, 8, "VISUAL_YAW", 0),
                 (82, 8, "VISUAL_YAW", .25),
                 (-90, -180, "TAKEOVER_HOLD", .25),
                 (82, 8, "TAKEOVER_HOLD", .25))
        for i, (heading, raw, phase, offset) in enumerate(cases, 1):
            now = i*TICK_NS
            child = replace(nominal, yaw_rad=math.radians(heading))
            sample = VisionTarget(i, now, 0, (0, 0, 1), 0, raw, raw, False)
            obs = VisionObservation(now, True, sample, now, 1, "", timing=FrameTiming.simulated(now))
            common = dict(within=True, tracking_error_m=0, qualified_ns=TICK_NS, now_ns=now)
            real.step(final_hold=True, observation=obs, **common)
            camera.step(leader=w.leader, child=child, nominal=nominal, visible=True, **common)
            self.assertEqual(camera.phase, phase)
            self.assertEqual((camera.phase, camera.reason), (real.phase, real.reason))
            self.assertAlmostEqual(camera.offset_deg, offset)
            self.assertAlmostEqual(real.offset_deg, offset)
            if abs(raw) == 180:
                self.assertEqual(camera.issue, "INVALID_YAW")
                self.assertIsNone(camera.preview.signed_error_deg)
        self.assertEqual(real.takeover_detail, "INVALID_YAW")

    def test_world_heading_wrap_and_takeover_do_not_reapply_offset(self):
        p = scenario(yaw=True, xyz=False)
        p["points"][-1]["yaw"] = 179.9
        w = launch(p, follower=(2, 0, 1.5, 179.9))
        until(w, "FINAL_HOLD")
        tick(w)
        active = w.snapshot()
        self.assertAlmostEqual(active["effective_target"]["yaw"], -179.85)
        self.assertAlmostEqual(active["effective_target_px4_yaw_deg"], 179.85)
        tick(w)
        self.assertAlmostEqual(w.trial.error_deg, 7.75)
        locked = event(w, "tag", visible=False)
        self.assertAlmostEqual(locked["effective_target"]["yaw"], -179.85)
        self.assertAlmostEqual(locked["effective_target_px4_yaw_deg"], 179.85)
        self.assertEqual(locked["vision"]["offset_deg"], .5)
        self.assertIsNone(locked["vision"]["signed_error_deg"])
        event(w, "leader_step", direction="yaw+")
        tick(w, 20)
        self.assertEqual(w.snapshot()["effective_target_px4_yaw_deg"], locked["effective_target_px4_yaw_deg"])
        self.assertIsNone(event(w, "pilot_takeover")["effective_target_px4_yaw_deg"])


class YawLimitWorkbenchTests(unittest.TestCase):
    def before_trip(self, *, xyz=False, duration=15):
        p = scenario(yaw=True, xyz=xyz)
        p["vision"]["parameters"]["sign"] = 1
        p["vision"]["duration_s"] = duration
        w = launch(p)
        until(w, "FINAL_HOLD")
        tick(w, 59)
        self.assertIsNone(w.snapshot()["vision"]["yaw_limit"])
        tick(w, 20)
        self.assertEqual(w.snapshot()["vision"]["yaw_limit"]["no_progress_s"], .95)
        return w

    def test_combined_last_good_pose_locked_before_leader_step_and_no_auto_resume(self):
        w = self.before_trip(xyz=True)
        prev = w.snapshot()
        self.assertTrue(prev["vision"]["position"]["aligned"])
        event(w, "leader_step", direction="x+")
        tick(w)
        hold = w.snapshot()
        v = hold["vision"]
        self.assertEqual((hold["phase"], v["reason"]), ("TAKEOVER_HOLD", "YAW_SATURATION_TAKEOVER"))
        self.assertEqual(v["position"]["status"], "FROZEN")
        self.assertEqual(v["position"]["offset_mm"], prev["vision"]["position"]["offset_mm"])
        self.assertEqual(v["issue"], "")
        self.assertEqual(v["age_ms"], 0)
        self.assertEqual(v["offset_deg"], -15)
        self.assertTrue(v["yaw_limit"]["tripped"])
        self.assertIsNone(v["filtered_error_deg"])
        self.assertNotEqual(hold["leader"], prev["leader"])
        self.assertEqual(hold["follower"], prev["follower"])
        self.assertEqual(hold["effective_target"], prev["follower"])
        self.assertEqual(hold["takeover"]["remaining_s"], 10.)
        event(w, "tag", visible=False)
        event(w, "tag", visible=True)
        event(w, "leader_step", direction="yaw+")
        tick(w, 30)
        moved = w.snapshot()
        self.assertEqual(moved["vision"], v)
        self.assertEqual(moved["effective_target"], prev["follower"])
        self.assertEqual(moved["takeover"]["remaining_s"], 8.5)
        with self.assertRaises(ValueError):
            event(w, "future", active=0, points=[])
        self.assertIsNone(event(w, "pilot_takeover")["effective_target"])
        self.assertIsNone(event(w, "reset")["vision"])

    def test_fault_precedence_and_timeout(self):
        for interrupt, expected in (("tag", "VISION_LOST_TAKEOVER"),
                                    ("expired_frame", "VISION_LOST_TAKEOVER"),
                                    ("simulated_drift", "POSITION_TRACKING_DEVIATION_TAKEOVER"),
                                    ("duration", "TRIAL_DURATION_TAKEOVER")):
            with self.subTest(interrupt=interrupt):
                w = self.before_trip(duration=4 if interrupt == "duration" else 15)
                if interrupt == "duration":
                    tick(w)
                else:
                    event(w, interrupt, visible=False, offset_mm=[0, 0, -201])
                self.assertEqual(w.trial.reason, expected)
                self.assertIsNone(w.trial.preview.limit)
        w = self.before_trip()
        tick(w)
        limit = w.snapshot()["vision"]["yaw_limit"]
        tick(w, 200)
        state = w.snapshot()
        self.assertEqual(state["phase"], "TAKEOVER_TIMEOUT")
        self.assertIsNone(state["effective_target"])
        self.assertEqual(state["vision"]["yaw_limit"], limit)

    def test_correct_sign_insufficient_authority_and_delayed_transient(self):
        for delay in (0, 175, 200):
            p = scenario(yaw=True, xyz=False)
            p["vision"]["error_deg"] = 30
            p["simulation"]["vision_delay_ms"] = delay
            w = launch(p)
            locked = until(w, "TAKEOVER_HOLD")
            v = locked["vision"]
            self.assertEqual(v["reason"], "YAW_SATURATION_TAKEOVER")
            self.assertTrue(v["visible"])
            self.assertEqual(v["offset_deg"], 15)
            self.assertAlmostEqual(v["yaw_limit"]["raw_error_deg"], 15)
            self.assertEqual(v["yaw_limit"]["no_progress_s"], 1.)
            self.assertEqual(v["age_ms"], 200 if delay else 0)
            # The synthetic sensor only sees the final reduction after delivery.
            self.assertAlmostEqual(v["active_s"], 4.3 if delay else 4.1)

    def test_exact_deadband_at_either_stop_includes_world_yaw_roundoff(self):
        for sign in (-1, 1):
            for excess in (0., .0001):
                with self.subTest(sign=sign, excess=excess):
                    p = scenario(yaw=True, xyz=False)
                    p["vision"]["error_deg"] = sign*(15.5+excess)
                    w = launch(p)
                    until(w, "FINAL_HOLD")
                    tick(w, 150)
                    self.assertEqual(w.trial.offset_deg, sign*15)
                    if excess:
                        self.assertEqual(w.trial.reason, "YAW_SATURATION_TAKEOVER")
                    else:
                        self.assertEqual(w.trial.phase, "VISUAL_YAW")
                        self.assertAlmostEqual(w.trial.error_deg, sign*.5)
                        self.assertIsNone(w.trial.preview.limit)

    def test_pause_and_new_last_point_do_not_inherit_an_expiring_window(self):
        w = self.before_trip()
        paused = event(w, "pause")
        tick(w, 100)
        self.assertEqual(w.snapshot(), paused)
        points = w.profile["points"]
        edited = event(w, "future", active=0, points=points+[dict(points[0], name="末点二")])
        self.assertEqual(edited["vision"]["phase"], "WAIT_NEXT_WAYPOINT")
        self.assertIsNone(edited["vision"]["yaw_limit"])
        event(w, "resume")
        tick(w)
        fresh = until(w, "FINAL_HOLD")
        self.assertEqual(fresh["active"], 1)
        self.assertIsNone(fresh["vision"]["yaw_limit"])
        self.assertEqual(fresh["vision"]["offset_deg"], 0)
        tick(w, 60)
        self.assertEqual(w.snapshot()["vision"]["yaw_limit"]["samples"], 1)

    def test_live_edit_cannot_hide_saturation_or_higher_priority_duration(self):
        for duration, reason in ((4, "TRIAL_DURATION_TAKEOVER"), (15, "YAW_SATURATION_TAKEOVER")):
            with self.subTest(duration=duration):
                w = self.before_trip(xyz=True, duration=duration)
                before = w.snapshot()
                points = before["profile"]["points"]
                event(w, "future", active=0, points=points+[dict(points[0], name="追加")])
                self.assertEqual(w.trial.preview.limit.samples, 20)
                tick(w)
                s = w.snapshot()
                self.assertEqual(s["vision"]["reason"], reason)
                self.assertTrue(s["takeover"]["edit_rejected"])
                self.assertEqual(s["profile"], before["profile"])
                self.assertEqual(s["effective_target"], before["follower"])
                self.assertEqual(s["vision"]["position"]["offset_mm"], before["vision"]["position"]["offset_mm"])
                if duration == 15:
                    self.assertTrue(s["vision"]["yaw_limit"]["tripped"])
                else:
                    self.assertIsNone(s["vision"]["yaw_limit"])


class WaypointPriorityTests(unittest.TestCase):
    @staticmethod
    def running(**channels):
        w = launch(scenario(**channels))
        until(w, "FINAL_HOLD")
        tick(w, 10)
        return w

    @staticmethod
    def tail(w):
        points = w.profile["points"]
        return points+[dict(points[0], name="新末点", z=.9)]

    def test_both_event_orders_protect_all_visual_channels(self):
        for yaw, xyz in ((True, False), (False, True), (True, True)):
            for cause in ("tag", "expired_frame", "simulated_drift"):
                for edit_first in (False, True):
                    with self.subTest(yaw=yaw, xyz=xyz, cause=cause, edit_first=edit_first):
                        w = self.running(yaw=yaw, xyz=xyz)
                        original = w.snapshot()
                        data = dict(revision=w.revision, base=w.edit_base())
                        edit = dict(data, points=self.tail(w), active=0)
                        if edit_first:
                            pending = w.action("future", edit)
                            self.assertTrue(pending["waypoint_edit_pending"])
                            self.assertEqual(pending["profile"], original["profile"])
                            self.assertEqual(pending["base"], original["base"])
                            self.assertEqual(pending["vision"], original["vision"])
                        result = w.action(cause, dict(data, visible=False, offset_mm=[0, 0, -201]))
                        with self.assertRaises(ValueError):
                            w.action("future", edit)
                        self.assertEqual(result["phase"], "TAKEOVER_HOLD")
                        self.assertFalse(result["waypoint_edit_pending"])
                        self.assertEqual(result["takeover"]["edit_rejected"], edit_first)
                        self.assertEqual(result["takeover"]["pose"], result["follower"])
                        expected = ("POSITION_TRACKING_DEVIATION_TAKEOVER" if cause == "simulated_drift"
                                    else "VISION_LOST_TAKEOVER")
                        self.assertEqual(result["vision"]["reason"], expected)
                        event(w, "leader_step", direction="yaw+")
                        event(w, "tag", visible=True)
                        tick(w, 4)
                        s = w.snapshot()
                        self.assertEqual(s["profile"], original["profile"])
                        self.assertEqual(s["active"], 0)
                        self.assertEqual(s["effective_target"], result["follower"])
                        self.assertEqual(s["vision"]["offset_deg"], original["vision"]["offset_deg"])
                        if xyz:
                            self.assertEqual(s["vision"]["position"]["offset_mm"],
                                             original["vision"]["position"]["offset_mm"])

    def test_pending_edit_cannot_discard_a_delayed_wrong_tag_or_wait_deadline(self):
        for waiting in (True, False):
            with self.subTest(waiting=waiting):
                p = scenario(yaw=True)
                p["simulation"]["vision_delay_ms"] = 50
                w = launch(p)
                if waiting:
                    until(w, "NAVIGATING")
                    event(w, "tag", visible=False)
                until(w, "FINAL_HOLD")
                if waiting:
                    tick(w, round(w.trial.config["wait_s"]*1e9/TICK_NS)-1)
                else:
                    tick(w, 5)
                    frame, target = w.trial.frames.popleft()
                    w.trial.frames.append((replace(frame, tag_id=1234), target))
                previous = w.snapshot()
                event(w, "future", active=0, points=self.tail(w))
                event(w, "leader_step", direction="z+")
                tick(w)
                s = w.snapshot()
                self.assertEqual(s["phase"], "TAKEOVER_HOLD")
                self.assertEqual(s["vision"]["reason"],
                                 "VISION_WAIT_TIMEOUT_TAKEOVER" if waiting else "VISION_LOST_TAKEOVER")
                if not waiting:
                    self.assertEqual(s["vision"]["issue"], "WRONG_TAG")
                self.assertEqual(s["profile"], previous["profile"])
                self.assertEqual(s["effective_target"], previous["follower"])
                self.assertTrue(s["takeover"]["edit_rejected"])

    def test_measured_arrival_and_tracking_have_different_boundaries_during_edit(self):
        for mm in (30, 31, 82, 200, 201):
            for edit_first in (True, False):
                with self.subTest(mm=mm, edit_first=edit_first):
                    w = self.running(yaw=True, xyz=False)
                    original = w.snapshot()
                    points = self.tail(w)
                    if edit_first:
                        event(w, "future", active=0, points=points)
                    measured = event(w, "simulated_drift", offset_mm=[0, 0, -mm])
                    self.assertIs(measured["visual_hold_within"], None if mm > 200 else mm <= 30)
                    if not edit_first:
                        if mm == 30:
                            event(w, "future", active=0, points=points)
                        else:
                            with self.assertRaisesRegex(ValueError, "接管" if mm > 200 else "到达容差"):
                                event(w, "future", active=0, points=points)
                    tick(w)
                    s = w.snapshot()
                    self.assertFalse(s["waypoint_edit_pending"])
                    if mm == 30:
                        self.assertEqual(s["profile"]["points"], points)
                        self.assertEqual(s["active"], 1)
                        continue
                    self.assertEqual(s["profile"], original["profile"])
                    self.assertEqual(s["active"], 0)
                    if mm == 201:
                        self.assertEqual(s["vision"]["reason"], "POSITION_TRACKING_DEVIATION_TAKEOVER")
                        self.assertFalse(s["waypoint_edit_error"])
                        continue
                    self.assertEqual(bool(s["waypoint_edit_error"]), edit_first)
                    self.assertEqual(s["vision"]["phase"], "VISUAL_YAW")
                    self.assertGreater(s["vision"]["offset_deg"], original["vision"]["offset_deg"])
                    self.assertIsNone(s["takeover"])
                    # Even 31 mm must be judged before the ideal simulated move.
                    tick(w, 30)
                    self.assertEqual(w.profile, original["profile"])
                    self.assertTrue(w.snapshot()["visual_hold_within"])
                    retry = event(w, "future", active=0, points=points)
                    self.assertTrue(retry["waypoint_edit_pending"])
                    self.assertFalse(retry["waypoint_edit_error"])
                    tick(w)
                    self.assertEqual(w.index, 1)

    def test_drift_cannot_bypass_expiry_or_be_hidden_by_pausing(self):
        for paused in (True, False):
            with self.subTest(paused=paused):
                w = self.running(yaw=True)
                if not paused:
                    event(w, "future", active=0, points=self.tail(w))
                event(w, "simulated_drift", offset_mm=[0, 0, -82])
                if paused:
                    old = event(w, "pause")
                    with self.assertRaisesRegex(ValueError, "到达容差"):
                        event(w, "future", active=0, points=self.tail(w))
                    self.assertEqual(w.snapshot(), old)
                else:
                    event(w, "expired_frame")
                    tick(w)
                    s = w.snapshot()
                    self.assertEqual(s["vision"]["reason"], "VISION_LOST_TAKEOVER")
                    self.assertTrue(s["takeover"]["edit_rejected"])
                    self.assertFalse(s["waypoint_edit_error"])
                self.assertEqual(len(w.profile["points"]), 1)

    def test_clean_live_edit_keeps_one_owner_and_reprimes_the_new_final(self):
        w = self.running(yaw=True)
        points = self.tail(w)
        before = w.snapshot()
        request = dict(points=points, active=0, base=w.edit_base(), revision=w.revision)
        pending = w.action("future", request)
        points[-1]["z"] = 50
        with self.assertRaises(ValueError):
            w.action("future", request)
        self.assertEqual(w.snapshot(), pending)
        tick(w)
        self.assertEqual(w.revision, before["revision"]+1)
        self.assertFalse(w.snapshot()["waypoint_edit_pending"])
        self.assertEqual(w.index, 1)
        self.assertEqual(w.profile["points"][-1]["z"], .9)
        self.assertEqual(w.trial.phase, "WAIT_FINAL_ARRIVAL")
        self.assertEqual(w.trial.offset_deg, 0)
        self.assertEqual(w.trial.position.offset_mm, (0, 0, 0))
        with self.assertRaises(ValueError):
            w.action("future", request)
        fresh = until(w, "FINAL_HOLD")
        self.assertEqual(fresh["vision"]["phase"], "VISUAL_COMBINED")
        self.assertEqual(fresh["vision"]["offset_deg"], 0)
        self.assertEqual(fresh["vision"]["position"]["status"], "PRIMED")

    def test_pause_during_pending_check_or_ending_rehearsal_cannot_force_commit(self):
        for action in ("resume", "reset"):
            with self.subTest(action=action):
                w = self.running(yaw=True)
                original = w.snapshot()["profile"]
                event(w, "future", active=0, points=self.tail(w))
                paused = event(w, "pause")
                tick(w, 20)
                self.assertEqual(w.snapshot(), paused)
                self.assertTrue(paused["waypoint_edit_pending"])
                event(w, action)
                if action == "resume":
                    event(w, "tag", visible=False)
                    self.assertEqual(w.phase, "TAKEOVER_HOLD")
                tick(w)
                self.assertEqual(w.profile, original)
                self.assertFalse(w.snapshot()["waypoint_edit_pending"])


class CaptureAgeWorkbenchTests(unittest.TestCase):
    def test_delivery_and_local_wait_share_one_budget_for_yaw_and_xyz(self):
        for delay, wait, max_age, active in ((175, 25, 200, True), (175, 25, 199, False),
                                             (200, 0, 200, True), (201, 49, 200, False),
                                             (300, 0, 200, False)):
            with self.subTest(delay=delay, limit=max_age):
                p = scenario(yaw=True)
                p["simulation"]["vision_delay_ms"] = delay
                p["vision"]["parameters"]["max_age_ms"] = max_age
                w = launch(p)
                until(w, "FINAL_HOLD")
                tick(w, (delay+wait)//50)
                v = w.snapshot()["vision"]
                self.assertEqual((v["delivery_ms"], v["rx_age_ms"], v["age_ms"]),
                                 (delay, wait, delay+wait))
                self.assertEqual((v["offset_deg"], v["position"]["offset_mm"]), (0, (0, 0, 0)))
                if active:
                    self.assertEqual(v["phase"], "VISUAL_COMBINED")
                    self.assertEqual(v["reason"], "PRIMED_NO_INTEGRATION")
                    tick(w)
                    self.assertNotEqual(w.trial.offset_deg, 0)
                    self.assertNotEqual(w.trial.position.offset_mm, (0, 0, 0))
                else:
                    self.assertEqual((v["phase"], v["issue"]), ("WAIT_VISUAL_TARGET", "STALE_CAPTURE"))
                    tick(w, round(w.trial.config["wait_s"]*1e9/TICK_NS))
                    self.assertEqual(w.phase, "TAKEOVER_HOLD")
                    self.assertEqual(w.trial.reason, "VISION_WAIT_TIMEOUT_TAKEOVER")
                    self.assertIsNone(w.trial.active_ns)
                    self.assertEqual(w.trial.offset_deg, 0)
                    self.assertEqual(w.trial.position.offset_mm, (0, 0, 0))

    def test_late_delivery_waits_before_activation_and_only_fresh_frame_primes(self):
        p = scenario(yaw=True)
        p["simulation"]["vision_delay_ms"] = 100
        w = launch(p)
        until(w, "FINAL_HOLD")
        start = w.trial.arrived_ns
        v = event(w, "expired_frame")["vision"]
        self.assertEqual((v["phase"], v["reason"]), ("WAIT_VISUAL_TARGET", "STALE_CAPTURE"))
        self.assertEqual((v["age_ms"], v["rx_age_ms"]), (300, 0))
        self.assertIsNone(w.trial.active_ns)
        self.assertEqual(w.trial.arrived_ns, start)
        tick(w, 2)
        self.assertEqual(w.trial.reason, "PRIMED_NO_INTEGRATION")
        self.assertEqual(w.trial.offset_deg, 0)
        self.assertEqual(w.trial.position.status, "PRIMED")

    def test_late_delivery_locks_pose_and_offsets_in_all_active_modes(self):
        for yaw, xyz in ((True, False), (False, True), (True, True)):
            with self.subTest(yaw=yaw, xyz=xyz):
                w = launch(scenario(yaw=yaw, xyz=xyz))
                until(w, "FINAL_HOLD")
                tick(w, 10)
                before = w.snapshot()
                hold = event(w, "expired_frame")
                v = hold["vision"]
                self.assertEqual((v["phase"], v["reason"], v["issue"]),
                                 ("TAKEOVER_HOLD", "VISION_LOST_TAKEOVER", "STALE_CAPTURE"))
                self.assertEqual((v["delivery_ms"], v["rx_age_ms"], v["age_ms"]), (300, 0, 300))
                self.assertEqual(v["offset_deg"], before["vision"]["offset_deg"])
                if xyz:
                    self.assertEqual(v["position"]["offset_mm"], before["vision"]["position"]["offset_mm"])
                event(w, "leader_step", direction="yaw+")
                event(w, "tag", visible=False)
                event(w, "tag", visible=True)
                tick(w, 10)
                after = w.snapshot()
                self.assertEqual(after["vision"], v)
                self.assertEqual(after["follower"], before["follower"])
                self.assertEqual(after["effective_target"], before["follower"])
                with self.assertRaises(ValueError):
                    event(w, "expired_frame")

    def test_expired_frame_button_cannot_inject_a_valid_or_out_of_phase_sample(self):
        p = scenario(yaw=True)
        p["vision"]["parameters"]["max_age_ms"] = 300
        w = launch(p)
        with self.assertRaises(ValueError):
            event(w, "expired_frame")
        until(w, "FINAL_HOLD")
        before = w.snapshot()
        with self.assertRaises(ValueError):
            event(w, "expired_frame")
        self.assertEqual(w.snapshot(), before)

    def test_delayed_pre_drift_frames_cannot_restore_alignment_after_82mm(self):
        p = scenario(yaw=True)
        p["simulation"]["vision_delay_ms"] = 200
        p["vision"]["position"].update(bias_mm=[0, 0, 0], dwell_s=.1)
        w = launch(p)
        until(w, "FINAL_HOLD")
        tick(w, 12)
        self.assertTrue(w.trial.position.aligned)
        event(w, "simulated_drift", offset_mm=[0, 0, -82])
        prior = w.trial.offset_deg, w.trial.position.offset_mm
        for _ in range(4):
            tick(w)
            self.assertEqual(w.trial.reason, "WAIT_POST_DISTURBANCE")
            self.assertFalse(w.trial.position.aligned)
            self.assertEqual(w.trial.position.stable_s, 0)
            self.assertEqual((w.trial.offset_deg, w.trial.position.offset_mm), prior)
        tick(w)
        self.assertEqual(w.trial.position.status, "PRIMED")
        self.assertGreater(w.trial.position.error_norm_mm, 60)
        self.assertFalse(w.trial.position.aligned)


class CameraTests(unittest.TestCase):
    def test_optical_basis_and_inverse_for_nonzero_angles(self):
        c = SyntheticCamera(position_defaults())
        self.assertEqual(c.to_body((20, -10, 30)), (30, -20, 10))
        self.assertEqual(c.to_camera((2000, 20, 500)), (-20, -500, 2000))
        for angles, expected in (([0, 0, 90], (0, 1, 0)), ([0, 90, 0], (0, 0, 1))):
            c = SyntheticCamera(dict(position_defaults(), camera_rpy_deg=angles))
            for a, b in zip(c.to_body((0, 0, 1)), expected):
                self.assertAlmostEqual(a, b)
        for angles in ([23, -37, 106], [90, 90, -90], [-14, 18, -179]):
            c = SyntheticCamera(dict(position_defaults(), camera_rpy_deg=angles))
            a = (370, 20, -331)
            for left, right in zip(c.to_body(c.to_camera(a)), a):
                self.assertAlmostEqual(left, right)

    def test_translation_and_tag_drop_only_applied_to_points(self):
        p = scenario()
        set_camera(p, offset_mm=[100, -30, 50])
        tag = p["aircraft"][p["follower"]]["tag"]
        tag["below_mm"] = 80
        p["vision"]["position"]["bias_mm"] = [1, 2, 3]
        s = until(launch(p), "FINAL_HOLD")
        v = s["vision"]["position"]
        self.assertEqual(v["target_mm"], (-30, -370, 1900))
        self.assertEqual(v["measured_mm"], (-29, -368, 1903))
        self.assertEqual(v["error_mm"], (3, -1, -2))

    def test_first_duplicate_and_out_of_order_samples_do_not_integrate(self):
        x = VisualPositionPreview(position_defaults(), [True]*3)
        for ns in (100_000_000, 100_000_000, 40_000_000):
            x.update((20., -10., 2030.), (0., 0., 2000.), ns, 200)
            self.assertEqual(x.offset_mm, (0., 0., 0.))
        x.update((20., -10., 2030.), (0., 0., 2000.), 150_000_000, 200)
        self.assertAlmostEqual(math.hypot(*x.offset_mm), 1.5)
        keep = x.offset_mm
        x.update((20., -10., 2030.), (0., 0., 2000.), 400_000_000, 200)
        self.assertEqual(x.offset_mm, keep)
        self.assertEqual(x.status, "PRIMED")


class PrecisionTests(unittest.TestCase):
    def test_three_axis_feedback_converges_without_yaw_or_editing_route(self):
        p = scenario()
        w = launch(p)
        initial = until(w, "FINAL_HOLD")
        x = initial["vision"]["position"]
        self.assertEqual(initial["vision"]["phase"], "VISUAL_POSITION")
        self.assertEqual(x["error_mm"], (30, -20, 10))
        self.assertEqual(x["offset_mm"], (0, 0, 0))
        self.assertFalse(x["aligned"])
        self.assertIsNone(initial["vision"]["error_deg"])
        tick(w, 100)
        s = w.snapshot()
        x = s["vision"]["position"]
        self.assertTrue(x["aligned"])
        self.assertLess(x["error_norm_mm"], 1)
        self.assertGreaterEqual(x["stable_s"], .5)
        for o, expected in zip(x["offset_mm"], (-30, 20, -10)):
            self.assertAlmostEqual(o, expected, delta=1)
        self.assertEqual(s["follower"]["yaw"], 90)
        self.assertEqual(s["profile"]["points"], p["points"])
        self.assertEqual(s["targets"], initial["targets"])
        self.assertEqual(s["effective_target"], s["follower"])

    def test_camera_target_and_body_mask_on_a_rotated_mother(self):
        p = scenario()
        p["vision"]["position"].update(target_mode="camera", target_mm=[0, -500, 2040],
                                          bias_mm=[0, 0, 0], axes=[True, False, False])
        w = launch(p, leader=(0,0,1,90), follower=(0,2,1.5,0))
        until(w, "FINAL_HOLD")
        tick(w, 100)
        s = w.snapshot()
        self.assertAlmostEqual(s["follower"]["x"], 0)
        self.assertAlmostEqual(s["follower"]["y"], 2.04, delta=.001)
        self.assertAlmostEqual(s["follower"]["z"], 1.5)
        self.assertAlmostEqual(s["follower"]["yaw"], -180)
        event(w, "leader_step", direction="yaw+")
        event(w, "leader_step", direction="x+")
        tick(w, 120)
        # The correction rotates with the mother, never accumulating WORLD components.
        local = w.leader.to_relative(w.child.position_m)
        self.assertAlmostEqual(local.x, 2.04, delta=.001)
        self.assertAlmostEqual(local.y, 0, delta=.001)

    def test_held_or_disabled_axes_override_fusion(self):
        p = scenario(yaw=True)
        p["points"][0].update(y="hold", yaw="hold")
        p["vision"]["position"]["axes"] = [True, True, False]
        w = launch(p)
        until(w, "FINAL_HOLD")
        tick(w, 100)
        s = w.snapshot()
        x = s["vision"]["position"]
        self.assertEqual(s["vision"]["phase"], "VISUAL_POSITION")
        self.assertEqual(x["axes"], (True, False, False))
        self.assertTrue(x["aligned"])
        self.assertEqual(x["offset_mm"][1:], (0, 0))
        self.assertEqual(s["follower"]["yaw"], 90)
        self.assertAlmostEqual(s["follower"]["x"], 1.97, delta=.001)
        self.assertEqual(s["follower"]["y"], 0)
        self.assertEqual(s["follower"]["z"], 1.5)
        p["points"][0]["x"] = "hold"
        w = launch(p)
        until(w, "FINAL_HOLD")
        tick(w, 330)
        self.assertEqual(w.trial.phase, "AXES_HELD")
        self.assertEqual(w.phase, "FINAL_HOLD")

    def test_saturation_and_slew_are_norm_bounds_not_false_success(self):
        p = scenario()
        p["vision"]["position"].update(max_rate_mm_s=10, max_offset_mm=4)
        w = launch(p)
        until(w, "FINAL_HOLD")
        last = w.trial.position.offset_mm
        for _ in range(100):
            tick(w)
            offset = w.trial.position.offset_mm
            self.assertLessEqual(math.dist(last, offset), .5+1e-9)
            self.assertLessEqual(math.hypot(*offset), 4+1e-9)
            last = offset
        self.assertAlmostEqual(math.hypot(*last), 4)
        self.assertFalse(w.trial.position.aligned)
        self.assertEqual(w.trial.position.status, "LIMIT")

    def test_combined_append_freezes_then_reprimes_both(self):
        p = scenario(yaw=True)
        w = launch(p)
        until(w, "FINAL_HOLD")
        tick(w, 25)
        state = event(w, "pause")
        pos = state["vision"]["position"]["offset_mm"]
        old_yaw = state["vision"]["offset_deg"]
        self.assertGreater(math.hypot(*pos), 0)
        self.assertGreater(old_yaw, 0)
        points = p["points"] + [dict(p["points"][0], name="下一点", z=.9)]
        snap = event(w, "future", active=0, points=points)
        self.assertEqual(snap["vision"]["phase"], "WAIT_NEXT_WAYPOINT")
        self.assertEqual(snap["vision"]["position"]["offset_mm"], pos)
        tick(w, 3)
        self.assertEqual(w.snapshot(), snap)
        event(w, "resume")
        tick(w)
        self.assertEqual(w.index, 1)
        self.assertEqual(w.trial.offset_deg, 0)
        self.assertEqual(w.trial.position.offset_mm, (0., 0., 0.))
        until(w, "FINAL_HOLD")
        self.assertEqual(w.trial.position.status, "PRIMED")
        tick(w, 100)
        self.assertTrue(w.trial.position.aligned)
        self.assertGreater(w.trial.offset_deg, 0)
        self.assertEqual(w.trial.phase, "VISUAL_COMBINED")

    def test_loss_freezes_both_offsets_and_requires_explicit_reset(self):
        w = launch(scenario(yaw=True))
        until(w, "FINAL_HOLD")
        tick(w, 40)
        correction = w.trial.position.offset_mm, w.trial.offset_deg
        event(w, "tag", visible=False)
        tick(w)
        self.assertEqual(w.phase, "TAKEOVER_HOLD")
        self.assertEqual(w.trial.reason, "VISION_LOST_TAKEOVER")
        self.assertFalse(w.trial.position.aligned)
        self.assertIsNone(w.trial.position.error_mm)
        restored = event(w, "tag", visible=True)
        self.assertTrue(restored["vision"]["visible"])
        self.assertEqual(restored["phase"], "TAKEOVER_HOLD")
        tick(w, 110)
        self.assertEqual((w.trial.position.offset_mm, w.trial.offset_deg), correction)

    def test_takeover_freezes_world_pose_while_mother_moves_and_tag_returns(self):
        for yaw, xyz in ((True, False), (False, True), (True, True)):
            with self.subTest(yaw=yaw, xyz=xyz):
                w = launch(scenario(yaw=yaw, xyz=xyz))
                until(w, "FINAL_HOLD")
                tick(w, 20)
                with self.assertRaises(ValueError):
                    event(w, "pilot_takeover")
                # Neither the planned waypoint nor the corrected goal is the measurement.
                before = event(w, "simulated_drift", offset_mm=[20, -10, -82])
                pose = before["follower"]
                self.assertNotEqual(pose, before["effective_target"])
                hold = event(w, "tag", visible=False)
                self.assertEqual(hold["takeover"]["pose"], pose)
                self.assertEqual(hold["takeover"]["remaining_s"], 10.)
                self.assertAlmostEqual(hold["takeover"]["trigger_tracking_error_m"],
                                       math.hypot(.02, .01, .082))
                self.assertEqual(hold["effective_target"], pose)
                self.assertEqual(w.reference, w.child.position_m)
                for direction in ("x+", "y-", "z+", "yaw+"):
                    event(w, "leader_step", direction=direction)
                for visible in (True, False, True):
                    event(w, "tag", visible=visible)
                    tick(w, 10)
                moved = w.snapshot()
                self.assertTrue(all(before["leader"][k] != moved["leader"][k] for k in pose))
                self.assertEqual(moved["targets"], before["targets"])
                self.assertEqual(moved["effective_target"], pose)
                self.assertEqual(moved["follower"], pose)
                self.assertEqual(moved["takeover"]["remaining_s"], 8.5)
                self.assertEqual(moved["vision"], dict(hold["vision"], visible=True))
                self.assertEqual(moved["tracking_error_m"], 0.)
                self.assertEqual(moved["arrival_s"], 0.)
                for action in ("pause", "resume", "future", "manual_handover", "simulated_drift"):
                    with self.assertRaises(ValueError):
                        event(w, action)
                done = event(w, "pilot_takeover")
                self.assertEqual(done["phase"], "MANUAL_TAKEOVER")
                self.assertEqual(done["takeover"]["outcome"], "MODE_EXIT")
                self.assertIsNone(done["effective_target"])
                tick(w, 201)
                self.assertEqual(w.snapshot(), done)
                self.assertIsNone(event(w, "reset")["takeover"])

    def test_takeover_uses_current_measurement_and_stops_at_ten_seconds(self):
        w = launch(scenario(yaw=True))
        until(w, "FINAL_HOLD")
        tick(w, 10)
        measured = replace(w.reference, z=w.reference.z-.201)
        w.child = replace(w.child, position_m=measured, yaw_rad=math.radians(-179.4))
        raw = w.snapshot()["follower"]
        tick(w)
        start = w.snapshot()
        self.assertEqual(start["effective_target"], raw)
        self.assertEqual(start["follower"], raw)
        self.assertEqual(start["vision"]["reason"], "POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertAlmostEqual(start["takeover"]["trigger_tracking_error_m"], .201)
        tick(w, 199)
        self.assertEqual(w.phase, "TAKEOVER_HOLD")
        self.assertEqual(w.snapshot()["takeover"]["remaining_s"], .05)
        self.assertEqual(w.snapshot()["effective_target"], raw)
        tick(w)
        end = w.snapshot()
        self.assertEqual(end["phase"], "TAKEOVER_TIMEOUT")
        self.assertIsNone(end["effective_target"])
        self.assertEqual(end["takeover"]["outcome"], "VISUAL_TAKEOVER_TIMEOUT")
        self.assertEqual(end["takeover"]["remaining_s"], 0.)
        self.assertEqual(end["vision"], start["vision"])
        self.assertFalse(end["flight_commands_enabled"])
        for action in ("tag", "leader_step", "pilot_takeover", "resume", "future"):
            with self.assertRaises(ValueError):
                event(w, action)
        tick(w, 25)
        self.assertEqual(w.snapshot(), end)

    def test_expiry_with_simultaneous_leader_motion_does_not_move_one_more_step(self):
        for waiting in (True, False):
            with self.subTest(waiting=waiting):
                p = scenario(yaw=True, xyz=False)
                p["vision"]["duration_s"] = p["vision"]["wait_s"] = .15
                w = launch(p)
                if waiting:
                    until(w, "NAVIGATING")
                    event(w, "tag", visible=False)
                until(w, "FINAL_HOLD")
                tick(w, 2)
                before = w.snapshot()
                event(w, "leader_step", direction="x+")
                event(w, "leader_step", direction="yaw-")
                tick(w)
                hold = w.snapshot()
                self.assertEqual(hold["vision"]["reason"], "VISION_WAIT_TIMEOUT_TAKEOVER"
                                 if waiting else "TRIAL_DURATION_TAKEOVER")
                self.assertNotEqual(hold["leader"], before["leader"])
                self.assertEqual(hold["follower"], before["follower"])
                self.assertEqual(hold["effective_target"], before["follower"])
                self.assertEqual(hold["takeover"]["remaining_s"], 10.)

    def test_loss_uses_trigger_measurement_not_previous_drift_diagnostic(self):
        w = launch(scenario(yaw=True))
        until(w, "FINAL_HOLD")
        tick(w, 5)
        event(w, "simulated_drift", offset_mm=[0, 0, -82])
        tick(w)
        self.assertEqual(w.child.position_m, w.reference)
        hold = event(w, "tag", visible=False)
        self.assertEqual(hold["takeover"]["trigger_tracking_error_m"], 0.)
        self.assertEqual(hold["disturbance_mm"], [0, 0, -82])

    def test_200ms_inclusive_and_overdue_detection(self):
        for delay, max_age, accepted in ((200, 200, True), (200, 199, False), (201, 200, False)):
            with self.subTest(delay=delay, max_age=max_age):
                p = scenario()
                p["vision"]["wait_s"] = .45
                p["vision"]["parameters"]["max_age_ms"] = max_age
                p["simulation"]["vision_delay_ms"] = delay
                w = launch(p)
                until(w, "FINAL_HOLD")
                self.assertEqual(w.trial.phase, "WAIT_VISUAL_TARGET")
                tick(w, 5)
                if accepted:
                    self.assertEqual(w.trial.age_ms, 200)
                    self.assertEqual(w.trial.phase, "VISUAL_POSITION")
                else:
                    self.assertEqual(w.trial.reason, "STALE_CAPTURE")
                    tick(w, 4)
                    self.assertEqual(w.phase, "TAKEOVER_HOLD")
                    self.assertEqual(w.trial.reason, "VISION_WAIT_TIMEOUT_TAKEOVER")
                    self.assertEqual(w.trial.position.offset_mm, (0., 0., 0.))

    def test_nonpositive_depth_rejects_both_and_cannot_bypass_wait(self):
        p = scenario(yaw=True)
        set_camera(p, rpy_deg=[0, 0, 180])
        p["vision"]["wait_s"] = .3
        w = launch(p)
        until(w, "FINAL_HOLD")
        self.assertEqual(w.trial.reason, "NONPOSITIVE_DEPTH")
        tick(w, 6)
        self.assertEqual(w.trial.reason, "VISION_WAIT_TIMEOUT_TAKEOVER")
        self.assertEqual(w.trial.offset_deg, 0)
        self.assertEqual(w.trial.position.offset_mm, (0., 0., 0.))

    def test_tracking_limit_and_duration_latch(self):
        for deviation, limit, reason in (
            (.199, .20, "TRIAL_DURATION_TAKEOVER"),
            (.201, .20, "POSITION_TRACKING_DEVIATION_TAKEOVER"),
            (.082, .05, "POSITION_TRACKING_DEVIATION_TAKEOVER"),
        ):
            with self.subTest(deviation=deviation):
                p = scenario()
                p["vision"].update(duration_s=.25, tracking_limit_m=limit)
                w = launch(p)
                until(w, "FINAL_HOLD")
                w.child = replace(w.child, position_m=Vector3(2, 0, 1.5+deviation))
                tick(w, 5)
                self.assertEqual(w.phase, "TAKEOVER_HOLD")
                self.assertEqual(w.trial.reason, reason)

    def test_tracking_comparison_matches_navigation_and_fails_closed(self):
        for error, takeover in (
            (2.2-2, False), (2-1.8, False), (math.hypot(2.12-2, 1.66-1.5), False),
            (.2+1e-11, True), (.200000001, True),
            (math.nan, True), (math.inf, True), (-math.inf, True),
        ):
            with self.subTest(error=error):
                w = launch(scenario(yaw=True, xyz=False))
                until(w, "FINAL_HOLD")
                real = RelativeVisualYawTrial(w.trial.params, tag_id=0, duration_s=15)
                now = w.steps*TICK_NS
                obs, _, _ = w.trial._observe(w.leader, w.child, w._active_target(), now, True)
                real.step(final_hold=True, within=True, tracking_error_m=0,
                          observation=obs, now_ns=now, qualified_ns=w.final_arrival.qualified_ns)
                real.step(final_hold=True, within=False, tracking_error_m=error,
                          observation=obs, now_ns=now+TICK_NS)
                w.trial.check_tracking(error)
                self.assertIs(real.takeover_required, takeover)
                self.assertEqual(real.phase, w.trial.phase)
                if takeover:
                    self.assertEqual(real.reason, "POSITION_TRACKING_DEVIATION_TAKEOVER")
                    self.assertEqual(real.reason, w.trial.reason)

    def test_default_yaw_matches_existing_trial_sample_by_sample(self):
        w = launch(scenario(yaw=True, xyz=False))
        until(w, "FINAL_HOLD")
        real_trial = RelativeVisualYawTrial(w.trial.params, tag_id=0, duration_s=15)
        for step in range(75):
            if step:
                tick(w)
            now = w.steps*TICK_NS
            # Re-create the same synthetic signal with no frame delay.
            obs, _, _ = w.trial._observe(w.leader, w.child, w._active_target(), now, True)
            real_trial.step(final_hold=True, within=True, tracking_error_m=0,
                            observation=obs, now_ns=now, qualified_ns=w.final_arrival.qualified_ns)
            self.assertAlmostEqual(real_trial.offset_deg, w.trial.offset_deg)
            self.assertEqual(real_trial.phase, w.trial.phase)
            self.assertEqual(real_trial.reason, w.trial.reason)
            self.assertEqual(w.child.position_m, Vector3(2, 0, 1.5))
        event(w, "tag", visible=False)
        tick(w)
        real_trial.step(final_hold=True, within=True, tracking_error_m=0,
                        observation=None, now_ns=w.steps*TICK_NS)
        self.assertEqual((real_trial.phase, real_trial.reason), (w.trial.phase, w.trial.reason))

    def test_explicit_removal_of_queued_tail_rechecks_the_original_final(self):
        p = scenario(yaw=True)
        w = launch(p)
        until(w, "FINAL_HOLD")
        tick(w, 70)
        event(w, "pause")
        event(w, "future", active=0, points=p["points"]+[dict(p["points"][0], z=.3)])
        self.assertEqual(w.trial.phase, "WAIT_NEXT_WAYPOINT")
        state = event(w, "future", active=0, points=p["points"])
        self.assertTrue(state["paused"])
        self.assertEqual(w.phase, "NAVIGATING")
        self.assertEqual(w.trial.phase, "WAIT_FINAL_ARRIVAL")
        self.assertEqual(w.trial.offset_deg, 0)
        self.assertEqual(w.trial.position.offset_mm, (0, 0, 0))
        event(w, "resume")
        until(w, "FINAL_HOLD")
        self.assertEqual(w.trial.phase, "VISUAL_COMBINED")
        self.assertEqual(w.trial.position.status, "PRIMED")

    def test_user_injected_drift_82mm_recovers_200mm_inclusive_and_201mm_latches(self):
        p = scenario(yaw=True)
        p["vision"]["duration_s"] = 25  # three separate five-second settling windows
        w = launch(p)
        with self.assertRaises(ValueError):
            event(w, "simulated_drift", offset_mm=[0, 0, -82])
        until(w, "FINAL_HOLD")
        tick(w, 100)
        self.assertTrue(w.trial.position.aligned)
        points = w.snapshot()["targets"]
        for bad in (None, [0], [0, 0, 0], [True, 0, 0], [0, 0, float("inf")]):
            with self.assertRaises(ValueError):
                event(w, "simulated_drift", offset_mm=bad)
        snap = event(w, "simulated_drift", offset_mm=[0, 0, -82])
        self.assertAlmostEqual(snap["tracking_error_m"], .082)
        tick(w)
        self.assertFalse(w.trial.position.aligned)
        self.assertGreater(w.trial.position.error_norm_mm, 60)
        tick(w, 100)
        self.assertTrue(w.trial.position.aligned)
        event(w, "simulated_drift", offset_mm=[200, 0, 0])
        self.assertEqual(w.phase, "FINAL_HOLD")
        tick(w, 100)
        prior = w.snapshot()["effective_target"]
        over = event(w, "simulated_drift", offset_mm=[201, 0, 0])
        self.assertEqual(over["phase"], "TAKEOVER_HOLD")
        self.assertEqual(over["vision"]["reason"], "POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertNotEqual(over["effective_target"], prior)
        self.assertEqual(over["effective_target"], over["follower"])
        self.assertAlmostEqual(over["takeover"]["trigger_tracking_error_m"], .201)
        self.assertEqual(over["targets"], points)
        tick(w, 20)
        self.assertEqual(w.snapshot()["effective_target"], over["follower"])
        self.assertEqual(w.snapshot()["takeover"]["remaining_s"], 9.)

    def test_wrong_tag_on_delayed_frame_never_moves_either_integrator(self):
        p = scenario(yaw=True)
        p["simulation"]["vision_delay_ms"] = 50
        w = launch(p)
        until(w, "FINAL_HOLD")
        tick(w, 3)
        old = w.trial.offset_deg, w.trial.position.offset_mm
        frame, target = w.trial.frames.popleft()
        self.assertIsInstance(frame, VisionTarget)
        w.trial.frames.append((replace(frame, tag_id=1234), target))
        before = w.snapshot()
        event(w, "leader_step", direction="z+")
        tick(w)
        self.assertEqual(w.trial.reason, "VISION_LOST_TAKEOVER")
        self.assertEqual((w.trial.offset_deg, w.trial.position.offset_mm), old)
        self.assertEqual(w.snapshot()["effective_target"], before["follower"])


if __name__ == "__main__":
    unittest.main()
