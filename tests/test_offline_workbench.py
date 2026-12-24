"""Deterministic workbench checks with synthetic poses, no ASGI or transport."""
from copy import deepcopy
from dataclasses import replace
from itertools import product
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from state.vehicle_state import Vector3
from tests.workbench_fixtures import legacy_profile, start_at
from web.flight_frames import frame_check
from tests.synthetic_navigation import NavigationFixture, resolve_target
from tests.synthetic_profile import synthetic_geometry, vision_for_pair
from web.workbench_profile import validate_points
from tests.synthetic_profile import default_profile, validate_profile
from tests.synthetic_vision import SyntheticVision


class WorkbenchTests(unittest.TestCase):
    def setUp(self):
        self.w = NavigationFixture(None)
        self.p = default_profile()

    def action(self, verb, **payload):
        result = self.w.action(verb, dict(revision=self.w.revision, **payload))
        self.assertFalse(result["flight_commands_enabled"])
        return result

    def until(self, phase, ticks=900):
        for _ in range(ticks):
            if self.w.phase == phase:
                return self.w.snapshot()
            self.w.tick()
        self.fail(f"Expected {phase}, saw {self.w.phase}")

    def start(self, mode="auto", vision=False):
        self.p["startup"] = mode
        self.p["vision"]["enabled"] = vision
        self.action("start", profile=self.p)
        self.action("ground_confirmed")
        self.action("pilot_takeoff")

    def test_defaults_are_four_independently_editable_offsets(self):
        points = self.p["points"]
        self.assertEqual([(p["x"], p["y"], p["z"], p["yaw"]) for p in points],
                         [("hold", "hold", "hold", 90), ("hold", "hold", 1.3, "hold"),
                          (2, 0, 1.3, 90), (2, 0, .5, 90)])
        points[0].update(x=-.3, y=.7, z=-.2, yaw=70)
        points[2].update(yaw=-160)
        self.action("save", profile=self.p)
        points[1]["x"] = 4
        self.assertEqual(self.w.profile["points"][1]["x"], "hold")
        self.assertEqual(self.w.profile["points"][3]["yaw"], 90)

    def test_visual_docking_profile_automatically_advances_to_yaw_only(self):
        profile = default_profile(visual_docking=True)
        self.assertEqual([(p["x"], p["y"], p["z"], p["yaw"]) for p in profile["points"]],
                         [("hold", "hold", "hold", 161.445046), ("hold", "hold", 1.3, "hold"),
                          (-.5, -1, 1.3, 161.445046), (.049894, -.485999, .314868, 161.445046)])
        self.assertTrue(profile["vision"]["enabled"])
        self.assertFalse(profile["vision"]["position"]["enabled"])
        self.assertEqual(profile["limits"], self.p["limits"])
        self.action("start", profile=profile)
        self.action("ground_confirmed")
        self.action("pilot_takeoff")
        hover = self.until("WAIT_OFFBOARD")["follower"]
        entered = self.action("manual_handover")
        for axis in ("x", "y", "z"):
            self.assertEqual(entered["targets"][0][axis], hover[axis])
        stages = []
        for _ in range(900):
            if not stages or stages[-1] != self.w.index:
                stages.append(self.w.index)
            if self.w.phase == "FINAL_HOLD":
                break
            self.w.tick()
        self.assertEqual(stages, [0, 1, 2, 3])
        self.assertEqual(self.w.phase, "FINAL_HOLD")
        self.assertEqual(self.w.trial.phase, "VISUAL_YAW")

    def test_unrepresentable_limits_are_rejected_before_saving_or_starting(self):
        before = self.w.snapshot()
        for key, n in (("yaw_rate_deg_s", 5e-324), ("yaw_tolerance_deg", 5e-324),
                       ("arrival_dwell_s", 1e305)):
            p = deepcopy(self.p)
            p["limits"][key] = n
            for verb in ("save", "start"):
                with self.subTest(verb=verb, key=key), self.assertRaises(ValueError):
                    self.action(verb, profile=p)
                self.assertEqual(self.w.snapshot(), before)

    def test_network_validation_and_profile_isolation(self):
        for bad in ("192.168.300.1", "", "localhost"):
            with self.assertRaises(ValueError):
                validate_profile(dict(self.p, ground=dict(self.p["ground"], ground_ip=bad)))
        for key in ("sys_id", "local_port"):
            candidate = deepcopy(self.p)
            candidate["aircraft"]["body_5"][key] = candidate["aircraft"]["body_4"][key]
            with self.assertRaises(ValueError):
                self.action("save", profile=candidate)
        self.assertEqual(self.w.revision, 0)
        with TemporaryDirectory() as temp:
            path = Path(temp)/"subdir"/"workbench.json"
            self.w = NavigationFixture(path)
            self.assertFalse(path.exists())
            self.p["ground"]["ground_ip"] = "192.168.33.12"
            self.action("save", profile=self.p)
            self.assertEqual(NavigationFixture(path).profile, self.p)
            before = path.read_bytes()
            self.p["points"][0]["x"] = 7
            self.start()
            self.assertEqual(path.read_bytes(), before)
            self.assertEqual(json.loads(before)["points"][0]["x"], "hold")
            path.write_text("{}")
            recovery = NavigationFixture(path)
            self.assertTrue(recovery.warning)
            self.assertEqual(path.read_text(), "{}")

    def test_retired_hover_cannot_override_the_illustration(self):
        self.p["aircraft"]["body_4"]["hover_local"] = [0, 0, 0, 0]
        with self.assertRaises(ValueError):
            self.start()
        self.assertEqual(self.w.phase, "PLANNING")
        self.assertEqual(self.w.revision, 0)

    def select_custom_pair(self):
        fleet = self.p["aircraft"]
        fleet["cam_lab"] = dict(deepcopy(fleet["body_5"]), label="试验六旋翼", sys_id=6,
                                ip="192.0.2.6", local_port=14553)
        fleet["tag-7"] = dict(deepcopy(fleet["body_4"]), label="七号子机", sys_id=7,
                              ip="192.0.2.7", local_port=14554)
        for name in ("cam_lab", "tag-7"):
            fleet[name].update(synthetic_geometry())
        self.p.update(leader="cam_lab", follower="tag-7")
        return fleet

    @start_at(leader=(.3, .3, 1.3, 60), follower=(.7, -.9, .8, 20))
    def test_selected_aircraft_drive_hover_entry_and_final_vision(self):
        fleet = self.select_custom_pair()
        # Standby aircraft do not participate in the hover gate.
        fleet["body_5"]["enabled"] = False
        fleet["body_4"]["frame_check"] = None
        self.start(mode="manual", vision=True)
        s = self.until("WAIT_OFFBOARD")
        self.assertEqual((self.w.leader.vehicle_id, self.w.child.vehicle_id), ("cam_lab", "tag-7"))
        for role, values in (("leader", (.3, .3, 1.3, 60)), ("follower", (.7, -.9, .8, 20))):
            for axis, expected in zip(("x", "y", "z", "yaw"), values):
                self.assertAlmostEqual(s[role][axis], expected)
        entered = self.action("manual_handover")
        self.assertEqual(entered["point_entry"], s["follower"])
        for axis in ("x", "y", "z"):
            self.assertEqual(entered["targets"][0][axis], s["follower"][axis])
        self.assertAlmostEqual(entered["targets"][0]["yaw"], 150)
        self.action("leader_step", direction="x+")
        self.action("leader_step", direction="yaw+")
        s = self.until("FINAL_HOLD")
        self.assertEqual(s["active"], 3)
        self.assertEqual(s["vision"]["phase"], "VISUAL_YAW")
        self.assertAlmostEqual(s["targets"][-1]["x"], .5 + 2 * math.cos(math.radians(75)))
        self.assertAlmostEqual(s["targets"][-1]["y"], .3 + 2 * math.sin(math.radians(75)))
        self.assertAlmostEqual(s["targets"][-1]["z"], 1.8)
        self.assertAlmostEqual(s["targets"][-1]["yaw"], 165)
        self.assertEqual(self.action("reset")["profile"], self.p)

    def test_profile_without_original_aircraft_round_trip_and_swapped_roles(self):
        fleet = self.select_custom_pair()
        del fleet["body_4"], fleet["body_5"]
        with TemporaryDirectory() as directory:
            path = Path(directory)/"local.json"
            self.w = NavigationFixture(path)
            original = self.action("save", profile=self.p)
            with patch("web.workbench_profile.ROOT", Path(directory)):
                self.w = NavigationFixture(path)
                self.assertEqual(self.w.profile, self.p)
                self.assertFalse(self.w.warning)
            fleet["cam_lab"]["role"], fleet["tag-7"]["role"] = "follower", "leader"
            self.p.update(leader="tag-7", follower="cam_lab")
            swapped = self.action("save", profile=self.p)
            self.assertEqual(swapped["preview"], original["preview"])
            self.assertEqual(swapped["leader"], original["leader"])
            self.assertEqual(swapped["follower"], original["follower"])
            self.assertEqual(swapped["profile"]["points"], original["profile"]["points"])
            self.assertEqual(NavigationFixture(path).profile, self.p)
            self.start()
            self.until("NAVIGATING")
            self.assertEqual(self.w.point_entry.vehicle_id, "cam_lab")
            with self.assertRaises(ValueError):
                self.action("save", profile=original["profile"])
            self.assertEqual(self.until("FINAL_HOLD")["active"], 3)
            self.assertEqual(NavigationFixture(path).profile, swapped["profile"])

    def test_synthetic_projection_uses_only_the_active_pair(self):
        p, fleet = self.p, self.p["aircraft"]
        p["vision"]["enabled"] = True
        p["vision"]["position"]["enabled"] = True
        fleet["body_5"]["camera"].update(offset_mm=[121, 12, 8], sensor_sign=1)
        fleet["body_4"]["tag"].update(tag_id=37, below_mm=77)
        original = vision_for_pair(p)
        controls = deepcopy(p["vision"])
        self.start(vision=True)
        self.assertEqual(self.w.trial.config, original)
        state = self.until("FINAL_HOLD")
        self.assertEqual(state["vision"]["phase"], "VISUAL_COMBINED")
        # Camera right/down/forward. Includes the 77 mm Tag drop and all offsets.
        for actual, expected in zip(state["vision"]["position"]["target_mm"], (12, -415, 1879)):
            self.assertAlmostEqual(actual, expected)
        self.action("reset")

        def swap():
            p["leader"], p["follower"] = p["follower"], p["leader"]
            for role in ("leader", "follower"):
                fleet[p[role]]["role"] = role

        swap()
        self.assertEqual(fleet["body_4"]["camera"], synthetic_geometry()["camera"])
        self.assertEqual(fleet["body_5"]["tag"], synthetic_geometry()["tag"])
        fleet["body_4"]["camera"].update(offset_mm=[65, 6, 0], rpy_deg=[0, 1, 2])
        fleet["body_5"]["tag"].update(tag_id=18, below_mm=31)
        self.action("start", profile=p)
        runtime = self.w.trial.config
        self.assertEqual((runtime["tag_id"], runtime["sensor_sign"]), (18, -1))
        self.assertEqual(runtime["position"]["camera_offset_mm"], [65, 6, 0])
        self.assertEqual(runtime["position"]["camera_rpy_deg"], [0, 1, 2])
        self.assertEqual(runtime["position"]["tag_below_mm"], 31)
        self.action("reset")
        swap()
        self.action("start", profile=p)
        self.assertEqual(self.w.trial.config, original)
        self.assertEqual(self.w.profile["vision"], controls)
        self.assertNotIn("tag_id", controls)
        self.assertNotIn("camera_offset_mm", controls["position"])

    def test_held_visual_axes_remain_inactive_after_a_waypoint_edit(self):
        self.select_custom_pair()
        self.p["points"] = [dict(name="保持", x="hold", y=0, z="hold", yaw="hold")]
        self.p["vision"]["position"].update(enabled=True, axes=[True, False, True])
        self.start(vision=True)
        self.assertEqual(self.until("FINAL_HOLD")["vision"]["phase"], "AXES_HELD")
        self.action("pause")
        points = self.p["points"]
        tail = dict(points[0], y=1)
        self.assertEqual(self.action("future", active=0, points=[*points, tail])["profile"]["points"][-1], tail)
        self.assertIsNone(self.w.trial.position)
        self.assertFalse(self.w.trial.yaw_enabled)

    def test_visual_channels_for_all_final_axis_modes(self):
        p, v = self.p, self.p["vision"]
        for yaw, position in product((False, True), repeat=2):
            v["enabled"] = yaw
            for axes in product((False, True), repeat=3):
                if position and not any(axes):
                    continue
                v["position"].update(enabled=position, axes=list(axes))
                trial = SyntheticVision(vision_for_pair(p), 0)
                for x, y, z, heading in product(("hold", 0), repeat=4):
                    last = dict(name="末点", x=x, y=y, z=z, yaw=heading)
                    needs_yaw = yaw and heading == 0
                    needs_xyz = position and any(on and value == 0 for on, value in zip(axes, (x, y, z)))
                    trial.reset_for_next(last)
                    self.assertEqual(trial.yaw_enabled, needs_yaw)
                    self.assertEqual(trial.position is not None, needs_xyz)

    def test_legacy_v4_synthetic_geometry_round_trip(self):
        self.select_custom_pair()
        old = legacy_profile(self.p)
        old["vision"].update(enabled=True, sensor_sign=1, tag_id=37)
        old["vision"]["position"].update(camera_offset_mm=[121, 12, 8],
                                          camera_rpy_deg=[.5, 1, -2], tag_below_mm=77)
        untouched = deepcopy(old)
        new = validate_profile(old)
        self.assertEqual(old, untouched)
        self.assertEqual(vision_for_pair(new), old["vision"])
        for name in ("body_4", "body_5"):
            for key, default in synthetic_geometry().items():
                self.assertEqual(new["aircraft"][name][key], default)
        self.assertTrue(all("airframe" not in a for a in new["aircraft"].values()))
        with TemporaryDirectory() as directory:
            path = Path(directory)/"lab.json"
            self.w = NavigationFixture(path)
            self.action("save", profile=new)
            self.w = NavigationFixture(path)
            self.assertEqual(self.w.profile, new)
            self.action("start", profile=self.w.profile)
            self.assertEqual(self.w.trial.config, old["vision"])

    def test_invalid_projection_inputs_are_rejected_atomically(self):
        before = self.w.snapshot()
        for part, key, bad in (
            ("camera", "offset_mm", [1, 2]), ("camera", "rpy_deg", [0, 181, 0]),
            ("camera", "offset_mm", [0, 0, 10**500]), ("camera", "sensor_sign", True),
            ("tag", "tag_id", False), ("tag", "tag_id", -1), ("tag", "tag_id", 2**53),
            ("tag", "below_mm", -1),
            ("vision", "tag_id", 17), ("vision", "sensor_sign", -1), ("position", "tag_below_mm", 77)
        ):
            p = deepcopy(self.p)
            fields = (p["vision"] if part == "vision" else p["vision"]["position"] if part == "position"
                      else p["aircraft"]["body_4"][part])
            fields[key] = bad
            with self.subTest(part=part, key=key, value=bad), self.assertRaises(ValueError):
                self.action("save", profile=p)
            self.assertEqual(self.w.snapshot(), before)

    def test_reselect_one_aircraft_and_reject_disabled_active_pair(self):
        fleet = self.select_custom_pair()
        self.p["leader"] = "body_5"
        s = self.action("save", profile=self.p)
        self.assertEqual(self.w.leader.vehicle_id, "body_5")
        self.assertEqual(self.w.child.vehicle_id, "tag-7")
        for name in ("body_5", "tag-7"):
            with self.subTest(name=name):
                fleet[name]["enabled"] = False
                with self.assertRaisesRegex(ValueError, name):
                    self.action("start", profile=self.p)
                self.assertEqual(self.w.snapshot(), s)
                fleet[name]["enabled"] = True
        self.p["follower"] = "body_4"
        self.start()
        self.assertEqual(self.w.child.vehicle_id, "body_4")

    def test_invalid_bindings_and_reserved_aircraft_fail_without_mutation(self):
        fleet = self.select_custom_pair()
        fleet["body_5"]["enabled"] = False
        before = self.action("save", profile=self.p)
        for change in (dict(leader="tag-7"), dict(follower="missing"), dict(follower="body_5"),
                       dict(leader=None), dict(leader="body_4", follower="body_5"),
                       dict(aircraft={"cam_lab": fleet["cam_lab"]})):
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.action("save", profile=dict(self.p, **change))
        for change in (dict(role="pilot"), dict(role="leader"), dict(label=1), dict(label="x"*33),
                       dict(sys_id=fleet["body_5"]["sys_id"]), dict(sys_id=self.p["ground"]["source_system_id"]),
                       dict(local_port=fleet["body_5"]["local_port"]), dict(ip=fleet["body_5"]["ip"]),
                       dict(ip="invalid"), dict(comp_id=True), dict(enabled=0), dict(frame_check=1)):
            candidate = deepcopy(self.p)
            candidate["aircraft"]["tag-7"].update(change)
            with self.subTest(change=change), self.assertRaises(ValueError):
                self.action("start", profile=candidate)
        for bad_id in ("", "a/b", "__proto__", "hasOwnProperty", "x"*65):
            candidate = deepcopy(self.p)
            candidate["aircraft"][bad_id] = candidate["aircraft"].pop("body_5")
            with self.subTest(key=bad_id), self.assertRaises(ValueError):
                self.action("save", profile=candidate)
        self.assertEqual(before, self.w.snapshot())

    def test_legacy_swapped_pair_migrates_only_on_explicit_save(self):
        p = legacy_profile(self.p)
        del p["follower"]
        p.update(version=3, leader="body_4")
        for a in p["aircraft"].values():
            del a["role"], a["label"]
        p["aircraft"]["body_4"]["translation_m"][1] = .35
        p["vision"]["position"]["enabled"] = True
        with TemporaryDirectory() as directory:
            path = Path(directory)/"v3.json"
            path.write_text(json.dumps(p), encoding="utf8")
            original = path.read_bytes()
            self.w = NavigationFixture(path)
            self.assertFalse(self.w.warning)
            new = self.w.profile
            self.assertEqual((new["leader"], new["follower"]), ("body_4", "body_5"))
            self.assertEqual(new["aircraft"]["body_4"]["role"], "leader")
            self.assertEqual(new["aircraft"]["body_5"]["role"], "follower")
            self.assertEqual(new["aircraft"]["body_4"]["frame_check"], frame_check(p["aircraft"]["body_4"]))
            self.assertNotIn("translation_m", new["aircraft"]["body_4"])
            self.assertEqual(vision_for_pair(new), p["vision"])
            self.assertEqual(new["points"], p["points"])
            self.assertEqual(path.read_bytes(), original)
            self.action("save", profile=new)
            self.assertEqual(json.loads(path.read_bytes()), new)
            self.assertEqual(new["version"], 7)

    def test_unsaved_edits_do_not_replace_the_saved_route(self):
        self.p["points"][0]["yaw"] = -10
        self.assertFalse(self.w.snapshot()["unsaved"])
        self.start()
        self.assertTrue(self.action("reset")["unsaved"])
        self.assertFalse(self.action("save", profile=self.p)["unsaved"])
        self.start()
        self.until("NAVIGATING")
        points = deepcopy(self.p["points"])
        points[2]["yaw"] = -90
        self.assertTrue(self.action("future", points=points, active=0)["unsaved"])
        self.assertEqual(self.w.saved_profile["points"][2]["yaw"], 90)

    def test_legacy_preview_values_do_not_drive_new_scenes(self):
        old = legacy_profile(self.p, 5)
        old["aircraft"]["body_5"].update(
            local_x_yaw_deg=90, translation_m=[.1, -.2, .3], hover_local=[2, 1, -1, 45])
        before = self.w.snapshot()
        s = self.action("save", profile=old)
        self.assertEqual(s["preview"], before["preview"])
        self.assertEqual(s["targets"], before["targets"])
        self.assertNotEqual(s["profile"]["aircraft"]["body_5"]["frame_check"],
                            self.p["aircraft"]["body_5"]["frame_check"])

    def test_no_automatic_ground_events_or_early_mode_switch(self):
        self.p["startup"] = "auto"
        self.action("start", profile=self.p)
        for phase, event in (("GROUND", "ground_confirmed"), ("POSITION_READY", "pilot_takeoff")):
            for _ in range(400):
                self.w.tick()
            self.assertEqual(self.w.phase, phase)
            self.assertEqual(self.w.index, -1)
            self.assertEqual(self.w.child.position_m.z, 0)
            with self.assertRaises(ValueError):
                self.action("manual_handover")
            self.action(event)
        self.until("HOVER_CHECK")
        for _ in range(40):
            self.w.tick()
        self.assertLess(self.w.snapshot()["stable_s"], 2)
        self.assertEqual(self.w.index, -1)
        self.w.tick()
        self.assertEqual((self.w.index, self.w.phase), (0, "NAVIGATING"))

    def test_manual_wait_is_unbounded_and_requires_fresh_stability(self):
        self.start(mode="manual")
        self.until("WAIT_OFFBOARD")
        for _ in range(12_000):
            self.w.tick()
        self.assertEqual(self.w.phase, "WAIT_OFFBOARD")
        self.assertEqual(self.w.index, -1)
        self.action("leader_step", direction="x+")
        self.assertEqual(self.w.phase, "HOVER_CHECK")
        with self.assertRaises(ValueError):
            self.action("manual_handover")
        self.until("WAIT_OFFBOARD")
        self.action("manual_handover")
        self.assertEqual(self.w.phase, "NAVIGATING")
        self.assertEqual(self.w.index, 0)
        self.until("FINAL_HOLD")
        self.assertEqual(self.w.index, 3)

    def test_automatic_sequence_resolves_live_relative_targets(self):
        self.p["points"] = [dict(name="A", x=.4, y=.9, z=.8, yaw=40),
                            dict(name="B", x=1, y=0, z=.5, yaw=30)]
        self.start(vision=True)
        self.until("NAVIGATING")
        self.assertEqual(self.w.index, 0)
        for _ in range(6):
            self.action("leader_step", direction="yaw+")
        self.action("leader_step", direction="y-")
        while self.w.index == 0 and self.w.steps < 800:
            self.assertEqual(self.w.trial.phase, "WAIT_FINAL_ARRIVAL")
            self.w.tick()
        self.assertEqual(self.w.index, 1)
        s = self.until("FINAL_HOLD")
        self.assertEqual(s["vision"]["phase"], "VISUAL_YAW")
        self.assertEqual(s["vision"]["offset_deg"], 0)
        for _ in range(10):
            self.w.tick()
        s = self.w.snapshot()
        self.assertAlmostEqual(s["leader"]["yaw"], 90)
        self.assertAlmostEqual(s["follower"]["x"], 0)
        self.assertAlmostEqual(s["follower"]["y"], .8)
        self.assertAlmostEqual(s["follower"]["z"], 1.5)
        self.assertGreater(s["follower"]["yaw"], 120)

    def test_pause_immutable_prefix_and_stale_active_protection(self):
        self.start()
        self.until("NAVIGATING")
        frozen = self.action("pause")
        for _ in range(100):
            self.w.tick()
        self.assertEqual(frozen, self.w.snapshot())
        points = deepcopy(self.p["points"])
        points[1]["x"] = .3
        self.action("future", points=points, active=0)
        points[0]["yaw"] = 23
        with self.assertRaises(ValueError):
            self.action("future", points=points, active=0)
        self.action("resume")
        self.until("FINAL_HOLD")
        before = self.w.snapshot()
        with self.assertRaises(ValueError):
            self.action("future", points=before["profile"]["points"], active=0)
        self.assertEqual(before, self.w.snapshot())

    def test_appending_during_yaw_freezes_and_resets_only_on_advance(self):
        self.start(vision=True)
        self.until("FINAL_HOLD")
        for _ in range(16):
            self.w.tick()
        self.action("pause")
        first = self.w.trial.offset_deg
        self.assertGreater(first, 0)
        points = deepcopy(self.p["points"])
        points.append(dict(name="追加", x=1, y=-.2, z=.75, yaw=-35))
        s = self.action("future", points=points, active=3)
        self.assertEqual(s["vision"]["phase"], "WAIT_NEXT_WAYPOINT")
        self.assertEqual(s["vision"]["offset_deg"], first)
        self.action("resume")
        self.w.tick()
        self.assertEqual(self.w.index, 4)
        self.assertEqual(self.w.trial.offset_deg, 0)
        self.assertEqual(self.w.trial.phase, "WAIT_FINAL_ARRIVAL")
        self.until("FINAL_HOLD")
        self.assertEqual(self.w.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.w.trial.offset_deg, 0)
        self.w.tick()
        self.assertGreater(self.w.trial.offset_deg, 0)
        self.action("tag", visible=False)
        s = self.until("TAKEOVER_HOLD")
        self.assertEqual(s["vision"]["reason"], "VISION_LOST_TAKEOVER")
        with self.assertRaises(ValueError):
            self.action("future", active=4, points=points)
        restored = self.action("tag", visible=True)
        self.assertTrue(restored["vision"]["visible"])
        self.assertEqual(restored["phase"], "TAKEOVER_HOLD")
        self.assertEqual(restored["effective_target"], s["follower"])
        self.action("reset")
        self.assertEqual(self.w.phase, "PLANNING")
        self.assertEqual(self.w.profile["points"], points)

    def test_no_data_wait_timeout_and_activation_expiry_latch(self):
        self.start(vision=True)
        self.until("NAVIGATING")
        self.action("tag", visible=False)
        self.until("FINAL_HOLD")
        self.assertEqual(self.w.trial.phase, "WAIT_VISUAL_TARGET")
        self.assertEqual(self.w.trial.config["wait_s"], 60)
        self.until("TAKEOVER_HOLD", ticks=1201)
        self.assertEqual(self.w.trial.reason, "VISION_WAIT_TIMEOUT_TAKEOVER")
        locked = self.w.snapshot()
        self.assertEqual(locked["effective_target"], locked["follower"])
        self.action("tag", visible=True)
        self.action("leader_step", direction="yaw+")
        self.w.tick()
        self.assertEqual(self.w.snapshot()["effective_target"], locked["follower"])
        self.action("reset")
        self.start(vision=True)
        self.until("TAKEOVER_HOLD")
        self.assertEqual(self.w.trial.reason, "TRIAL_DURATION_TAKEOVER")
        self.assertEqual(self.w.snapshot()["effective_target"], self.w.snapshot()["follower"])

    def test_no_execution_verbs_no_invalid_route_or_stale_revision(self):
        initial = self.w.snapshot()
        for action in ("arm", "takeoff", "execute", "offboard", "next", "simulate_arrival"):
            with self.assertRaises(ValueError):
                self.action(action)
        for points in ([], [dict(name="A", x=0, y=1, z=1, yaw=float("nan"))],
                       [dict(name="A", x=0, y=1, z=float("inf"), yaw=0)]):
            with self.assertRaises(ValueError):
                self.action("start", profile=dict(self.p, points=points))
        with self.assertRaises(ValueError):
            self.w.action("start", dict(revision=1, profile=self.p))
        self.assertEqual(self.w.snapshot(), initial)

    @start_at(follower=(0, -1.2, 1, 179))
    def test_single_point_crosses_heading_wrap_by_shortest_arc(self):
        self.p["points"] = [dict(name="唯一点", x=0, y=-1.2, z=0, yaw=-179)]
        self.start()
        self.until("NAVIGATING")
        self.w.tick()
        self.assertAlmostEqual(self.w.snapshot()["follower"]["yaw"], -180)
        self.assertEqual(self.w.phase, "FINAL_HOLD")

    def test_first_point_captures_actual_manual_handover_not_configured_hover(self):
        self.start(mode="manual")
        self.until("WAIT_OFFBOARD")
        # The pilot relocates the simulated child before switching modes.
        child = replace(self.w.child, position_m=Vector3(.87, -.34, 1.21),
                        yaw_rad=math.radians(-27))
        self.w.child = child
        self.w.tick()
        self.assertEqual(self.w.phase, "HOVER_CHECK")
        self.until("WAIT_OFFBOARD")
        first = self.action("manual_handover")
        self.assertEqual(first["point_entry"], first["follower"])
        self.assertEqual(first["targets"][0]["x"], .87)
        self.assertEqual(first["targets"][0]["y"], -.34)
        self.assertEqual(first["targets"][0]["z"], 1.21)
        self.assertEqual(first["targets"][1]["x"], .87)
        self.assertEqual(first["targets"][1]["y"], -.34)
        self.assertEqual(first["targets"][1]["z"], 2.3)
        for direction in ("x+", "y-", "z+", "yaw+"):
            self.action("leader_step", direction=direction)
        for _ in range(200):
            self.w.tick()
            self.assertEqual(self.w.child.position_m, child.position_m)
            if self.w.index == 1:
                break
        self.assertEqual(self.w.index, 1)
        self.assertAlmostEqual(self.w.snapshot()["targets"][0]["yaw"], 105)
        entry = self.w.child
        self.assertAlmostEqual(self.w.snapshot()["targets"][1]["yaw"],
                               math.degrees(entry.yaw_rad))
        # The existing tolerance allows transition before reaching the exact
        # nominal heading. Hold that measured heading, not the previous goal.
        self.assertNotAlmostEqual(math.degrees(entry.yaw_rad), 105)
        for direction in ("x-", "y+", "z+", "yaw-"):
            self.action("leader_step", direction=direction)
        for _ in range(150):
            self.w.tick()
            self.assertEqual(self.w.child.position_m.x, .87)
            self.assertEqual(self.w.child.position_m.y, -.34)
            self.assertEqual(self.w.child.yaw_rad, entry.yaw_rad)
            if self.w.index == 2:
                break
        self.assertEqual(self.w.index, 2)
        self.assertAlmostEqual(self.w.snapshot()["targets"][1]["z"], 2.5)
        # From 1.21 m the 84th 15 mm step first reaches the 30 mm boundary.
        # An extra step would mask a failed inclusive comparison.
        self.assertAlmostEqual(self.w.child.position_m.z, 2.47, delta=1e-12)
        self.assertEqual(self.w.point_entry, self.w.child)
        self.assertEqual(self.w.snapshot()["targets"][0]["x"], .87)

    @start_at(follower=(1.44, .2, 1.6, 60), leader=(1, -.3, .8, 25))
    def test_preview_and_auto_entry_follow_changed_initial_poses(self):
        before = self.action("save", profile=self.p)
        for k in ("x", "y", "z"):
            self.assertEqual(before["targets"][0][k], before["follower"][k])
        self.assertAlmostEqual(before["targets"][0]["yaw"], 115)
        self.assertAlmostEqual(before["targets"][1]["z"], 2.1)
        self.start()
        self.assertEqual(self.w.snapshot()["targets"], before["targets"])
        active = self.until("NAVIGATING")
        self.assertEqual(active["point_entry"], before["follower"])
        self.assertEqual(active["targets"], before["targets"])
        self.assertIsNone(self.action("reset")["point_entry"])

    def test_all_sixteen_axis_combinations_on_a_rotated_moving_leader(self):
        entry = replace(self.w.child, position_m=Vector3(1.1, -2.3, 1.7),
                        yaw_rad=math.radians(-177))
        for mask in product((False, True), repeat=4):
            with self.subTest(hold=mask):
                point = dict(name="独立分量")
                for key, held, value in zip(("x", "y", "z", "yaw"), mask, (2, -.4, .8, 170)):
                    point[key] = "hold" if held else value
                validate_points([point])
                for degrees in (0, 37, 90, 179, -179):
                    leader = replace(self.w.leader, position_m=Vector3(.6, -.1, 1.25),
                                     yaw_rad=math.radians(degrees))
                    result = resolve_target(leader, entry, point)
                    local = leader.to_relative(result.position_m)
                    old = leader.to_relative(entry.position_m)
                    self.assertAlmostEqual(local.x, old.x if mask[0] else 2)
                    self.assertAlmostEqual(local.y, old.y if mask[1] else -.4)
                    self.assertAlmostEqual(result.position_m.z, 1.7 if mask[2] else 2.05)
                    expected = -177 if mask[3] else (degrees + 170 + 180) % 360 - 180
                    self.assertAlmostEqual(math.degrees(result.yaw_rad), expected)

    def test_holds_are_not_recaptured_after_disturbance_or_pause(self):
        self.p["points"] = [dict(name="悬停", x="hold", y="hold", z="hold", yaw="hold")]
        self.start(vision=True)
        held = self.until("FINAL_HOLD")
        self.assertEqual(held["vision"]["phase"], "YAW_HELD")
        self.action("pause")
        self.w.child = replace(self.w.child, position_m=Vector3(.3, -1.1, 1.17),
                               yaw_rad=math.radians(14))
        self.action("resume")
        self.action("leader_step", direction="yaw+")
        for _ in range(330):
            self.w.tick()
        state = self.w.snapshot()
        self.assertEqual(state["follower"], held["point_entry"])
        self.assertEqual(state["targets"], held["targets"])
        self.assertEqual(state["vision"]["offset_deg"], 0)
        self.assertEqual(state["phase"], "FINAL_HOLD")
        # A new explicit heading can activate vision at the next final point.
        self.action("future", active=0, points=self.p["points"]+[
            dict(name="继续", x="hold", y="hold", z="hold", yaw=10)])
        self.w.tick()
        self.assertEqual(self.w.index, 1)
        self.assertEqual(self.until("FINAL_HOLD")["vision"]["phase"], "VISUAL_YAW")

    def test_remove_appended_tail_requalifies_the_same_point_even_without_vision(self):
        self.p["points"] = self.p["points"][:1]
        self.p["limits"]["arrival_dwell_s"] = .1
        self.start()
        self.until("FINAL_HOLD")
        self.action("pause")
        entry = self.w.point_entry
        hold = dict(name="B", x="hold", y="hold", z="hold", yaw="hold")
        self.action("future", active=0, points=self.p["points"]+[hold])
        s = self.action("future", active=0, points=self.p["points"])
        self.assertEqual((s["phase"], s["active"], s["arrival_s"]), ("NAVIGATING", 0, 0))
        self.assertEqual(self.w.point_entry, entry)
        self.action("resume")
        self.w.tick()
        self.w.tick()
        self.assertEqual(self.w.phase, "NAVIGATING")
        self.w.tick()
        self.assertEqual(self.w.phase, "FINAL_HOLD")
        self.assertEqual(self.w.point_entry, entry)

    def test_paused_hold_preview_uses_corrected_pose_after_append(self):
        self.start(vision=True)
        self.until("FINAL_HOLD")
        for _ in range(14):
            self.w.tick()
        self.action("pause")
        hold = dict(name="保持", x="hold", y="hold", z="hold", yaw="hold")
        s = self.action("future", active=3, points=self.p["points"]+[hold])
        self.assertNotEqual(s["targets"][3]["yaw"], s["follower"]["yaw"])
        self.assertEqual(s["targets"][4], s["follower"])
        self.assertEqual(s["vision"]["phase"], "WAIT_NEXT_WAYPOINT")
        self.assertEqual(s["active"], 3)
        s = self.action("future", active=3, points=self.p["points"])
        self.assertEqual(s["phase"], "NAVIGATING")
        self.assertEqual(s["vision"]["phase"], "WAIT_FINAL_ARRIVAL")
        self.assertEqual(s["arrival_s"], 0)
        self.action("resume")
        self.w.tick()
        self.assertEqual(self.w.phase, "NAVIGATING")
        self.assertEqual(self.until("FINAL_HOLD")["vision"]["phase"], "VISUAL_YAW")

    def test_append_hold_captures_post_visual_heading(self):
        self.start(vision=True)
        self.until("FINAL_HOLD")
        for _ in range(14):
            self.w.tick()
        self.assertGreater(self.w.trial.offset_deg, 0)
        hold = dict(name="保持", x="hold", y="hold", z="hold", yaw="hold")
        self.action("future", active=3, points=self.p["points"]+[hold])
        self.w.tick()
        captured = self.w.snapshot()["point_entry"]
        self.assertGreater(captured["yaw"], 90)
        self.assertEqual(self.w.index, 4)
        final = self.until("FINAL_HOLD")
        self.assertEqual(final["follower"], captured)
        self.assertEqual(final["vision"]["phase"], "YAW_HELD")
        self.assertEqual(final["vision"]["offset_deg"], 0)

    def test_legacy_numbers_are_preserved_and_invalid_modes_fail_closed(self):
        old = legacy_profile(self.p)
        del old["follower"]
        for aircraft in old["aircraft"].values():
            del aircraft["label"], aircraft["role"]
        expected = deepcopy(self.p)
        self.assertEqual(validate_profile(dict(old, version=3)), expected)
        del old["hover"], old["simulation"], old["limits"]["arrival_dwell_s"]
        old["vision"] = {k: old["vision"][k] for k in ("enabled", "parameters", "error_deg")}
        p = dict(old, version=1, points=[dict(name="旧航点", x=0, y=-1.2, z=0, yaw=0)])
        migrated = validate_profile(p)
        self.assertEqual(migrated["version"], 7)
        self.assertEqual(migrated["points"], p["points"])
        self.assertFalse(migrated["vision"]["position"]["enabled"])
        self.assertEqual(validate_profile(dict(old, version=2)), expected)
        for bad in ("", "zero", "HOLD", None, True, {}, float("nan")):
            with self.assertRaises(ValueError):
                validate_points([dict(p["points"][0], x=bad)])
        with self.assertRaises(ValueError):
            validate_profile(dict(old, version=1))


if __name__ == "__main__":
    unittest.main()
