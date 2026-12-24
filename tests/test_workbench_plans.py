"""Versioned flight plans with isolated temporary files only."""
from copy import deepcopy
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tests.workbench_fixtures import legacy_profile
from web.workbench_plans import PlanWorkspace, StaleEdit
from web.workbench_profile import default_profile, validate_profile


def edit(path, value):
    return dict(path=path.split("."), value=value)


def event(w, action, **data):
    return w.action(action, dict(revision=w.revision, base=w.edit_base(), **data))


class PlanTests(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name)/"workbench.json"
        self.w = PlanWorkspace(self.path)

    def save(self, *changes):
        return event(self.w, "save", changes=list(changes))

    def fork(self, name="室内 · 甲", **fields):
        p = deepcopy(self.w.profile)
        p["ground"].update(fields)
        return event(self.w, "save_as", name=name, profile=p)

    def unchanged(self, action, **payload):
        before = self.w.snapshot()
        disk = self.path.read_bytes() if self.path.exists() else None
        catalog = self.w.library.catalog()
        with self.assertRaises(ValueError):
            event(self.w, action, **payload)
        self.assertEqual(self.w.snapshot(), before)
        self.assertEqual(self.w.library.catalog(), catalog)
        self.assertEqual(self.path.read_bytes() if self.path.exists() else None, disk)

    def test_two_tabs_version_check_and_changed_fields_only(self):
        original = self.w.snapshot()
        self.assertEqual(original["plan"]["version"], 0)
        b = self.save(edit("aircraft.body_5.label", "试验母机"))
        self.assertEqual(b["plan"]["version"], 1)
        a = dict(base=original["base"], changes=[edit("ground.heartbeat_rate_hz", 3.5)])
        for revision in (0, b["revision"]):
            with self.assertRaises(StaleEdit):
                self.w.action("save", dict(a, revision=revision))
            self.assertEqual(self.w.snapshot(), b)
        merged = self.save(*a["changes"])
        self.assertEqual(merged["profile"]["aircraft"]["body_5"]["label"], "试验母机")
        self.assertEqual(merged["profile"]["ground"]["heartbeat_rate_hz"], 3.5)
        self.assertEqual(original["profile"], default_profile())
        self.assertEqual(merged["plan"]["version"], 2)
        self.assertEqual(PlanWorkspace(self.path).profile, merged["profile"])

    def test_no_silent_override_across_switch_restart_or_old_event(self):
        a = self.save()
        b = self.fork()
        c = event(self.w, "select_plan", plan_id=a["plan"]["id"])
        self.assertEqual(a["plan"], c["plan"])
        # Even the original main ID cannot accept a legacy full replace
        # once the user has multiple plans to choose from.
        for action in ("save",):
            with self.assertRaises(StaleEdit):
                self.w.action(action, dict(revision=self.w.revision, profile=b["profile"]))
        for old in (a, b):
            for action in ("save", "delete_plan", "save_as", "select_plan", "rename_plan"):
                with self.subTest(action=action), self.assertRaises(StaleEdit):
                    self.w.action(action, dict(revision=self.w.revision, base=old["base"],
                                               profile=old["profile"], name="错配", plan_id=b["plan"]["id"]))
        self.assertEqual(self.w.snapshot(), c)
        restarted = PlanWorkspace(self.path)
        stale = restarted.edit_base()
        stale["session"] = a["base"]["session"]
        with self.assertRaises(StaleEdit):
            restarted.action("save", dict(revision=0, base=stale, changes=[]))
        for bad in (dict(revision=False), dict(version=True), dict(version=1.0), dict(plan_id="unrelated")):
            with self.assertRaises(StaleEdit):
                restarted.action("save", dict(revision=0, base=dict(restarted.edit_base(), **bad), changes=[]))

    def test_old_tab_cannot_overwrite_a_versioned_save_using_a_fresh_revision(self):
        original = self.w.snapshot()
        self.save(edit("aircraft.body_5.label", "试验母机"))
        for action in ("save",):
            with self.assertRaises(StaleEdit):
                self.w.action(action, dict(revision=self.w.revision, profile=original["profile"]))
        self.assertEqual(self.w.profile["aircraft"]["body_5"]["label"], "试验母机")
        self.save(edit("ground.heartbeat_rate_hz", 3.5))
        restarted = PlanWorkspace(self.path)
        with self.assertRaises(StaleEdit):
            restarted.action("save", dict(revision=0, profile=original["profile"]))
        self.assertEqual(restarted.profile, self.w.profile)

    def test_partial_changes_are_atomic_and_validated(self):
        self.save()
        for changes in (
            None, [None], [edit("version", 4)], [edit("unknown", {})], [edit("limits", {})],
            [edit("aircraft.body_4.tag.below_mm", -1)], [edit("vision.parameters.sign", 0)],
            [edit("aircraft.body_4.label", "不可写入"), edit("ground.heartbeat_rate_hz", -2)],
            [edit("ground", self.w.profile["ground"]), edit("ground.heartbeat_rate_hz", 2)],
            [edit("ground.heartbeat_rate_hz", 3), edit("ground.heartbeat_rate_hz", 4)],
            [dict(path=[], value={})], [dict(path=[True], value=1)],
            [edit("points.0.x", 3)], [edit("__proto__.a", 1)], [edit("aircraft.body_5.ip", "localhost")],
        ):
            with self.subTest(changes=changes):
                self.unchanged("save", changes=changes)
        self.unchanged("save", changes=[], profile=self.w.profile)
        self.unchanged("start", changes=[])
        before = self.w.profile
        s = self.save(edit("aircraft.body_5.label", "测试母机"))
        self.assertEqual(s["profile"]["aircraft"]["body_5"]["label"], "测试母机")
        self.assertEqual(before["aircraft"]["body_5"]["label"], "")
        self.assertNotIn("vision", s["profile"])

    def test_save_as_rename_switch_delete_and_reopen_are_independent(self):
        first = self.save()
        second = self.fork(heartbeat_rate_hz=3.5)
        key = second["plan"]["id"]
        self.assertNotEqual(key, first["plan"]["id"])
        self.assertEqual(second["plan"]["version"], 1)
        self.assertNotIn("phase", second)
        changed = self.save(edit("aircraft.body_5.label", "试验母机"), edit("aircraft.body_4.label", "子机"))
        renamed = event(self.w, "rename_plan", plan_id=key, name="  第二组  ")
        self.assertEqual(renamed["plan"]["name"], "第二组")
        self.assertEqual(renamed["profile"], changed["profile"])
        self.assertEqual(renamed["plan"]["version"], 2)
        reopened = PlanWorkspace(self.path)
        self.assertEqual(reopened.snapshot()["plan"], renamed["plan"])
        self.assertEqual(reopened.profile, changed["profile"])
        self.assertEqual(reopened.library.read_version(key, 1), second["profile"])
        switched = event(self.w, "select_plan", plan_id=first["plan"]["id"])
        self.assertEqual(switched["profile"], first["profile"])
        self.assertEqual(switched["plan"], first["plan"])
        self.assertEqual(PlanWorkspace(self.path).profile, first["profile"])
        self.unchanged("delete_plan", plan_id=first["plan"]["id"])
        result = event(self.w, "delete_plan", plan_id=key)
        self.assertEqual(result["plan"], first["plan"])
        self.assertEqual(len(PlanWorkspace(self.path).library.catalog()), 1)
        self.unchanged("select_plan", plan_id=key)
        with self.assertRaises(ValueError):
            self.w.library.read_version(key, 1)

    def test_bad_names_duplicates_and_client_paths_rejected(self):
        b = self.fork("Lab")
        for name in ("", " ", True, ".", "..", "../a", "a\\b", "a\nb", "x"*65, " lab ", "LAB", "主方案"):
            with self.subTest(name=name):
                self.unchanged("save_as", profile=self.w.profile, name=name)
        self.unchanged("rename_plan", plan_id=b["plan"]["id"], name="主方案")
        self.unchanged("rename_plan", plan_id="/tmp/lab.json", name="其他")
        self.unchanged("select_plan", plan_id=None)
        self.unchanged("save_as", name="坏方案", profile=dict(self.w.profile, version=999))
        self.assertEqual(list(self.path.parent.iterdir()), [self.path])

    def test_history_is_read_only_and_reverting_creates_a_new_version(self):
        a = self.save(edit("ground.heartbeat_rate_hz", 3.5))
        key = a["plan"]["id"]
        b = self.save(edit("ground.heartbeat_rate_hz", 2))
        self.assertEqual(self.save()["plan"]["version"], b["plan"]["version"])
        before = self.path.read_bytes()
        old = self.w.library.read_version(key, 1)
        old["ground"]["heartbeat_rate_hz"] = 4
        self.assertEqual(self.w.library.read_version(key, 1), a["profile"])
        self.assertEqual(self.w.profile, b["profile"])
        for bad in (-1, 0, 3, True, "1"):
            with self.assertRaises(ValueError):
                self.w.library.read_version(key, bad)
        self.assertEqual(self.path.read_bytes(), before)
        restored = event(self.w, "save", profile=self.w.library.read_version(key, 1))
        self.assertEqual(restored["profile"], a["profile"])
        self.assertEqual(restored["plan"]["version"], 3)
        reopened = PlanWorkspace(self.path)
        self.assertEqual(reopened.library.read_version(key, 2), b["profile"])
        self.assertEqual([v["version"] for v in reopened.library.catalog()[0]["history"]], [3, 2, 1])
        self.assertNotIn("history", reopened.snapshot()["plan"])
        self.assertNotIn("profile", reopened.library.catalog()[0]["history"][0])

    def test_old_file_migrates_on_write_and_retains_its_original_version(self):
        old = legacy_profile(default_profile())
        old["vision"]["tag_id"] = 37
        self.path.write_text(json.dumps(old), encoding="utf8")
        baseline = self.path.read_bytes()
        self.w = PlanWorkspace(self.path)
        migrated = self.w.snapshot()
        self.assertEqual(migrated["profile"]["version"], 11)
        self.assertEqual(self.path.read_bytes(), baseline)
        self.assertEqual(self.save(edit("ground.heartbeat_rate_hz", 4))["plan"]["version"], 2)
        original = PlanWorkspace(self.path).library.read_version(migrated["plan"]["id"], 1)
        self.assertEqual(original["ground"], old["ground"])
        self.assertEqual(original, default_profile())
        self.assertNotIn("tag", original["aircraft"]["body_4"])
        self.assertNotIn("vision", original)

    def test_v5_all_history_migrates_only_on_save_and_keeps_controls_and_reviews(self):
        expected = default_profile(visual_docking=True)
        old = legacy_profile(expected, 5)
        previous = deepcopy(old)
        previous["points"][-1]["y"] -= .03
        previous["aircraft"]["body_4"]["hover_local"] = [9,8,7,6]
        previous["aircraft"]["body_5"]["calibrated"] = False
        records = [dict(profile=p, saved_at=f"2026-12-20T08:00:0{i}+00:00")
                   for i,p in enumerate((previous,old))]
        data = dict(format="multi-uav-workbench-plans/1",active="main",
                    plans={"main":dict(name="保留历史",versions=records)})
        self.path.write_text(json.dumps(data),encoding="utf8")
        raw = self.path.read_bytes()
        self.w = PlanWorkspace(self.path)
        self.assertFalse(self.w.warning)
        self.assertEqual(self.w.profile, expected)
        self.assertEqual(self.path.read_bytes(),raw)
        first = self.w.library.read_version("main",1)
        self.assertIsNone(first["aircraft"]["body_5"]["frame_check"])
        self.assertEqual(first["points"],previous["points"])
        self.assertEqual(self.w.snapshot()["plan"]["version"],2)
        saved = event(self.w,"save",profile=old)
        self.assertEqual(saved["plan"]["version"],2)
        self.assertEqual(saved["profile"],expected)
        self.assertEqual(old["version"],5)
        clean = self.path.read_text(encoding="utf8")
        for key in ("hover_local","arm_notes","arm_reference_mm","translation_m","local_x_yaw_deg","calibrated","airframe"):
            self.assertNotIn(f'"{key}"',clean)
        reopened = PlanWorkspace(self.path)
        self.assertEqual(reopened.library.read_version("main",1),first)
        self.assertEqual(reopened.profile,expected)
        self.assertEqual([r["saved_at"] for r in json.loads(clean)["plans"]["main"]["versions"]],
                         [r["saved_at"] for r in records])

    def test_v6_drops_only_aircraft_notes_on_import_restore_and_save(self):
        current = default_profile(visual_docking=True)
        spare = deepcopy(current["aircraft"]["body_4"])
        spare.update(label="备用", sys_id=77, ip="192.0.2.77", local_port=16077, frame_check=None)
        current["aircraft"]["body_77"] = spare
        earlier = deepcopy(current)
        earlier["points"][-1]["y"] -= .03
        old = legacy_profile(current, 6)
        old["aircraft"]["body_77"]["airframe"]["wheelbase_mm"] = -1
        self.assertEqual(validate_profile(old), current)
        self.assertEqual(old["aircraft"]["body_77"]["airframe"]["wheelbase_mm"], -1)
        invalid = deepcopy(old)
        invalid["aircraft"]["body_77"]["frame_check"] = "invalid"
        with self.assertRaises(ValueError):
            validate_profile(invalid)
        history = [dict(profile=p, saved_at=f"2026-12-21T10:00:0{i}+00:00")
                   for i,p in enumerate((legacy_profile(earlier, 6),old))]
        data = dict(format="multi-uav-workbench-plans/1", active="main",
                    plans={"main":dict(name="历史方案",versions=history)})
        self.path.write_text(json.dumps(data),encoding="utf8")
        raw = self.path.read_bytes()
        self.w = PlanWorkspace(self.path)
        self.assertFalse(self.w.warning)
        self.assertEqual(self.w.profile,current)
        self.assertEqual(self.path.read_bytes(),raw)
        self.assertEqual(self.w.library.read_version("main",1),earlier)
        self.assertEqual(event(self.w,"save",profile=old)["plan"]["version"],2)
        self.assertEqual(event(self.w,"save",profile=earlier)["plan"]["version"],3)
        stored = json.loads(self.path.read_bytes())["plans"]["main"]["versions"]
        self.assertEqual([r["profile"] for r in stored],[earlier,current,earlier])
        self.assertEqual([r["saved_at"] for r in stored[:2]],[r["saved_at"] for r in history])
        self.assertNotIn('"airframe"',self.path.read_text())
        self.assertEqual(PlanWorkspace(self.path).profile,earlier)

    def test_current_profiles_reject_retired_fields_and_stale_patches(self):
        self.save(edit("ground.heartbeat_rate_hz",3))
        for path, value in (("hover_local",[0,0,-1,0]), ("translation_m",[0,0,0]),
                            ("local_x_yaw_deg",0), ("calibrated",True), ("airframe",{}),
                            ("camera", dict(offset_mm=[1,2,3])), ("tag", dict(tag_id=1)),
                            ("confirmed_for", {}), ("tag_id", 1)):
            with self.subTest(path=path):
                p = deepcopy(self.w.profile)
                target = p["aircraft"]["body_4"]
                target[path] = value
                with self.assertRaises(ValueError):
                    validate_profile(p)
                self.unchanged("save",changes=[edit("aircraft.body_4."+path,value)])

    def test_retired_actions_do_not_mutate_any_plan_or_revision(self):
        self.save()
        for action in ("start", "reset", "ground_confirmed", "pilot_takeoff", "manual_handover",
                       "future", "pause", "resume", "pilot_takeover", "expired_frame", "tag"):
            self.unchanged(action, profile=self.w.profile)

    def test_v7_removes_synthetic_fields_and_preserves_real_settings_and_checks(self):
        from web.flight_session import saved_route
        from web.flight_tuning import flight_defaults
        p = default_profile(visual_docking=True)
        defaults = flight_defaults()
        p["flight_tuning"] = dict(defaults["tuning"], speed=.21)
        p["flight_hover"] = dict(defaults["hover"], hover_dwell_s=2.5)
        p["flight_xyz"] = defaults["xyz"]
        p["flight_unload"] = defaults["unload"]
        old = legacy_profile(p, 7)
        old["startup"] = "auto"
        old["limits"]["speed_mps"] = .9
        old["hover"]["dwell_s"] = 4
        old["vision"]["error_deg"] = 15
        old["simulation"]["feedback_delay_ms"] = 750
        before = deepcopy(old)
        result = event(self.w, "save", profile=old)
        self.assertEqual(old, before)
        self.assertEqual(result["profile"], p)
        self.assertEqual(json.loads(self.path.read_bytes()), p)
        info = self.w.library.catalog()[0]
        self.assertEqual((info["speed_mps"], info["dwell_s"]), (.21, 2.5))
        for key in ("startup", "simulation", "limits", "hover"):
            self.unchanged("save", profile=dict(p, **{key:old[key]}))
        for path, value in (("vision.error_deg", 50), ("simulation.step_xy_m", .15),
                            ("limits.speed_mps", .15), ("hover.dwell_s", 3)):
            self.unchanged("save", changes=[edit(path, value)])
        for mutate in (lambda v: v.update(enabled=False), lambda v: v["parameters"].update(sign=1),
                       lambda v: v["position"].update(enabled=True)):
            prior = deepcopy(before)
            mutate(prior["vision"])
            self.assertEqual(validate_profile(prior), p)
            self.assertEqual(saved_route(prior), saved_route(p))

    def test_v8_history_discards_duplicate_angles_without_changing_real_calibration(self):
        from web.flight_session import saved_route
        from web.flight_tuning import xyz_defaults
        p = default_profile()
        p["flight_xyz"] = dict(xyz_defaults(), enabled=True, verified=True,
                               camera_rpy_deg=[0, 90, 0], target_mm=[5, -10, None])
        old = legacy_profile(p, 8)
        camera = old["aircraft"][p["leader"]]["camera"]
        camera["rpy_deg"] = [1, 3, 5]
        camera["confirmed_for"] = dict(aircraft_id="another_aircraft")
        old["vision"] = dict(enabled=False, parameters=dict(sign=1), position=dict(enabled=True))
        other = deepcopy(old)
        del other["vision"]
        other["points"][-1]["x"] += .1
        versions = [dict(profile=row, saved_at=f"2026-12-21T10:00:0{i}+00:00")
                    for i, row in enumerate((old, other))]
        data = dict(format="multi-uav-workbench-plans/1", active="main",
                    plans={"main":dict(name="已有方案", versions=versions)})
        self.path.write_text(json.dumps(data))
        before = self.path.read_bytes()
        self.w = PlanWorkspace(self.path)
        self.assertFalse(self.w.warning)
        self.assertEqual(self.w.library.read_version("main", 1), p)
        saved_route(self.w.profile).require_handovers()
        self.assertEqual(self.path.read_bytes(), before)
        self.assertEqual(self.save()["plan"]["version"], 2)
        records = json.loads(self.path.read_bytes())["plans"]["main"]["versions"]
        for row, prior in zip(records, versions):
            profile = row["profile"]
            self.assertEqual(profile["version"], 11)
            self.assertEqual(profile["points"], prior["profile"]["points"])
            self.assertEqual(row["saved_at"], prior["saved_at"])
            self.assertNotIn("vision", profile)
            self.assertEqual(profile["flight_xyz"], p["flight_xyz"])
            self.assertEqual(profile["aircraft"], p["aircraft"])
        self.assertEqual(PlanWorkspace(self.path).profile, self.w.profile)

    def test_old_markers_disappear_without_changing_vision_or_which_aircraft_can_fly(self):
        from web.flight_session import saved_route
        from web.flight_tuning import xyz_defaults
        for version in range(5, 11):
            with self.subTest(version=version):
                p = default_profile()
                p["flight_xyz"] = dict(xyz_defaults(), enabled=True, verified=True, target_mm=[9, 13, None],
                                       camera_rpy_deg=[0, 90, 0], polarity=[1, -1, 1, -1], yaw_target_deg=8)
                old = legacy_profile(p, version)
                if version == 10:
                    old["flight_xyz"]["tag_id"] = 37
                else:
                    old["aircraft"]["body_5"]["tag"]["tag_id"] = 68
                    old["aircraft"]["body_4"]["tag"]["tag_id"] = 37
                original = deepcopy(old)
                self.assertEqual(validate_profile(old), p)
                self.assertEqual(saved_route(old), saved_route(p))
                self.assertEqual(original, old)
                old["aircraft"]["body_4"]["enabled"] = False
                with self.assertRaises(ValueError):
                    saved_route(old)

    def test_retired_marker_cannot_be_injected_or_patched_into_current_format(self):
        from web.flight_tuning import xyz_defaults
        p = dict(default_profile(), flight_xyz=xyz_defaults())
        event(self.w, "save", profile=p)
        self.assertNotIn("tag_id", p["flight_xyz"])
        for value in (0, 12, True, None):
            with self.subTest(value=value):
                self.unchanged("save", profile=dict(p, flight_xyz=dict(p["flight_xyz"], tag_id=value)))
                self.unchanged("save", profile=dict(p, tag_id=value))
                self.unchanged("save", changes=[edit("flight_xyz.tag_id", value)])
        invalid = legacy_profile(p, 10)
        invalid["flight_xyz"].update(enabled=True, verified=False)
        with self.assertRaises(ValueError):
            validate_profile(invalid)

    def test_v10_history_migrates_without_creating_revisions_or_persisting_marker(self):
        from web.flight_tuning import xyz_defaults
        p = dict(default_profile(), flight_xyz=xyz_defaults())
        old = legacy_profile(p, 10)
        other = deepcopy(old)
        other["flight_xyz"].update(tag_id=42, yaw_target_deg=-12)
        versions = [dict(profile=row, saved_at=f"2026-12-22T10:01:0{i}+00:00")
                    for i, row in enumerate((old, other))]
        data = dict(format="multi-uav-workbench-plans/1", active="main",
                    plans={"main":dict(name="目标调整", versions=versions)})
        self.path.write_text(json.dumps(data))
        before = self.path.read_bytes()
        self.w = PlanWorkspace(self.path)
        self.assertFalse(self.w.warning)
        self.assertEqual(self.path.read_bytes(), before)
        self.assertEqual(self.w.library.read_version("main", 1), p)
        self.assertEqual(self.w.profile["flight_xyz"], dict(xyz_defaults(), yaw_target_deg=-12))
        self.assertEqual(self.save()["plan"]["version"], 2)
        self.assertNotIn("tag_id", self.path.read_text())
        loaded = PlanWorkspace(self.path)
        self.assertEqual(loaded.library.plans, self.w.library.plans)
        self.assertEqual([v["saved_at"] for v in loaded.library.plans["main"]["versions"]],
                         [v["saved_at"] for v in versions])

    def test_failed_write_corruption_and_external_writers_do_not_replace_data(self):
        self.save()
        with patch("web.workbench_plans.save_profile", side_effect=OSError("read only")):
            self.unchanged("save_as", name="写入失败", profile=self.w.profile)
            self.unchanged("save", changes=[edit("aircraft.body_4.label", "写入失败")])
        other = PlanWorkspace(self.path)
        event(other, "save", changes=[edit("aircraft.body_4.label", "已写入")])
        self.unchanged("save", changes=[edit("aircraft.body_4.label", "旧草稿")])
        self.assertEqual(PlanWorkspace(self.path).profile["aircraft"]["body_4"]["label"], "已写入")
        self.path.write_text("{bad plan library", encoding="utf-8")
        self.w = PlanWorkspace(self.path)
        self.assertTrue(self.w.warning)
        self.unchanged("save", changes=[])

    def test_identical_save_does_not_change_timestamp_or_duplicate_history(self):
        self.save()
        before = PlanWorkspace(self.path).library.catalog()
        with patch("web.workbench_profile.NamedTemporaryFile", side_effect=AssertionError):
            unchanged = self.save()
        self.assertEqual(unchanged["plan"]["version"], 1)
        self.assertEqual(PlanWorkspace(self.path).library.catalog(), before)

    @unittest.skipUnless(os.name == "posix", "WSL/Linux file locking")
    def test_busy_writer_refuses_immediately_and_allows_explicit_retry(self):
        import fcntl
        self.save()
        lock = os.open(self.path.parent, os.O_RDONLY)
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with self.assertRaisesRegex(ValueError, "稍后重试"):
                self.save(edit("ground.heartbeat_rate_hz", 3.5))
            self.assertEqual(self.w.revision, 1)
            self.assertEqual(self.w.profile, PlanWorkspace(self.path).profile)
        finally:
            os.close(lock)
        self.assertEqual(self.save(edit("ground.heartbeat_rate_hz", 3.5))["plan"]["version"], 2)


if __name__ == "__main__":
    unittest.main()
