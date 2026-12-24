"""Local vehicle handover records. No service, receiver or flight transport."""
from copy import deepcopy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

from tests.workbench_fixtures import legacy_profile
from web.flight_handover import HandoverRegistry
from web.flight_frames import frame_check, frame_options
from web.flight_pair import flight_route, project_aircraft
from web.workbench_plans import PlanLibrary
from web.workbench_profile import default_profile, validate_profile
from formation.relative_task import RoutePoint


class HandoverRegistryTests(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)/"workbench.json"
        self.library = PlanLibrary(self.path)
        p = default_profile(visual_docking=True)
        leader = dict(deepcopy(p["aircraft"]["body_5"]), sys_id=8, ip="192.168.32.207",
                      local_port=14553)
        p["aircraft"]["body_8"] = leader
        p["leader"] = "body_8"
        self.library.update("save", {}, profile=validate_profile(p))
        self.book = HandoverRegistry(self.library)

    def route(self, profile=None):
        p = profile or self.library.profile
        return flight_route(p, tuple(RoutePoint.from_record(x) for x in p["points"]), self.book.records)

    def test_own_record_survives_restart_and_does_not_grant_other_aircraft(self):
        before = self.path.read_bytes()
        self.assertFalse(self.book.path.exists())
        with self.assertRaisesRegex(ValueError, "body_8"):
            self.route().require_handovers()
        self.book.update("body_8", True)
        self.book = HandoverRegistry(PlanLibrary(self.path))
        self.route().require_handovers()
        self.assertEqual(set(self.book.records), {"body_8"})
        self.assertEqual(self.path.read_bytes(), before)
        p = self.library.profile
        p["aircraft"]["new"] = p["aircraft"].pop("body_8")
        p["leader"] = "new"
        with self.assertRaisesRegex(ValueError, "new"):
            self.route(p).require_handovers()
        self.book.update("body_8", False)
        self.book = HandoverRegistry(PlanLibrary(self.path))
        self.assertEqual(self.route().handovers[0].source, "revoked")
        with self.assertRaisesRegex(ValueError, "body_8"):
            self.route().require_handovers()

    def test_revoke_builtin_survives_reload_and_is_not_undone_by_import(self):
        self.book.update("body_8", True)
        self.book.update("body_4", False)
        self.book = HandoverRegistry(PlanLibrary(self.path))
        p = self.library.profile
        with self.assertRaisesRegex(ValueError, "body_4"):
            self.route(p).require_handovers()
        p["aircraft"]["body_4"]["verified"] = True
        with self.assertRaises(ValueError):
            validate_profile(p)
        self.book.update("body_4", True)
        self.route().require_handovers()
        with self.assertRaises(ValueError):
            self.book.update("body_4", True)

    def test_identity_changes_invalidate_and_role_swaps_keep_individual_records(self):
        self.book.update("body_8", True)
        for field, value in (("ip","192.168.32.88"),("sys_id",80),("local_port",14558)):
            with self.subTest(field=field):
                p = self.library.profile
                p["aircraft"]["body_8"][field] = value
                self.assertEqual(self.route(p).handovers[0].source, "changed")
                with self.assertRaises(ValueError):
                    self.route(p).require_handovers()
        p = self.library.profile
        p["leader"], p["follower"] = p["follower"], p["leader"]
        p["aircraft"]["body_8"].update(role="follower", label="备用六旋翼")
        p["aircraft"]["body_4"]["role"] = "leader"
        route = self.route(p)
        route.require_handovers()
        self.assertEqual([(r.name, r.source) for r in route.handovers],
                         [("body_4","project"), ("body_8","manual")])

    def test_registration_does_not_weaken_calibration_ports_and_address_checks(self):
        for field, value in (("enabled",False), ("frame_check",None), ("frame_check","a"*64),
                             ("calibrated",False), ("translation_m",[1,0,0]),
                             ("local_x_yaw_deg",45), ("comp_id",2), ("remote_port",14650),
                             ("local_port",14551), ("ip","127.0.0.1"), ("sys_id",5)):
            with self.subTest(field=field):
                p = self.library.profile
                p["aircraft"]["body_8"][field] = value
                with self.assertRaises(ValueError):
                    self.route(p)
        p = self.library.profile
        p["aircraft"]["body_8"]["frame_check"] = None
        self.library.update("save", {}, profile=p)
        with self.assertRaisesRegex(ValueError, "动捕标定"):
            self.book.update("body_8", True)
        self.assertFalse(self.book.path.exists())

    def test_legacy_record_and_world_frame_survive_migration_but_not_changed_calibration(self):
        before = self.library.profile
        old = legacy_profile(before, 5)
        old["aircraft"]["body_8"]["translation_m"] = [0, 0.0, -0.0]
        self.book.update("body_8", True)
        record = self.book.path.read_bytes()
        self.path.write_text(json.dumps(old), encoding="utf8")
        self.library = PlanLibrary(self.path)
        self.book = HandoverRegistry(self.library)
        self.assertEqual(self.library.profile, before)
        self.route().require_handovers()
        self.assertEqual(self.book.path.read_bytes(), record)
        for invalid in (dict(calibrated=False), dict(translation_m=[0,0,.1]), dict(local_x_yaw_deg=1)):
            with self.subTest(invalid=invalid):
                changed = deepcopy(old)
                changed["aircraft"]["body_8"].update(invalid)
                with self.assertRaises(ValueError):
                    self.route(validate_profile(changed))

    def test_project_owns_nonzero_transform_and_stale_frame_fails_closed(self):
        ground, project = project_aircraft()
        project["body_4"].update(translation_m=[.1,-.2,.3],local_x_yaw_deg=90)
        with patch("web.flight_pair.project_aircraft", return_value=(ground,project)):
            p = self.library.profile
            with self.assertRaisesRegex(ValueError, "body_4"):
                self.route(p)
            frames = frame_options(project)
            self.assertIsNone(frames["shared"])
            p["aircraft"]["body_4"]["frame_check"] = frames["known"]["body_4"]
            world = json.loads(self.route(p).world_json)
            self.assertEqual(world["transforms"]["body_4"], dict(calibrated=True,
                             translation_m=[.1,-.2,.3],local_x_yaw_deg=90))
            self.assertEqual(world["transforms"]["body_8"]["local_x_yaw_deg"],0)
            project["body_4"]["calibrated"] = False
            with self.assertRaisesRegex(ValueError, "body_4"):
                self.route(p)

    def test_new_mother_and_follower_each_require_frame_review_and_own_record(self):
        p = self.library.profile
        for name, source, role, sys_id in (("new-mother","body_8","leader",10),
                                           ("new-child","body_4","follower",11)):
            a = deepcopy(p["aircraft"][source])
            a.update(sys_id=sys_id, ip=f"192.0.2.{sys_id}",local_port=14550+sys_id,frame_check=None)
            p["aircraft"][name] = a
            p[role] = name
        self.library.update("save", {}, profile=validate_profile(p))
        book = self.book.snapshot({"revision":1},p)
        for name in ("new-mother","new-child"):
            self.assertEqual(book["aircraft"][name]["source"],"blocked")
            with self.assertRaises(ValueError):
                self.book.update(name,True)
            p["aircraft"][name]["frame_check"] = book["frames"]["shared"]
        self.library.update("save", {}, profile=validate_profile(p))
        self.book.update("new-mother",True)
        with self.assertRaisesRegex(ValueError, "new-child"):
            self.route().require_handovers()
        self.book.update("new-child",True)
        route = self.route()
        route.require_handovers()
        self.assertEqual(set(json.loads(route.world_json)["transforms"]),{"new-mother","new-child"})
        for record in self.book.records.values():
            self.assertEqual(frame_check(record["identity"]),book["frames"]["shared"])

    def test_locked_stale_and_failed_writes_do_not_grant_status(self):
        other = HandoverRegistry(PlanLibrary(self.path))
        with self.library.flight_lock():
            with self.assertRaises(ValueError):
                self.book.update("body_8", True)
        with patch("web.flight_handover.save_profile", side_effect=OSError("disk full")):
            with self.assertRaisesRegex(ValueError, "写入失败"):
                self.book.update("body_8", True)
        self.assertFalse(self.book.records)
        self.assertFalse(self.book.path.exists())
        other.update("body_8", True)
        with self.assertRaisesRegex(ValueError, "已变更"):
            self.book.update("body_4", False)
        with self.assertRaisesRegex(ValueError, "已变更"):
            self.book.check_current()
        self.assertEqual(set(HandoverRegistry(self.library).records), {"body_8"})

    def test_invalid_file_disables_connection_and_keeps_original_bytes(self):
        self.book.update("body_8", True)
        data = json.loads(self.book.path.read_bytes())
        data["records"]["body_8"]["verified"] = 1
        for raw in (b"{", json.dumps(data).encode()):
            self.book.path.write_bytes(raw)
            book = HandoverRegistry(self.library)
            snapshot = book.snapshot({}, self.library.profile)
            self.assertTrue(snapshot["warning"])
            self.assertEqual(snapshot["aircraft"], {})
            with self.assertRaises(ValueError):
                book.check_current()
            with self.assertRaises(ValueError):
                book.update("body_8", True)
            self.assertEqual(book.path.read_bytes(), raw)


if __name__ == "__main__":
    unittest.main()
