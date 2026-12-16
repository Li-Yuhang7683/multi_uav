"""Configuration-only role metadata regressions, with no network or flight commands."""
from dataclasses import replace, FrozenInstanceError
import unittest

from formation.mission_roles import MissionRoleSnapshot, ordered_role_labels
from vehicles.configuration import VehicleConfiguration, export_json, import_json
from vehicles.profiles import VehicleProfile, VehicleRegistry, FormationBinding


def fixture():
    profiles = [VehicleProfile(f"id-{i}", f"name-{i}", i, 1,
                               f"192.0.2.{i}", 14550, 15000+i,
                               True, "sitl", f"cal-{i}")
                for i in (1, 2, 3)]
    registry = VehicleRegistry(profiles, source_system_id=245)
    return VehicleConfiguration("127.0.0.1", 190, 1, registry,
                                FormationBinding("id-2", "id-1", "sitl"))


class RoleSnapshotTests(unittest.TestCase):
    def test_role_order_and_distinct_identity(self):
        cfg = fixture()
        snap = MissionRoleSnapshot.from_configuration(cfg, revision=1)
        self.assertEqual(snap.vehicle_ids, ("id-2", "id-1"))
        self.assertEqual(snap.names, ("name-2", "name-1"))
        self.assertEqual(snap.role_labels, (("leader", "name-2"), ("follower", "name-1")))
        self.assertEqual(snap.leader.calibration_ref, "cal-2")
        self.assertEqual(snap.follower.calibration_ref, "cal-1")

    def test_swap_replace_creates_new_proposal(self):
        cfg = fixture()
        first = MissionRoleSnapshot.from_configuration(cfg, revision=1)
        binding = cfg.binding.swapped(cfg.registry).replaced(
            cfg.registry, follower_vehicle_id="id-3")
        new = replace(cfg, binding=binding)
        second = MissionRoleSnapshot.from_configuration(new, revision=2)
        self.assertEqual(second.vehicle_ids, ("id-1", "id-3"))
        self.assertEqual(first.vehicle_ids, ("id-2", "id-1"))
        self.assertEqual(second.follower, cfg.registry.get("id-3"))
        self.assertFalse(first.matches_configuration(new, revision=2))

    def test_revision_and_content_match(self):
        cfg = fixture()
        snap = MissionRoleSnapshot.from_configuration(cfg, revision=3)
        self.assertTrue(snap.matches_configuration(import_json(export_json(cfg)), revision=3))
        self.assertFalse(snap.matches_configuration(cfg, revision=4))
        self.assertFalse(snap.matches_configuration(replace(cfg, heartbeat_rate_hz=2), revision=3))
        with self.assertRaises(FrozenInstanceError):
            snap.configuration_revision = 4

    def test_reject_missing_binding_and_invalid_revision(self):
        cfg = fixture()
        for revision in (0, -1, True, "1"):
            with self.subTest(revision=revision), self.assertRaises(ValueError):
                MissionRoleSnapshot.from_configuration(cfg, revision=revision)
        with self.assertRaises(ValueError):
            MissionRoleSnapshot.from_configuration(replace(cfg, binding=None), revision=1)

    def test_reject_invalid_role_names(self):
        for names in ((), ("a",), ("a", "a"), ("a", "b", "c"), ("a", ""), "ab", ("a", 2)):
            with self.subTest(names=names), self.assertRaises(ValueError):
                ordered_role_labels(names)


if __name__ == "__main__":
    unittest.main(verbosity=2)
