"""Offline configuration leases and role lifecycle regressions."""
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory
from concurrent.futures import ThreadPoolExecutor
import unittest

from vehicles.configuration import VehicleConfiguration
from vehicles.profiles import VehicleRegistry, VehicleProfile, FormationBinding
from vehicles.store import ConfigurationStore, ConfigurationInUse, RevisionConflict
from formation.mission_configuration import offline_role_session


def fixture():
    registry = VehicleRegistry([
        VehicleProfile(f"id-{i}", f"candidate-{i}", i, 1, f"192.0.2.{i}",
                       14550, 15000+i, True, "sitl", f"cal-{i}")
        for i in (1, 2, 3)
    ], source_system_id=245)
    return VehicleConfiguration("127.0.0.1", 190, 1, registry,
                                FormationBinding("id-1", "id-2", "sitl"))


class LeaseTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "journal.json"
        self.store = ConfigurationStore(self.path)
        self.cfg = fixture()

    def save(self, config, rev, store=None):
        return (store or self.store).save(config, expected_revision=rev,
                                         actor="test", reason="fixture")

    def test_pin_blocks_save_rollback_and_second_session(self):
        self.save(self.cfg, 0)
        self.save(self.cfg, 1)
        other = ConfigurationStore(self.path)
        before = self.path.read_bytes()
        with offline_role_session(self.store, expected_revision=2) as snapshot:
            self.assertEqual(snapshot.vehicle_ids, ("id-1", "id-2"))
            with self.assertRaises(ConfigurationInUse):
                self.save(self.cfg, 2, other)
            with self.assertRaises(ConfigurationInUse):
                other.rollback(1, expected_revision=2, actor="test", reason="rollback")
            with self.assertRaises(ConfigurationInUse):
                with offline_role_session(other, expected_revision=2):
                    self.fail("Unexpected second session")
            self.assertEqual(self.path.read_bytes(), before)
            self.assertEqual(other.current().revision, 2)
        self.assertEqual(self.save(self.cfg, 2, other).revision, 3)

    def test_exception_releases_lease(self):
        self.save(self.cfg, 0)
        with self.assertRaisesRegex(RuntimeError, "injected"):
            with offline_role_session(self.store, expected_revision=1):
                raise RuntimeError("injected")
        self.assertEqual(self.save(self.cfg, 1).revision, 2)

    def test_stale_empty_and_unbound_rejected_without_leak(self):
        with self.assertRaises(ValueError):
            with offline_role_session(self.store, expected_revision=0):
                self.fail("Empty journal accepted")
        self.save(replace(self.cfg, binding=None), 0)
        with self.assertRaises(RevisionConflict):
            with offline_role_session(self.store, expected_revision=0):
                self.fail("Stale revision accepted")
        with self.assertRaises(ValueError):
            with offline_role_session(self.store, expected_revision=1):
                self.fail("Unbound configuration accepted")
        self.assertEqual(self.save(self.cfg, 1).revision, 2)

    def test_replacement_only_between_sessions(self):
        self.save(self.cfg, 0)
        with offline_role_session(self.store, expected_revision=1) as first:
            changed = replace(self.cfg, binding=self.cfg.binding.swapped(
                self.cfg.registry).replaced(self.cfg.registry, follower_vehicle_id="id-3"))
            with self.assertRaises(ConfigurationInUse):
                self.save(changed, 1)
        self.save(changed, 1)
        with offline_role_session(self.store, expected_revision=2) as second:
            self.assertEqual(second.vehicle_ids, ("id-2", "id-3"))
            self.assertEqual(second.follower.calibration_ref, "cal-3")
            self.assertEqual(first.vehicle_ids, ("id-1", "id-2"))
            self.assertFalse(first.matches_configuration(changed, revision=2))

    def test_concurrent_writer_rejected_during_lease(self):
        self.save(self.cfg, 0)
        with offline_role_session(self.store, expected_revision=1):
            with ThreadPoolExecutor(max_workers=1) as pool:
                future = pool.submit(self.save, self.cfg, 1, ConfigurationStore(self.path))
                with self.assertRaises(ConfigurationInUse):
                    future.result(timeout=5)
        self.assertEqual(self.store.current().revision, 1)


if __name__ == "__main__":
    unittest.main(verbosity=2)
