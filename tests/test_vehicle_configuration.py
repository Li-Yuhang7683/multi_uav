"""Pure configuration and temporary-directory storage regressions."""
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier
import unittest
from unittest.mock import patch

from vehicles.configuration import (VehicleConfiguration, from_dict, to_dict,
                                    export_json, import_json, migrate_configuration)
from vehicles.profiles import VehicleProfile, VehicleRegistry, FormationBinding
from vehicles.store import ConfigurationStore, RevisionConflict

ROOT = Path(__file__).resolve().parents[1]


def fixture():
    profiles = [
        VehicleProfile(f"v{i}", f"aircraft-{i}", i, 1, f"192.0.2.{i}",
                       14550, 15000+i, True, "sitl") for i in (1, 2, 3)
    ]
    registry = VehicleRegistry(profiles, source_system_id=245)
    return VehicleConfiguration("127.0.0.1", 190, 1, registry,
                                FormationBinding("v2", "v1", "sitl"))


class ConfigurationTests(unittest.TestCase):
    def test_round_trip(self):
        original = fixture()
        restored = import_json(export_json(original))
        self.assertEqual(to_dict(restored), to_dict(original))
        self.assertEqual(restored.binding.resolve(restored.registry)[0].vehicle_id, "v2")

    def test_reject_malformed_import(self):
        for change in (
            lambda d: d.update(schema_version=2),
            lambda d: d.update(schema_version=True),
            lambda d: d.update(extra="unknown"),
            lambda d: d["vehicles"][0].update(sys_id=True),
            lambda d: d["vehicles"][0].update(extra=True),
            lambda d: d["vehicles"].append(d["vehicles"][0]),
            lambda d: d["binding"].update(follower_vehicle_id="missing"),
            lambda d: d["ground"].update(heartbeat_rate_hz=float("nan")),
            lambda d: d["ground"].update(heartbeat_rate_hz=True),
            lambda d: d["ground"].update(source_component_id=0),
        ):
            data = to_dict(fixture())
            change(data)
            with self.subTest(data=data), self.assertRaises(ValueError):
                from_dict(data)
        for raw in ('{"schema_version":1,"schema_version":1}', '{"a":NaN}', '{'):
            with self.assertRaises(ValueError):
                import_json(raw)

    def test_legacy_round_trip_without_activation(self):
        for folder, env in (("config","indoor_mocap"), ("config/sitl","sitl")):
            vp, tp = ROOT/folder/"vehicles.json", ROOT/folder/"transforms.json"
            before = vp.read_bytes(), tp.read_bytes()
            legacy, transforms = map(json.loads, before)
            cfg = migrate_configuration(legacy, transforms, environment=env)
            self.assertEqual(cfg.ground_ip, legacy["ground_ip"])
            self.assertEqual(cfg.source_component_id, legacy["source_component_id"])
            self.assertEqual(cfg.heartbeat_rate_hz, legacy["heartbeat_rate_hz"])
            self.assertIsNone(cfg.binding)
            self.assertEqual(to_dict(import_json(export_json(cfg))), to_dict(cfg))
            self.assertEqual((vp.read_bytes(), tp.read_bytes()), before)


class StoreTests(unittest.TestCase):
    def setUp(self):
        self.temp = TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.path = Path(self.temp.name)/"journal.json"
        self.store = ConfigurationStore(self.path)
        self.cfg = fixture()

    def save(self, config, expected):
        return self.store.save(config, expected_revision=expected, actor="test", reason="update")

    def test_save_reload_rollback(self):
        self.assertIsNone(self.store.current())
        first = self.save(self.cfg, 0)
        changed = replace(self.cfg, binding=self.cfg.binding.swapped(self.cfg.registry))
        second = self.save(changed, 1)
        third = self.store.rollback(1, expected_revision=2, actor="test", reason="restore")
        self.assertEqual((first.revision, second.revision, third.revision), (1,2,3))
        self.assertEqual(third.rollback_from, 1)
        restored = ConfigurationStore(self.path)
        self.assertEqual(to_dict(restored.current().config), to_dict(self.cfg))
        self.assertEqual([r.revision for r in restored.history()], [1,2,3])
        self.assertEqual(self.path.stat().st_mode & 0o777, 0o600)

    def test_stale_revision_and_bad_rollback_no_change(self):
        self.save(self.cfg, 0)
        before = self.path.read_bytes()
        with self.assertRaises(RevisionConflict):
            self.save(self.cfg, 0)
        with self.assertRaises(ValueError):
            self.store.rollback(1, expected_revision=1, actor="test", reason="invalid")
        self.assertEqual(self.path.read_bytes(), before)

    def test_replace_failure_preserves_old_file(self):
        self.save(self.cfg, 0)
        before = self.path.read_bytes()
        with patch("vehicles.store.os.replace", side_effect=OSError("injected")):
            with self.assertRaises(OSError):
                self.save(self.cfg, 1)
        self.assertEqual(self.path.read_bytes(), before)
        self.assertEqual(list(self.path.parent.glob("*.tmp")), [])

    def test_invalid_existing_file_not_overwritten(self):
        self.path.write_text('{"vehicles":[]}', encoding="utf-8")
        before = self.path.read_bytes()
        with self.assertRaises(ValueError):
            self.save(self.cfg, 0)
        self.assertEqual(self.path.read_bytes(), before)

    def test_two_writers_same_revision(self):
        self.save(self.cfg, 0)
        barrier = Barrier(2)
        def writer():
            barrier.wait(timeout=5)
            try:
                self.save(self.cfg, 1)
                return "saved"
            except RevisionConflict:
                return "conflict"
        with ThreadPoolExecutor(max_workers=2) as pool:
            futures = [pool.submit(writer) for _ in range(2)]
            results = [f.result(timeout=10) for f in futures]
        self.assertCountEqual(results, ["saved", "conflict"])
        self.assertEqual(self.store.current().revision, 2)

    def test_corrupt_history_rejected(self):
        self.save(self.cfg, 0)
        data = json.loads(self.path.read_text())
        data["history"][0]["revision"] = 2
        self.path.write_text(json.dumps(data))
        with self.assertRaises(ValueError):
            self.store.current()


if __name__ == "__main__":
    unittest.main(verbosity=2)
