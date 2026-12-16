"""Configuration inspection regressions. No sockets or flight APIs."""
from contextlib import redirect_stdout
from dataclasses import replace
from io import StringIO
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from formation.configuration_inspection import inspect_configuration, main
from vehicles.configuration import migrate_configuration, parse_json
from vehicles.profiles import FormationBinding
from vehicles.store import ConfigurationStore

ROOT = Path(__file__).resolve().parents[1]


def fixture():
    config = {
        "ground_ip": "127.0.0.1", "source_system_id": 245,
        "source_component_id": 190, "heartbeat_rate_hz": 1,
        "vehicles": [
            {"name": name, "sys_id": i, "comp_id": 1,
             "ip": f"192.0.2.{i}", "remote_port": 14550, "local_port": 15000+i}
            for i, name in enumerate(("alpha", "beta", "gamma"), 1)
        ],
    }
    transforms = {"world_frame": "WORLD_FLU", "transforms": {
        name: {"calibrated": True, "local_x_yaw_deg": 0, "translation_m": [0,0,0]}
        for name in ("alpha","beta","gamma")
    }}
    cfg = migrate_configuration(config, transforms, environment="sitl")
    return replace(cfg, binding=FormationBinding("alpha","beta","sitl")), transforms


class InspectionTests(unittest.TestCase):
    def test_role_selection_remains_read_only(self):
        cfg, transforms = fixture()
        original = inspect_configuration(cfg, transforms)
        changed = replace(cfg, binding=cfg.binding.swapped(cfg.registry).replaced(
            cfg.registry, follower_vehicle_id="gamma"))
        report = inspect_configuration(changed, transforms)
        self.assertEqual(original["roles"]["leader"]["profile"]["name"], "alpha")
        self.assertEqual(report["roles"]["leader"]["profile"]["name"], "beta")
        self.assertEqual(report["roles"]["follower"]["profile"]["name"], "gamma")
        self.assertNotEqual(report["configuration_digest"], original["configuration_digest"])
        self.assertFalse(report["flight_authorized"])
        self.assertEqual(report["runtime_binding"], "NOT_ESTABLISHED")
        self.assertEqual(report["roles"]["leader"]["physical_identity"], "UNVERIFIED")
        self.assertIsNone(report["configuration_revision"])

    def test_calibration_metadata_not_authority(self):
        cfg, transforms = fixture()
        report = inspect_configuration(cfg, transforms)
        self.assertEqual(report["roles"]["leader"]["calibration_metadata"],
                         "DECLARATION_PRESENT_UNVERIFIED")
        transforms["transforms"]["alpha"]["translation_m"] = [0, 0, True]
        transforms["transforms"].pop("beta")
        report = inspect_configuration(cfg, transforms)
        self.assertEqual(report["roles"]["leader"]["calibration_metadata"], "MALFORMED_DECLARATION")
        self.assertEqual(report["roles"]["follower"]["calibration_metadata"], "REFERENCE_MISSING")
        self.assertFalse(report["flight_authorized"])

    def test_no_implicit_binding(self):
        cfg, transforms = fixture()
        with self.assertRaises(ValueError):
            inspect_configuration(replace(cfg, binding=None), transforms)

    def test_legacy_cli_reads_existing_files_without_changes(self):
        vp = ROOT/"config/vehicles.json"
        tp = ROOT/"config/transforms.json"
        before = vp.read_bytes(), tp.read_bytes()
        output = StringIO()
        with redirect_stdout(output):
            self.assertEqual(main(["--legacy-vehicles", str(vp), "--transforms", str(tp),
                "--environment", "indoor_mocap", "--leader", "body_5", "--follower", "body_4"]), 0)
        report = parse_json(output.getvalue())
        self.assertEqual(report["roles"]["leader"]["profile"]["name"], "body_5")
        self.assertEqual(report["roles"]["follower"]["profile"]["name"], "body_4")
        self.assertFalse(report["flight_authorized"])
        self.assertEqual((vp.read_bytes(), tp.read_bytes()), before)

    def test_journal_cli_uses_saved_revision(self):
        cfg, transforms = fixture()
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            journal = root/"journal.json"
            transform_file = root/"transforms.json"
            from vehicles.configuration import encode_json
            transform_file.write_text(encode_json(transforms))
            store = ConfigurationStore(journal)
            store.save(cfg, expected_revision=0, actor="test", reason="fixture")
            before = journal.read_bytes()
            output = StringIO()
            with redirect_stdout(output):
                self.assertEqual(main(["--journal",str(journal),"--transforms",str(transform_file)]), 0)
            report = parse_json(output.getvalue())
            self.assertEqual(report["configuration_revision"], 1)
            self.assertEqual(report["roles"]["leader"]["profile"]["name"], "alpha")
            self.assertFalse(report["flight_authorized"])
            self.assertEqual(journal.read_bytes(), before)


if __name__ == "__main__":
    unittest.main(verbosity=2)
