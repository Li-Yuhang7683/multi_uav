"""Offline endpoint regressions for the original absolute target entry."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from communication.fleet_manager import FleetManager
from scripts.run_uav_target import make_single_config, verify_vehicle_endpoint


ROOT = Path(__file__).resolve().parents[1]


class TargetEndpointTests(unittest.TestCase):
    def setUp(self):
        self.config = json.loads((ROOT / "config/vehicles.json").read_text())

    def check_config(self, config, name):
        with TemporaryDirectory() as tmp:
            source = Path(tmp) / "source.json"
            target = Path(tmp) / "single.json"
            source.write_text(json.dumps(config))
            selected = make_single_config(target, name, source_path=source)
            fleet = FleetManager(str(target))
            self.assertFalse(fleet.is_open)
            client = verify_vehicle_endpoint(fleet, name, selected)
            self.assertFalse(client.is_open)
            return client

    def test_current_config_both_aircraft(self):
        for name, port, sys_id in (("body_4", 14551, 4), ("body_5", 14552, 5)):
            with self.subTest(name=name):
                client = self.check_config(self.config, name)
                vehicle = next(v for v in self.config["vehicles"] if v["name"] == name)
                self.assertEqual(client.local_address, (self.config["ground_ip"], port))
                self.assertEqual(client.remote_address, (vehicle["ip"], 14550))
                self.assertEqual(client.target_system_id, sys_id)
                self.assertEqual(client.target_component_id, 1)

    def test_changed_ips_do_not_require_source_changes(self):
        self.config["ground_ip"] = "192.0.2.10"
        for vehicle in self.config["vehicles"]:
            vehicle["ip"] = "192.0.2." + str(20 + vehicle["sys_id"])
        for name, port, sys_id in (("body_4", 14551, 4), ("body_5", 14552, 5)):
            with self.subTest(name=name):
                client = self.check_config(self.config, name)
                self.assertEqual(client.local_address, ("192.0.2.10", port))
                self.assertEqual(client.remote_address, ("192.0.2." + str(20 + sys_id), 14550))

    def test_original_identity_and_port_checks_remain(self):
        for key, value in (("sys_id", 6), ("comp_id", 2),
                           ("local_port", 14553), ("remote_port", 14551)):
            with self.subTest(key=key):
                config = json.loads(json.dumps(self.config))
                next(v for v in config["vehicles"] if v["name"] == "body_5")[key] = value
                with self.assertRaisesRegex(RuntimeError, "Unexpected vehicle endpoint"):
                    self.check_config(config, "body_5")

    def test_disabled_or_duplicate_selection_rejected(self):
        for duplicate in (False, True):
            with self.subTest(duplicate=duplicate):
                config = json.loads(json.dumps(self.config))
                selected = next(v for v in config["vehicles"] if v["name"] == "body_5")
                if duplicate:
                    config["vehicles"].append(dict(selected))
                else:
                    selected["enabled"] = False
                with self.assertRaisesRegex(RuntimeError, "Vehicle missing, duplicated or disabled"):
                    self.check_config(config, "body_5")


if __name__ == "__main__":
    unittest.main(verbosity=2)
