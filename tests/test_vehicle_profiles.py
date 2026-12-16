"""Offline configuration tests using synthetic fixtures and read-only migration."""
import json
from dataclasses import replace
from pathlib import Path
import unittest

from vehicles.profiles import VehicleProfile, VehicleRegistry, FormationBinding
from vehicles.legacy import migrate_legacy

ROOT = Path(__file__).resolve().parents[1]


def profile(i, **kwargs):
    p = VehicleProfile(
        vehicle_id=f"vehicle-{i}", name=f"candidate-{i}",
        sys_id=i, comp_id=1, ip=f"192.0.2.{i}",
        remote_port=14550, local_port=15000+i, enabled=True,
        environment="sitl", calibration_ref=None,
    )
    return replace(p, **kwargs)


class RegistryTests(unittest.TestCase):
    def registry(self, *profiles):
        return VehicleRegistry(profiles, source_system_id=245)

    def test_pair_swap_replacement_and_order(self):
        a,b,c = (profile(i) for i in (1,2,3))
        reg = self.registry(a,b,c)
        binding = FormationBinding(b.vehicle_id,a.vehicle_id,"sitl")
        self.assertEqual(binding.resolve(reg), (b,a))
        self.assertEqual(binding.swapped(reg).resolve(reg), (a,b))
        self.assertEqual(binding.replaced(reg, follower_vehicle_id=c.vehicle_id).resolve(reg), (b,c))
        self.assertEqual(binding.resolve(reg), (b,a))

    def test_reject_invalid_pair(self):
        a,b,c,d = profile(1),profile(2,enabled=False),profile(3,environment="indoor_mocap"),profile(4)
        reg = self.registry(a,b,c,d)
        for follower in (a.vehicle_id,b.vehicle_id,c.vehicle_id,"missing"):
            with self.subTest(follower=follower), self.assertRaises(ValueError):
                FormationBinding(a.vehicle_id,follower,"sitl").resolve(reg)
        binding = FormationBinding(a.vehicle_id,d.vehicle_id,"sitl")
        with self.assertRaises(ValueError):
            binding.replaced(reg, follower_vehicle_id="")

    def test_reject_identity_and_endpoint_conflicts(self):
        a,b = profile(1),profile(2)
        for changes in (
            {"vehicle_id":a.vehicle_id}, {"name":a.name}, {"sys_id":a.sys_id},
            {"local_port":a.local_port}, {"ip":a.ip}, {"sys_id":245},
            {"sys_id":a.sys_id,"enabled":False},
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.registry(a,replace(b,**changes))

    def test_strict_profile_validation(self):
        for changes in (
            {"sys_id":True},{"sys_id":0},{"comp_id":256},{"local_port":0},
            {"remote_port":65536},{"ip":"not-an-ip"},{"enabled":"true"},
            {"vehicle_id":""},{"environment":"unknown"},{"name":"a b"},
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                profile(1,**changes)

    def test_immutable_registry(self):
        a = profile(1)
        reg = self.registry(a)
        with self.assertRaises(TypeError):
            reg.profiles["new"] = a
        with self.assertRaises(AttributeError):
            reg.profiles = {}

    def test_legacy_migration_read_only(self):
        for folder,environment in (("config","indoor_mocap"),("config/sitl","sitl")):
            with self.subTest(folder=folder):
                vp = ROOT/folder/"vehicles.json"
                tp = ROOT/folder/"transforms.json"
                original = (vp.read_bytes(),tp.read_bytes())
                legacy,transforms = map(json.loads,original)
                reg = migrate_legacy(legacy,transforms,environment=environment)
                self.assertEqual(len(reg.profiles),len(legacy["vehicles"]))
                self.assertEqual(reg.source_system_id,legacy["source_system_id"])
                for entry in legacy["vehicles"]:
                    p = reg.get(entry["name"])
                    for field in ("name","sys_id","comp_id","ip","local_port","remote_port"):
                        self.assertEqual(getattr(p,field),entry[field])
                    self.assertEqual(p.calibration_ref,entry["name"])
                    self.assertEqual(p.environment,environment)
                self.assertEqual((vp.read_bytes(),tp.read_bytes()),original)


if __name__ == "__main__":
    unittest.main(verbosity=2)
