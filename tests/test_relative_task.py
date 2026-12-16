"""Synthetic task declaration tests; no operational coordinates or links."""
from dataclasses import replace, FrozenInstanceError
import unittest

from formation.relative_task import HorizontalOffset, RelativeTask
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from vehicles.profiles import VehicleProfile, VehicleRegistry


class RelativeTaskTests(unittest.TestCase):
    def setUp(self):
        self.registry = VehicleRegistry(tuple(
            VehicleProfile(f"id-{i}",f"candidate-{i}",i,1,f"192.0.2.{i}",
                           14550,15000+i,True,"sitl") for i in (1,2)
        ),source_system_id=245)
        frame = MissionFrame("site","sitl","WORLD_FLU","origin","SITE_RELATIVE")
        self.localization = LocalizationCatalog((frame,),(
            LocalizationAssignment("id-1","site"),
            LocalizationAssignment("id-2","site")))
        self.task = RelativeTask("id-1","id-2","site",0,3,
                                 HorizontalOffset(4,-2),1,HorizontalOffset(5,1))

    def test_explicit_independent_offsets(self):
        self.assertEqual(self.task.first_horizontal,HorizontalOffset(4,-2))
        self.assertEqual(self.task.final_horizontal,HorizontalOffset(5,1))
        self.assertEqual(self.task.relative_yaw_deg,0)
        with self.assertRaises(FrozenInstanceError):
            self.task.upper_height_m = 4

    def test_numeric_and_height_order_validation(self):
        for changes in ({"relative_yaw_deg":181},{"relative_yaw_deg":True},
                        {"upper_height_m":0},{"upper_height_m":float("inf")},
                        {"lower_height_m":3},{"lower_height_m":4},
                        {"lower_height_m":10**400},{"first_horizontal":None}):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                replace(self.task,**changes)
        for args in ((True,0),(0,float("nan"))):
            with self.assertRaises(ValueError):
                HorizontalOffset(*args)

    def test_identity_and_frame_references(self):
        self.task.validate_references(self.localization,self.registry)
        swapped = replace(self.task,leader_vehicle_id="id-2",follower_vehicle_id="id-1")
        swapped.validate_references(self.localization,self.registry)
        with self.assertRaises(ValueError):
            replace(self.task,follower_vehicle_id="id-1")
        for changes in ({"follower_vehicle_id":"unknown"},{"frame_id":"unknown"}):
            with self.assertRaises(ValueError):
                replace(self.task,**changes).validate_references(self.localization,self.registry)

    def test_disabled_and_missing_assignment_rejected(self):
        registry = VehicleRegistry(tuple(
            replace(p,enabled=False) if p.vehicle_id=="id-2" else p
            for p in self.registry.profiles.values()),source_system_id=245)
        with self.assertRaises(ValueError):
            self.task.validate_references(self.localization,registry)
        catalog = replace(self.localization,assignments=self.localization.assignments[:1])
        with self.assertRaises(ValueError):
            self.task.validate_references(catalog,self.registry)


if __name__ == "__main__":
    unittest.main(verbosity=2)
