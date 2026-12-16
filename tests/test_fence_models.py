"""Synthetic site-fixed fence declarations; no real site or flight settings."""
from dataclasses import replace, FrozenInstanceError
import unittest

from geometry.fences import Point2, Rectangle, Circle, Polygon, FenceRegion, FenceCatalog
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from vehicles.profiles import VehicleProfile, VehicleRegistry


def polygon(*coords):
    return Polygon(tuple(Point2(x,y) for x,y in coords))


class FenceTests(unittest.TestCase):
    def setUp(self):
        self.registry = VehicleRegistry(tuple(
            VehicleProfile(f"id-{i}",f"candidate-{i}",i,1,f"192.0.2.{i}",
                           14550,15000+i,True,"sitl") for i in (1,2)
        ),source_system_id=245)
        frames = tuple(MissionFrame(name,"sitl","WORLD_FLU","origin-"+name,"SITE_RELATIVE")
                       for name in ("site-a","site-b"))
        self.localization = LocalizationCatalog(frames,(
            LocalizationAssignment("id-1","site-a"),
            LocalizationAssignment("id-2","site-a"),
            LocalizationAssignment("id-1","site-b")))
        self.rectangle = Rectangle(Point2(-2,-2),Point2(2,2))
        self.shared = FenceRegion("shared","task-a","site-a","INCLUSION",self.rectangle,-1,2)
        self.private = FenceRegion("private","task-a","site-a","EXCLUSION",
                                   Circle(Point2(0,0),1),0,1,"id-1")
        self.catalog = FenceCatalog((self.shared,self.private))

    def test_rectangle_circle_and_concave_polygon(self):
        self.assertEqual(self.rectangle.minimum,Point2(-2,-2))
        shape = polygon((0,0),(3,0),(3,1),(1,1),(1,3),(0,3))
        self.assertEqual(len(shape.vertices),6)
        self.assertEqual(Polygon(tuple(reversed(shape.vertices))).vertices,
                         tuple(reversed(shape.vertices)))
        self.assertEqual(self.private.footprint.radius_m,1)

    def test_invalid_rectangle_circle_and_points(self):
        for args in ((float("nan"),0),(True,0),(10**400,0)):
            with self.assertRaises(ValueError):
                Point2(*args)
        for corners in ((Point2(1,0),Point2(0,1)),(Point2(0,0),Point2(0,1))):
            with self.assertRaises(ValueError):
                Rectangle(*corners)
        for radius in (0,-1,True,float("inf")):
            with self.assertRaises(ValueError):
                Circle(Point2(0,0),radius)

    def test_invalid_polygon_topology(self):
        for coords in (
            ((0,0),(1,1),(2,2)),
            ((0,0),(2,2),(0,2),(2,0)),
            ((0,0),(2,0),(2,2),(1,0),(0,2)),
            ((0,0),(2,0),(2,2),(0,0)),
            ((0,0),(1,0),(2,0),(2,2),(0,2)),
            ((0,0),(4,0),(4,4),(1,4),(3,-1),(0,4)),
        ):
            with self.subTest(coords=coords),self.assertRaises(ValueError):
                polygon(*coords)
        with self.assertRaises(ValueError):
            Polygon([Point2(0,0),Point2(1,0),Point2(0,1)])

    def test_region_requires_explicit_scope_and_height(self):
        for changes in (
            {"z_min_m":2},{"z_max_m":-2},{"z_min_m":True},
            {"z_max_m":float("nan")},{"kind":"ALLOW_COLLISION"},
            {"frame_id":""},{"mission_id":""},{"vehicle_id":""},
            {"footprint":None},
        ):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                replace(self.shared,**changes)
        with self.assertRaises(FrozenInstanceError):
            self.shared.z_min_m = 0

    def test_task_and_vehicle_scope_keep_separate_regions(self):
        for vid,expected in (("id-1",(self.shared,self.private)),("id-2",(self.shared,))):
            self.assertEqual(self.catalog.select(self.localization,self.registry,
                mission_id="task-a",frame_id="site-a",vehicle_id=vid),expected)
        for mission,frame in (("task-b","site-a"),("task-a","site-b")):
            with self.assertRaises(ValueError):
                self.catalog.select(self.localization,self.registry,mission_id=mission,
                                    frame_id=frame,vehicle_id="id-1")

    def test_invalid_references_and_duplicate_id(self):
        with self.assertRaises(ValueError):
            FenceCatalog((self.shared,self.shared))
        for region in (replace(self.private,vehicle_id="unknown"),
                       replace(self.private,frame_id="unknown"),
                       replace(self.private,vehicle_id="id-2",frame_id="site-b")):
            with self.assertRaises(ValueError):
                FenceCatalog((region,)).validate_references(self.localization,self.registry)

    def test_disabled_vehicle_cannot_select(self):
        registry = VehicleRegistry(tuple(replace(p,enabled=False)
            if p.vehicle_id=="id-1" else p for p in self.registry.profiles.values()),
            source_system_id=245)
        with self.assertRaises(ValueError):
            self.catalog.select(self.localization,registry,mission_id="task-a",
                                frame_id="site-a",vehicle_id="id-1")


if __name__ == "__main__":
    unittest.main(verbosity=2)
