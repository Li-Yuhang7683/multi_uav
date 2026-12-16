"""Synthetic point inspection regressions; not a flight safety test."""
from dataclasses import replace
import unittest

from geometry.fences import Point2, Rectangle, Circle, Polygon, FenceRegion, FenceCatalog
from geometry.inspection import classify_footprint, classify_region, inspect_point
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from state.vehicle_state import Vector3
from vehicles.profiles import VehicleProfile, VehicleRegistry


class PointInspectionTests(unittest.TestCase):
    def setUp(self):
        self.registry = VehicleRegistry(tuple(
            VehicleProfile(f"id-{i}",f"candidate-{i}",i,1,f"192.0.2.{i}",
                           14550,15000+i,True,"sitl") for i in (1,2)
        ),source_system_id=245)
        frame = MissionFrame("site","sitl","WORLD_FLU","origin","SITE_RELATIVE")
        self.localization = LocalizationCatalog((frame,),(
            LocalizationAssignment("id-1","site"),LocalizationAssignment("id-2","site")))
        self.shared = FenceRegion("shared","task","site","INCLUSION",
                                  Rectangle(Point2(-4,-4),Point2(4,4)),0,4)
        self.private = FenceRegion("private","task","site","INCLUSION",
                                   Rectangle(Point2(-2,-2),Point2(2,2)),0,4,"id-1")
        self.exclusion = FenceRegion("excluded","task","site","EXCLUSION",
                                     Circle(Point2(0,0),1),0,4)
        self.catalog = FenceCatalog((self.shared,self.private,self.exclusion))

    def inspect(self,point,*,vehicle="id-1",catalog=None,frame="site"):
        return inspect_point(self.catalog if catalog is None else catalog,
                             self.localization,self.registry,mission_id="task",
                             frame_id=frame,vehicle_id=vehicle,point=point)

    def test_rectangle_and_circle_exact_boundary(self):
        for footprint in (Rectangle(Point2(-1,-1),Point2(1,1)),Circle(Point2(0,0),1)):
            for xy,relation in (((0,0),"INSIDE"),((1,0),"BOUNDARY"),((2,0),"OUTSIDE")):
                self.assertEqual(classify_footprint(footprint,Point2(*xy)),relation)

    def test_concave_polygon_and_winding(self):
        vertices = tuple(Point2(x,y) for x,y in ((0,0),(3,0),(3,1),(1,1),(1,3),(0,3)))
        for ring in (vertices,tuple(reversed(vertices))):
            shape = Polygon(ring)
            for xy,relation in (((0.5,2),"INSIDE"),((2,2),"OUTSIDE"),
                                ((1,1),"BOUNDARY"),((1,2),"BOUNDARY"),((0,0),"BOUNDARY"),
                                ((-1,1),"OUTSIDE"),((2,0.5),"INSIDE")):
                self.assertEqual(classify_footprint(shape,Point2(*xy)),relation)

    def test_vertical_prism_boundaries(self):
        for xyz,relation in (((2,2,2),"INSIDE"),((2,2,0),"BOUNDARY"),
                             ((2,2,4),"BOUNDARY"),((2,2,-1),"OUTSIDE"),
                             ((4,0,2),"BOUNDARY"),((5,0,0),"OUTSIDE")):
            self.assertEqual(classify_region(self.shared,Vector3(*xyz)),relation)

    def test_scope_intersection_and_role_independent_selection(self):
        point = Vector3(3,0,2)
        a = self.inspect(point)
        b = self.inspect(point,vehicle="id-2")
        self.assertIn("VEHICLE_INCLUSION_NOT_INTERIOR",a.reasons)
        self.assertEqual(b.status,"POINT_MATCH_UNVERIFIED")
        self.assertEqual(b.reasons,())
        self.assertEqual(len(b.findings),2)
        self.assertIn("TASK_INCLUSION_NOT_INTERIOR",self.inspect(Vector3(5,0,2)).reasons)

    def test_exclusion_priority_and_inclusion_boundary(self):
        for point in (Vector3(0,0,2),Vector3(1,0,2),Vector3(0,0,0)):
            self.assertIn("EXCLUSION_CONTACT:excluded",self.inspect(point).reasons)
        self.assertIn("VEHICLE_INCLUSION_NOT_INTERIOR",self.inspect(Vector3(2,0,2)).reasons)
        self.assertEqual(self.inspect(Vector3(1.5,0,2)).status,"POINT_MATCH_UNVERIFIED")

    def test_union_of_strict_interiors(self):
        second = replace(self.shared,region_id="second",footprint=Rectangle(Point2(3,-4),Point2(6,4)))
        catalog = FenceCatalog((self.shared,second))
        for x in (0,3.5,4,5):
            self.assertEqual(self.inspect(Vector3(x,0,2),catalog=catalog).status,
                             "POINT_MATCH_UNVERIFIED")
        self.assertIn("TASK_INCLUSION_NOT_INTERIOR",
                      self.inspect(Vector3(6,0,2),catalog=catalog).reasons)

    def test_no_inclusion_is_not_a_match(self):
        result = self.inspect(Vector3(3,0,2),catalog=FenceCatalog((self.exclusion,)))
        self.assertEqual(result.status,"POINT_CONSTRAINT_VIOLATION")
        self.assertIn("INCLUSION_MISSING",result.reasons)

    def test_bad_inputs_fail_without_report(self):
        for point in (None,Vector3(True,0,2),Vector3(float("nan"),0,2),Vector3(0,10**400,2)):
            with self.assertRaises(ValueError):
                self.inspect(point)
        with self.assertRaises(ValueError):
            self.inspect(Vector3(1,1,2),frame="wrong")
        with self.assertRaises(ValueError):
            self.inspect(Vector3(1,1,2),vehicle="unknown")


if __name__ == "__main__":
    unittest.main(verbosity=2)
