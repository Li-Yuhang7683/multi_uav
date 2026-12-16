"""Synthetic Cartesian arithmetic and static stage illustration tests."""
from dataclasses import replace
import math
import unittest

from state.vehicle_state import Vector3
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from vehicles.profiles import VehicleProfile, VehicleRegistry
from formation.relative_task import RelativeTask, HorizontalOffset
from formation.relative_sequence import STAGES
from formation.relative_preview import IllustrativePose, illustrate


class RelativePreviewTests(unittest.TestCase):
    def setUp(self):
        self.registry = VehicleRegistry(tuple(
            VehicleProfile(f"id-{i}",f"candidate-{i}",i,1,f"192.0.2.{i}",
                           14550,15000+i,True,"sitl") for i in (1,2)
        ),source_system_id=245)
        self.catalog = LocalizationCatalog(
            (MissionFrame("site","sitl","WORLD_FLU","origin","SITE_RELATIVE"),),
            (LocalizationAssignment("id-1","site"),LocalizationAssignment("id-2","site")))
        self.leader = IllustrativePose("id-1","site",Vector3(10,20,30),math.pi/2)
        self.follower = IllustrativePose("id-2","site",Vector3(12,24,29),0)
        self.task = RelativeTask("id-1","id-2","site",15,3,
                                 HorizontalOffset(3,-1),1,HorizontalOffset(5,1))

    def assert_vector(self,actual,expected):
        for a,b in zip(actual.as_tuple(),expected.as_tuple()):
            self.assertAlmostEqual(a,b,places=10)

    def preview(self,task=None,leader=None,follower=None):
        return illustrate(task or self.task,leader or self.leader,follower or self.follower,
                          self.catalog,self.registry)

    def test_cardinal_axes(self):
        for yaw,forward,left in (
            (0,(1,0,0),(0,1,0)),
            (math.pi/2,(0,1,0),(-1,0,0)),
            (-math.pi/2,(0,-1,0),(1,0,0)),
            (math.pi,(-1,0,0),(0,-1,0))):
            pose = replace(self.leader,position_m=Vector3(0,0,0),yaw_rad=yaw)
            self.assert_vector(pose.to_world(Vector3(1,0,0)),Vector3(*forward))
            self.assert_vector(pose.to_world(Vector3(0,1,0)),Vector3(*left))
            self.assert_vector(pose.to_world(Vector3(0,0,1)),Vector3(0,0,1))

    def test_roundtrip_noncardinal(self):
        pose = replace(self.leader,yaw_rad=.713)
        p = Vector3(-2,3,4)
        self.assert_vector(pose.to_relative(pose.to_world(p)),p)

    def test_nominal_stage_relationships(self):
        result = self.preview()
        self.assertEqual(tuple(s.stage for s in result),STAGES)
        expected = ((12,24,29),(12,24,33),(11,23,33),(11,23,31),(9,25,31))
        for stage,xyz in zip(result,expected):
            self.assert_vector(stage.world_position_m,Vector3(*xyz))
            self.assertAlmostEqual(stage.world_yaw_rad,math.radians(105))
        self.assertEqual(result[0].world_position_m,self.follower.position_m)

    def test_heading_wrap(self):
        leader = replace(self.leader,yaw_rad=math.radians(170))
        result = self.preview(task=replace(self.task,relative_yaw_deg=20),leader=leader)
        self.assertAlmostEqual(result[-1].world_yaw_rad,math.radians(-170))

    def test_equal_height_noop_and_reversed_ascent(self):
        follower = replace(self.follower,position_m=Vector3(12,24,33))
        result = self.preview(follower=follower)
        self.assert_vector(result[0].world_position_m,result[1].world_position_m)
        with self.assertRaises(ValueError):
            self.preview(follower=replace(follower,position_m=Vector3(12,24,34)))

    def test_mismatched_labels_and_invalid_pose(self):
        for follower in (replace(self.follower,frame_id="other"),
                         replace(self.follower,vehicle_id="id-1")):
            with self.assertRaises(ValueError):
                self.preview(follower=follower)
        for changes in ({"yaw_rad":True},{"yaw_rad":float("nan")},
                        {"yaw_rad":4},{"position_m":Vector3(1,2,float("inf"))}):
            with self.assertRaises(ValueError):
                replace(self.leader,**changes)

    def test_nonfinite_result_rejected(self):
        pose = replace(self.leader,position_m=Vector3(1e308,0,0),yaw_rad=0)
        with self.assertRaises(ValueError):
            pose.to_world(Vector3(1e308,0,0))


if __name__ == "__main__":
    unittest.main(verbosity=2)
