"""Synthetic Cartesian arithmetic and static stage illustration tests."""
from dataclasses import replace
import math
import unittest

from state.vehicle_state import Vector3
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from vehicles.profiles import VehicleProfile, VehicleRegistry
from formation.relative_task import RelativeTask, HorizontalOffset, RelativeWaypoint, RelativeWaypointTask
from formation.relative_sequence import STAGES
from formation.relative_preview import (
    IllustrativePose, illustrate, illustrate_waypoints, illustrate_reference,
)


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


    def waypoint_task(self, points):
        return RelativeWaypointTask("id-1", "id-2", "site", tuple(points))

    def test_waypoint_list_count_and_order(self):
        points = (RelativeWaypoint(1, 2, 3, 0),
                  RelativeWaypoint(-2, 4, -1, 15),
                  RelativeWaypoint(0, 0, 0, -120),
                  RelativeWaypoint(3, -1, 2, 180),
                  RelativeWaypoint(1, 2, 3, 0),
                  RelativeWaypoint(1, 2, 3, 10))
        for count in (1, 2, 6):
            task = self.waypoint_task(points[:count])
            result = illustrate_waypoints(task, self.leader, self.follower,
                                         self.catalog, self.registry)
            self.assertEqual(len(result), count)
            self.assertEqual(tuple(p.index for p in result), tuple(range(1, count+1)))
            for p, declared in zip(result, points):
                self.assert_vector(p.relative_position_m,
                                   Vector3(declared.forward_m, declared.left_m, declared.up_m))

    def test_waypoints_share_leader_reference_and_independent_height(self):
        points = (RelativeWaypoint(1, 2, 3, 0),
                  RelativeWaypoint(-2, 4, -1, 15),
                  RelativeWaypoint(0, 0, 0, -120))
        task = self.waypoint_task(points)
        result = illustrate_waypoints(task, self.leader, self.follower,
                                     self.catalog, self.registry)
        for p, xyz, yaw in zip(result, ((8,21,33),(6,18,29),(10,20,30)),
                               (90,105,-30)):
            self.assert_vector(p.world_position_m, Vector3(*xyz))
            self.assertAlmostEqual(math.degrees(p.world_yaw_rad), yaw)
        other = replace(self.follower, position_m=Vector3(-1,-2,-3))
        self.assertEqual(result, illustrate_waypoints(
            task, self.leader, other, self.catalog, self.registry))

    def test_waypoint_validation(self):
        p = RelativeWaypoint(1, 2, 0, 0)
        for bad in ((), [p], (object(),)):
            with self.assertRaises(ValueError):
                RelativeWaypointTask("id-1","id-2","site",bad)
        for args in ((True,0,0,0),(0,0,float("nan"),0),(0,float("inf"),0,0),
                     (0,0,0,181),(0,0,0,-181)):
            with self.assertRaises(ValueError):
                RelativeWaypoint(*args)
        with self.assertRaises(ValueError):
            RelativeWaypointTask("id-1","id-1","site",(p,))

    def test_waypoint_roles_frame_and_heading_wrap(self):
        task = self.waypoint_task((RelativeWaypoint(1,0,0,20),))
        leader = replace(self.leader, yaw_rad=math.radians(170))
        result = illustrate_waypoints(task, leader, self.follower,
                                     self.catalog, self.registry)
        self.assertAlmostEqual(math.degrees(result[0].world_yaw_rad), -170)
        for bad in (replace(self.follower, frame_id="other"),
                    replace(self.follower, vehicle_id="id-1")):
            with self.assertRaises(ValueError):
                illustrate_waypoints(task, leader, bad, self.catalog, self.registry)
        swapped = replace(task, leader_vehicle_id="id-2", follower_vehicle_id="id-1")
        result = illustrate_waypoints(swapped, self.follower, self.leader,
                                     self.catalog, self.registry)
        self.assert_vector(result[0].world_position_m, Vector3(13,24,29))


    def test_reference_alignment_keeps_entry_position(self):
        moved = replace(self.leader, position_m=Vector3(30,40,50), yaw_rad=0)
        for leader, yaw in ((self.leader,105),(moved,15)):
            result = illustrate_reference(leader,self.follower,
                                          mode="ALIGN_YAW",relative_yaw_deg=15)
            self.assert_vector(result.world_position_m, self.follower.position_m)
            self.assertAlmostEqual(math.degrees(result.world_yaw_rad),yaw)

    def test_reference_ascent_fixed_xy_relative_z(self):
        moved = replace(self.leader, position_m=Vector3(30,40,50), yaw_rad=0)
        for leader,z in ((self.leader,33),(moved,53)):
            result = illustrate_reference(leader,self.follower,mode="ASCEND",
                                          relative_yaw_deg=0,relative_height_m=3)
            self.assert_vector(result.world_position_m,Vector3(12,24,z))
            self.assertAlmostEqual(result.relative_position_m.z,3)

    def test_reference_transit_relative_xy_fixed_world_height(self):
        moved = replace(self.leader, position_m=Vector3(30,40,50), yaw_rad=0)
        for leader,xyz in ((self.leader,(8,21,33)),(moved,(31,42,33))):
            result = illustrate_reference(leader,self.follower,mode="TRANSIT",
                                          relative_yaw_deg=0,
                                          horizontal=HorizontalOffset(1,2),
                                          held_world_height_m=33)
            self.assert_vector(result.world_position_m,Vector3(*xyz))
            self.assertAlmostEqual(result.relative_position_m.x,1)
            self.assertAlmostEqual(result.relative_position_m.y,2)

    def test_reference_xyz_keeps_relative_offsets_across_poses(self):
        moved = replace(self.leader, position_m=Vector3(30,40,50),
                        yaw_rad=math.radians(170))
        for leader in (self.leader,moved):
            for height in (-1,0,3):
                result = illustrate_reference(leader,self.follower,mode="RELATIVE_XYZ",
                                              relative_yaw_deg=20,
                                              horizontal=HorizontalOffset(1,2),
                                              relative_height_m=height)
                self.assert_vector(result.relative_position_m,Vector3(1,2,height))
                self.assertAlmostEqual(result.world_position_m.z,leader.position_m.z+height)
                if leader is moved:
                    self.assertAlmostEqual(math.degrees(result.world_yaw_rad),-170)
        # Independent expected coordinates, not merely a round trip.
        result = illustrate_reference(self.leader,self.follower,mode="RELATIVE_XYZ",
                                      relative_yaw_deg=20,horizontal=HorizontalOffset(1,2),
                                      relative_height_m=-1)
        self.assert_vector(result.world_position_m,Vector3(8,21,29))

    def test_reference_invalid_inputs_rejected(self):
        for kwargs in (
            dict(mode="UNKNOWN"),
            dict(mode="ASCEND"),
            dict(mode="ASCEND",relative_height_m=0),
            dict(mode="ASCEND",relative_height_m=float("nan")),
            dict(mode="ALIGN_YAW",held_world_height_m=3),
            dict(mode="TRANSIT",horizontal=HorizontalOffset(1,2)),
            dict(mode="TRANSIT",horizontal=HorizontalOffset(1,2),held_world_height_m=True),
            dict(mode="RELATIVE_XYZ",horizontal=(1,2),relative_height_m=3),
            dict(mode="RELATIVE_XYZ",horizontal=HorizontalOffset(1,2),relative_height_m=3,
                 held_world_height_m=4),
        ):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                illustrate_reference(self.leader,self.follower,relative_yaw_deg=0,**kwargs)
        for entry in (replace(self.follower,frame_id="other"),
                      replace(self.follower,vehicle_id="id-1")):
            with self.assertRaises(ValueError):
                illustrate_reference(self.leader,entry,mode="ALIGN_YAW",relative_yaw_deg=0)
        with self.assertRaises(ValueError):
            illustrate_reference(self.leader,self.follower,mode="ALIGN_YAW",relative_yaw_deg=181)


if __name__ == "__main__":
    unittest.main(verbosity=2)
