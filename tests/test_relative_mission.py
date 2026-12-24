"""Route execution with deterministic samples, independent of telemetry and UI."""
import math
import unittest
from dataclasses import replace

from controller.final_arrival import FinalArrivalGate
from controller.relative_mission import PointArrival, RelativeLimits, RelativeMission, TICK_NS
from formation.relative_preview import IllustrativePose, preview_mixed_route
from formation.relative_sequence import MixedReviewStatus
from formation.relative_task import (
    HOLD, HorizontalOffset, MixedReviewPlan, RelativeWaypoint, RoutePoint, mixed_route,
)
from state.vehicle_state import Vector3


class RelativeMissionTests(unittest.TestCase):
    def setUp(self):
        self.limits = RelativeLimits.from_degrees(.3, 20, .05, .03, 5)
        self.leader = IllustrativePose("L", "WORLD_FLU", Vector3(0, 0, 1), 0.)
        self.child = IllustrativePose("F", "WORLD_FLU", Vector3(1, 0, 1.5), 0.)
        self.hold = RoutePoint(HOLD, HOLD, HOLD, HOLD)
        self.point = RoutePoint(1, 0, .5, 0)

    def observe(self, mission, tick, *, pose=None, ref=None, now=None, **kw):
        goal = mission.target(self.leader)
        ref = ref or goal
        return mission.observe(
            pose or self.child, goal.position_m, goal.yaw_rad, reference=ref.position_m,
            reference_yaw=ref.yaw_rad, now_ns=(tick if now is None else now)*TICK_NS,
            follower_ns=tick*TICK_NS, **kw)

    def test_per_point_motion_limits_and_tolerances_do_not_leak(self):
        a = PointArrival(xy_tolerance_m=.01,z_tolerance_m=.02,yaw_tolerance_deg=1,
                         dwell_s=.1, max_age_ms=60,max_gap_ms=150,
                         max_relative_speed_mps=.12,max_relative_yaw_rate_deg_s=10)
        b = PointArrival(dwell_s=.5)
        m = RelativeMission((self.point,self.point),self.limits,point_arrivals=(a,b),final_arrival=b.gate())
        m.advance(self.child,0)
        for i,p in enumerate((replace(self.child,position_m=Vector3(1.02,0,1.5)),
                              replace(self.child,position_m=Vector3(1,0,1.525)),
                              replace(self.child,yaw_rad=math.radians(1.5))),1):
            self.assertFalse(self.observe(m,i,pose=p)[0])
        self.assertEqual(self.observe(m,4,now=6),(True,False))
        self.assertEqual(m.intermediate_gate.reason,"SAMPLE_STALE")
        self.assertEqual(self.observe(m,7),(True,False))
        self.assertEqual(self.observe(m,9),(True,True))
        m.advance(self.child,9*TICK_NS)
        self.assertIsNone(m.intermediate_gate)
        self.assertTrue(self.observe(m,10,pose=p,require_stable=True)[0])
        self.assertFalse(m.arrived)
        self.assertEqual(m.final_arrival.limits.dwell_s,.5)

    def test_held_axis_trim_uses_entry_and_target_trim_tracks_moving_leader(self):
        leader = replace(self.leader, yaw_rad=math.pi/2)
        later = replace(self.leader, position_m=Vector3(4,3,2))
        m = RelativeMission((self.hold,self.point),self.limits)
        m.advance(self.child,0,leader_yaw=leader.yaw_rad)
        m.apply_trim((.01,.005,-.01,1),0)
        self.assertEqual(m.target(leader),m.target(later))
        self.assertEqual(m.target(later).position_m,Vector3(.995,.01,1.49))
        self.assertAlmostEqual(m.target(later).yaw_rad,math.radians(1))
        self.assertTrue(self.observe(m,1)[1])
        m.advance(self.child,TICK_NS,leader_yaw=leader.yaw_rad)
        self.assertEqual(m.trim,(0,0,0,0))
        m.apply_trim((.01,0,0,0),TICK_NS)
        self.assertAlmostEqual(m.target(leader).position_m.y,1.01)
        self.assertAlmostEqual(m.target(later).position_m.x,5.01)

    def test_static_illustration_assumes_exact_arrival_and_validates_pair(self):
        plan = MixedReviewPlan("L", "F", "WORLD_FLU", 90, 1.3, HorizontalOffset(2, 0),
                               .5, (RelativeWaypoint(.5, 1, .75, -170),))
        points = mixed_route(plan)
        mission = RelativeMission.from_plan(plan, self.limits)
        goals = dict(preview_mixed_route(plan, self.leader, self.child))
        self.assertEqual(tuple(goals), mission.sequence.labels)
        self.assertEqual(points[1], RoutePoint(HOLD, HOLD, 1.3, HOLD))
        self.assertEqual(goals["ALIGN_YAW"].world_position_m, self.child.position_m)
        self.assertEqual(goals["ASCEND"].world_position_m, Vector3(1, 0, 2.3))
        self.assertAlmostEqual(goals["ASCEND"].world_yaw_rad, math.pi/2)
        self.assertEqual(goals["P1"].world_position_m, Vector3(.5, 1, 1.75))
        self.assertAlmostEqual(goals["P1"].world_yaw_rad, math.radians(-170))
        for wrong in (replace(self.leader, vehicle_id="other"), replace(self.leader, frame_id="NED")):
            with self.assertRaises(ValueError):
                preview_mixed_route(plan, wrong, self.child)

    def test_reference_and_measured_pose_must_both_qualify_an_identical_next_goal(self):
        m = RelativeMission((self.point, self.point), self.limits)
        m.advance(self.child, 0)
        lag = replace(self.child, position_m=Vector3(1, 0, 1.418))
        self.assertEqual(self.observe(m, 1, ref=lag), (False, False))
        self.assertEqual(self.observe(m, 1, now=2), (False, False))
        self.assertEqual(self.observe(m, 2, pose=lag), (False, False))
        self.assertEqual(self.observe(m, 3), (True, True))
        self.assertIs(m.sequence.status, MixedReviewStatus.HOLDING)
        for entry, tick in ((lag, 3), (self.child, 2)):
            with self.assertRaises(ValueError):
                m.advance(entry, tick*TICK_NS)
        self.assertEqual(self.observe(m, 4, pose=lag), (False, False))
        with self.assertRaises(ValueError):
            m.advance(lag, 4*TICK_NS)
        self.assertEqual(self.observe(m, 5), (True, True))
        m.advance(self.child, 5*TICK_NS)
        self.assertEqual(self.observe(m, 5, now=6), (False, False))
        self.assertIs(m.sequence.status, MixedReviewStatus.REVIEWING)
        self.assertEqual(self.observe(m, 6), (True, True))
        self.assertIs(m.sequence.status, MixedReviewStatus.FINAL_HOLD)

    def test_ordinary_dwell_uses_feedback_time_and_keeps_anchor_across_future_edits(self):
        m = RelativeMission((self.hold, self.hold), self.limits, dwell_s=.1)
        m.advance(self.child, 0)
        self.assertEqual(self.observe(m, 1), (True, False))
        self.assertEqual(self.observe(m, 1, now=10), (True, False))
        self.assertEqual(m.arrival_s, 0)
        self.assertEqual(self.observe(m, 2, now=11), (True, False))
        m.update_future((self.hold, self.point))
        self.assertIs(m.point_entry, self.child)
        self.assertEqual(m.arrival_s, .05)
        self.assertEqual(self.observe(m, 3, now=12), (True, True))
        with self.assertRaises(ValueError):
            m.update_future((self.point,))
        self.assertEqual(m.points, (self.hold, self.point))
        m.update_future((self.hold,))
        self.assertEqual(m.arrival_s, 0)
        self.assertIs(m.sequence.status, MixedReviewStatus.REVIEWING)

    def test_last_role_change_revokes_stability_and_cannot_reuse_entry_sample(self):
        gate = FinalArrivalGate()
        m = RelativeMission((self.point,), self.limits, final_arrival=gate)
        m.advance(self.child, 0)
        for tick in range(1, 21):
            self.assertEqual(self.observe(m, tick, require_stable=True), (True, False))
        self.assertEqual(m.arrival_s, .95)
        self.assertEqual(self.observe(m, 20, now=21, require_stable=True), (True, False))
        self.assertEqual(self.observe(m, 22, require_stable=True), (True, True))
        self.assertIsNotNone(gate.qualified_ns)
        m.update_future((self.point, self.hold))
        self.assertIsNone(gate.qualified_ns)
        self.assertIs(m.sequence.status, MixedReviewStatus.HOLDING)
        self.assertFalse(m.arrived)
        self.assertEqual(self.observe(m, 23), (True, True))
        m.advance(self.child, 23*TICK_NS)
        self.assertEqual(self.observe(m, 23, require_stable=True), (False, False))
        self.assertEqual(self.observe(m, 24, require_stable=True), (True, False))
        self.assertEqual(m.arrival_s, 0)

    def test_invalid_samples_and_terminal_states_do_not_advance(self):
        m = RelativeMission((self.point, self.hold), self.limits)
        m.advance(self.child, TICK_NS)
        for tick, pose in ((0, self.child), (2, self.leader), (2, replace(self.child, frame_id="NED"))):
            with self.assertRaises(ValueError):
                self.observe(m, tick, pose=pose)
        self.assertEqual(self.observe(m, 3), (True, True))
        m.stop(fault=True)
        self.assertEqual(m.sequence.active_index, 0)
        self.assertIs(m.sequence.status, MixedReviewStatus.FAULT)
        with self.assertRaises(ValueError):
            m.target(self.leader)
        with self.assertRaises(ValueError):
            m.advance(self.child, 3*TICK_NS)
        with self.assertRaises(ValueError):
            m.update_future((self.point,))


if __name__ == "__main__":
    unittest.main()
