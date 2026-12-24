"""Offline waypoint edit contract and actual reference-generator integration."""
from dataclasses import replace
from types import SimpleNamespace
import math
import unittest
from controller.relative_navigator import RelativeNavigator, RelativeLimits
from controller.offboard_state_machine import OffboardPhase
from formation.relative_preview import IllustrativePose
from formation.relative_sequence import MixedSequenceReview, MixedReviewStatus
from formation.relative_task import MixedReviewPlan, HorizontalOffset, RelativeWaypoint
from formation.relative_waypoint_edit import WaypointEdit, edit_next_waypoint
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import Vector3


def plan(points=()):
    return MixedReviewPlan("body_5","body_4","WORLD_FLU",0,1.3,
                           HorizontalOffset(2,0),.5,points)


P1=RelativeWaypoint(2,1,.5,0)
P2=RelativeWaypoint(1,1,.6,20)
P3=RelativeWaypoint(2,-1,.5,10)


def arrive_prefix(points=()):
    seq=MixedSequenceReview(len(points))
    for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND"):
        seq=seq.confirm(stage).record_mock_arrival(stage)
    return seq


class WaypointEditTests(unittest.TestCase):
    def test_preserve_current_future_and_revision(self):
        original=plan((P1,P2))
        seq=arrive_prefix(original.waypoints)
        req=WaypointEdit("insert_next",P3,"DESCEND",0)
        updated,next_seq=edit_next_waypoint(original,seq,0,req,within=True)
        self.assertEqual(updated.waypoints,(P3,P1,P2))
        self.assertEqual(original.waypoints,(P1,P2))
        self.assertEqual(next_seq.active_stage,"DESCEND")
        self.assertEqual(next_seq.next_stage,"P1")
        with self.assertRaisesRegex(ValueError,"STALE"):
            edit_next_waypoint(updated,next_seq,1,req,within=True)

    def test_replace_future_point_and_extend_final_hold(self):
        mission=plan((P1,P2))
        seq=arrive_prefix(mission.waypoints).confirm("P1").record_mock_arrival("P1")
        edited,seq=edit_next_waypoint(mission,seq,4,
                                    WaypointEdit("replace_next",P3,"P1",4),within=True)
        self.assertEqual(edited.waypoints,(P1,P3))
        seq=seq.confirm("P2").record_mock_arrival("P2")
        self.assertIs(seq.status,MixedReviewStatus.FINAL_HOLD)
        edited,seq=edit_next_waypoint(edited,seq,5,
                                    WaypointEdit("insert_next",P2,"P2",5),within=True)
        self.assertEqual(edited.waypoints,(P1,P3,P2))
        self.assertEqual(seq.active_stage,"P2")
        self.assertEqual(seq.next_stage,"P3")

    def test_reject_before_descent_or_not_currently_arrived(self):
        mission=plan()
        seq=MixedSequenceReview(0).confirm("ALIGN_YAW").record_mock_arrival("ALIGN_YAW")
        with self.assertRaisesRegex(ValueError,"DESCEND"):
            edit_next_waypoint(mission,seq,0,WaypointEdit("insert_next",P1,"ALIGN_YAW",0),within=True)
        seq=arrive_prefix()
        with self.assertRaisesRegex(ValueError,"HOLD"):
            edit_next_waypoint(mission,seq,0,WaypointEdit("insert_next",P1,"DESCEND",0),within=False)
        with self.assertRaisesRegex(ValueError,"NO_NEXT"):
            edit_next_waypoint(mission,seq,0,WaypointEdit("replace_next",P1,"DESCEND",0),within=True)

    def test_actual_navigator_edits_do_not_activate_or_interrupt_stream(self):
        records=[]
        def sender(x,y,z,*,yaw):
            records.append((Vector3(x,-y,-z),-yaw))
            return True
        nav=RelativeNavigator(plan(),CoordinateTransform(0,Vector3(0,0,0)),
                              RelativeCoordinateValidator(),sender,
                              RelativeLimits(2,math.pi,.05,.03,.1))
        leader=IllustrativePose("body_5","WORLD_FLU",Vector3(0,0,1),0)
        follower=IllustrativePose("body_4","WORLD_FLU",Vector3(-1,0,1),0)
        now=1_000_000_000
        def feedback(offboard):
            return SimpleNamespace(armed=True,airborne=True,offboard=offboard,
                main_mode=6 if offboard else 3,heartbeat_fresh=True,landed_state_fresh=True)
        nav.start(leader,follower,feedback(False),SimpleNamespace(authorized=True),
                  now_ns=now,follower_sample_ns=now)
        def tick(*,offboard=True,follow=True,**kwargs):
            nonlocal now,follower
            now+=50_000_000
            if records and follow:
                pos,yaw=records[-1]
                follower=replace(follower,position_m=pos,yaw_rad=yaw)
            nav.update(leader,follower,feedback(offboard),now_ns=now,
                       follower_sample_ns=now,hover_ready=True,**kwargs)
        for _ in range(33):
            tick(offboard=False)
        self.assertIs(nav.fsm.phase,OffboardPhase.WAIT_OFFBOARD)
        tick()
        tick()
        for label in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND"):
            tick(next_requested=True)
            for _ in range(100):
                tick()
                if nav.within:
                    break
            self.assertEqual(nav.sequence.active_stage,label)
            self.assertTrue(nav.within)
        for _ in range(3):
            tick()
        original_target=nav.target
        count=len(records)
        req=WaypointEdit("insert_next",P1,"DESCEND",0)
        tick(waypoint_edit=req,next_requested=True)
        self.assertTrue(nav.last_waypoint_edit_result.accepted)
        self.assertEqual(nav.sequence.active_stage,"DESCEND")
        self.assertEqual(nav.sequence.next_stage,"P1")
        self.assertEqual(nav.target,original_target)
        self.assertEqual(len(records),count+1)
        tick(waypoint_edit=req)
        self.assertFalse(nav.last_waypoint_edit_result.accepted)
        self.assertEqual(len(nav.plan.waypoints),1)
        tick(next_requested=True)
        self.assertEqual(nav.sequence.active_stage,"P1")
        self.assertEqual(nav.target,Vector3(2,1,1.5))
        tick(waypoint_edit=WaypointEdit("insert_next",P2,"P1",1),follow=False)
        self.assertFalse(nav.last_waypoint_edit_result.accepted)
        self.assertFalse(nav.terminated)
        self.assertEqual(nav.streamer.get_statistics()["max_gap_ms"],50)


if __name__=="__main__":
    unittest.main()
