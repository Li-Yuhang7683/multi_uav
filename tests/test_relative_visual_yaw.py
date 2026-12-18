"""Integrated synthetic dual navigation and final vision correction; no UDP."""
import math
import unittest
from dataclasses import replace
from types import SimpleNamespace

from controller.relative_navigator import RelativeNavigator, RelativeLimits
from controller.relative_visual_yaw import RelativeVisualYawTrial
from controller.offboard_state_machine import OffboardPhase
from formation.relative_preview import IllustrativePose
from formation.relative_sequence import MixedReviewStatus
from formation.relative_task import MixedReviewPlan, HorizontalOffset, RelativeWaypoint
from formation.relative_waypoint_edit import WaypointEdit
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import Vector3
from state.yaw_state import yaw_error, local_to_world_yaw, wrap_angle
from vision.target_stream import VisionObservation, VisionTarget
from vision.yaw_alignment_preview import VisualYawParameters
from scripts.relative_console import RelativeStatus
from scripts.relative_tui import panel_lines

DT = 50_000_000
PARAMS = VisualYawParameters(-1,.3,.25,.5,2,15)
TRANSFORM = CoordinateTransform(math.radians(37),Vector3(.2,-.1,.3))


class RelativeVisionTests(unittest.TestCase):
    def setUp(self):
        self.plan = MixedReviewPlan("body_5","body_4","WORLD_FLU",90,1.3,
            HorizontalOffset(2,0),.5,(RelativeWaypoint(1,1,.7,20),))
        self.trial = RelativeVisualYawTrial(PARAMS,tag_id=0,duration_s=15)
        self.records=[]
        self.now=1_000_000_000
        self.leader=IllustrativePose("body_5","WORLD_FLU",Vector3(0,0,1),math.radians(157))
        self.follower=IllustrativePose("body_4","WORLD_FLU",Vector3(-1,0,1),0)
        def send(x,y,z,*,yaw):
            self.records.append((self.now,TRANSFORM.local_to_world_position(Vector3(x,y,z)),
                                 local_to_world_yaw(TRANSFORM,yaw),yaw))
            return True
        self.nav=RelativeNavigator(self.plan,TRANSFORM,RelativeCoordinateValidator(),send,
                                   RelativeLimits(2,math.pi,.05,.03,math.radians(5)),
                                   visual_trial=self.trial)

    def feedback(self,offboard):
        return SimpleNamespace(heartbeat_fresh=True,landed_state_fresh=True,armed=True,
                               airborne=True,offboard=offboard,main_mode=6 if offboard else 3)

    def tick(self, *, offboard=True, next_requested=False, edit=None, error=8,
             valid=True, tag=0, continuity=1, receipt=None, follow=True):
        self.now+=DT
        if follow and self.records:
            _,p,y,_=self.records[-1]
            self.follower=replace(self.follower,position_m=p,yaw_rad=y)
        t=VisionTarget(self.now,self.now,tag,(0,0,200),0,error,error,False) if valid else None
        o=VisionObservation(self.now,True,t,self.now-1 if receipt is None else receipt,
                            continuity,"" if valid else "INVALID_TARGET")
        return self.nav.update(self.leader,self.follower,self.feedback(offboard),
            now_ns=self.now,follower_sample_ns=self.now,next_requested=next_requested,
            waypoint_edit=edit,vision_observation=o)

    def enter(self):
        self.nav.start(self.leader,self.follower,self.feedback(False),
            SimpleNamespace(authorized=True),now_ns=self.now,follower_sample_ns=self.now)
        for _ in range(33):
            self.tick(offboard=False)
        self.assertIs(self.nav.fsm.phase,OffboardPhase.WAIT_OFFBOARD)
        self.tick()

    def reach(self,stage,*,valid=True):
        self.tick(next_requested=True,valid=valid)
        for _ in range(150):
            if self.nav.within and self.nav.sequence.status in (
                    MixedReviewStatus.HOLDING,MixedReviewStatus.FINAL_HOLD):
                break
            self.tick(valid=valid)
        self.assertFalse(self.nav.terminated,self.nav.reason)
        self.assertEqual(self.nav.sequence.active_stage,stage)
        self.assertTrue(self.nav.within)

    def final_arrival(self,*,valid=True):
        self.enter()
        for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND"):
            self.reach(stage,valid=valid)
            self.assertEqual(self.trial.phase,"WAIT_FINAL_ARRIVAL")
            self.assertEqual(self.trial.offset_deg,0)
        # P1 is the actual final waypoint; reaching DESCEND did not activate.
        self.reach("P1",valid=valid)
        self.assertIs(self.nav.sequence.status,MixedReviewStatus.FINAL_HOLD)
        self.assertEqual(self.trial.phase,"WAIT_VISUAL_TARGET")
        self.assertEqual(self.trial.offset_deg,0)
        self.assertIs(self.nav.visual,self.trial)

    def test_final_arrival_prime_response_and_dynamic_leader(self):
        self.final_arrival()
        stream=self.nav.streamer
        self.tick()
        self.assertEqual(self.trial.phase,"VISUAL_YAW")
        self.assertEqual(self.trial.offset_deg,0)
        for _ in range(10):
            self.tick(error=8)
        self.assertGreater(self.trial.offset_deg,0)
        # The final P1 nominal relative angle is +20; vision changes that,
        # while the WORLD heading crosses the wrap when the leader turns.
        old_offset=self.trial.offset_deg
        self.leader=replace(self.leader,
            position_m=Vector3(.03,.02,1.01),yaw_rad=math.radians(163))
        self.tick(error=8)
        self.assertAlmostEqual(self.nav.target.x,
            self.leader.to_world(Vector3(1,1,.7)).x)
        self.assertEqual(self.nav.target,self.leader.to_world(Vector3(1,1,.7)))
        expected=wrap_angle(self.leader.yaw_rad+math.radians(20+self.trial.offset_deg))
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw,expected),0)
        self.assertGreaterEqual(self.trial.offset_deg,old_offset)
        self.assertIs(self.nav.streamer,stream)
        self.assertEqual(stream.get_statistics()["max_gap_ms"],50)
        self.assertEqual(stream.sent_count,len(self.records))
        for _ in range(40):
            self.tick(error=-8)
        self.assertLess(self.trial.offset_deg,old_offset)

    def test_loss_freezes_relative_offset_and_mode_exit(self):
        self.final_arrival()
        self.tick()
        self.tick()
        offset=self.trial.offset_deg
        self.tick(valid=False,continuity=2)
        self.assertTrue(self.trial.takeover_required)
        self.assertEqual(self.trial.reason,"VISION_LOST_TAKEOVER")
        self.leader=replace(self.leader,position_m=Vector3(.02,0,1),
                            yaw_rad=math.radians(159))
        self.tick(error=-20,continuity=2)
        self.assertEqual(self.trial.offset_deg,offset)
        self.assertEqual(self.nav.target,self.leader.to_world(Vector3(1,1,.7)))
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw,
            self.leader.yaw_rad+math.radians(20+offset)),0)
        n=len(self.records)
        self.tick(offboard=False)
        self.assertEqual(self.nav.reason,"MODE_EXIT")
        self.assertEqual(len(self.records),n)

    def test_invalid_and_old_tag_wait_then_timeout(self):
        self.final_arrival(valid=False)
        arrived=self.now
        self.tick(receipt=arrived-1)
        self.assertEqual(self.trial.phase,"WAIT_VISUAL_TARGET")
        for _ in range(200):
            self.tick(tag=1)
        self.assertEqual(self.trial.reason,"VISION_WAIT_TIMEOUT_TAKEOVER")
        self.assertEqual(self.trial.offset_deg,0)
        for _ in range(200):
            self.tick()
        self.assertEqual(self.nav.reason,"VISUAL_TAKEOVER_TIMEOUT")

    def test_new_waypoint_suspends_until_next_final(self):
        self.final_arrival()
        self.tick()
        for _ in range(10):
            self.tick()
        offset=self.trial.offset_deg
        new=RelativeWaypoint(.8,1.2,.85,-30)
        req=WaypointEdit("insert_next",new,"P1",self.nav.waypoint_revision)
        self.tick(edit=req,next_requested=True)
        self.assertTrue(self.nav.last_waypoint_edit_result.accepted)
        self.assertEqual(self.nav.sequence.active_stage,"P1")
        self.assertEqual(self.trial.phase,"WAIT_NEXT_WAYPOINT")
        self.tick(error=-8)
        self.assertEqual(self.trial.offset_deg,offset)
        self.reach("P2")
        self.assertEqual(self.trial.phase,"WAIT_VISUAL_TARGET")
        self.assertEqual(self.trial.offset_deg,0)
        self.tick()
        self.assertEqual(self.trial.phase,"VISUAL_YAW")
        self.assertEqual(self.nav.target,self.leader.to_world(Vector3(.8,1.2,.85)))
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw,
                                       self.leader.yaw_rad+math.radians(-30)),0)

    def test_discontinuity_and_no_edit_after_takeover(self):
        self.final_arrival()
        self.tick()
        self.tick(continuity=2)
        self.assertTrue(self.trial.takeover_required)
        req=WaypointEdit("insert_next",RelativeWaypoint(.8,1.2,.85,-30),
                         "P1",self.nav.waypoint_revision)
        self.tick(edit=req)
        self.assertFalse(self.nav.last_waypoint_edit_result.accepted)
        self.assertEqual(self.nav.sequence.active_stage,"P1")
        self.assertEqual(self.nav.last_waypoint_edit_result.reason,"VISUAL_TAKEOVER_REQUIRED")

    def test_duration_and_console_takeover(self):
        self.final_arrival()
        self.tick()
        for _ in range(300):
            self.tick(error=0)
        self.assertTrue(self.trial.takeover_required)
        self.assertEqual(self.trial.reason,"TRIAL_DURATION_TAKEOVER")
        status=RelativeStatus.capture(self.nav,self.follower)
        lines=panel_lines(status,leader_id="body_5",follower_id="body_4",
                          follower_xyz=self.follower.position_m.as_tuple(),ready=None,armed=None)
        self.assertIn("RC: switch follower to Position now",lines)
        self.assertTrue(any("Relative yaw offset:" in line for line in lines))

    def test_no_final_activation_when_not_measured(self):
        self.enter()
        for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND"):
            self.reach(stage)
        self.tick(next_requested=True)
        for _ in range(40):
            self.tick(follow=False)
        self.assertEqual(self.trial.phase,"WAIT_FINAL_ARRIVAL")
        self.assertEqual(self.trial.offset_deg,0)

    def test_tracking_deviation_takes_over_without_fence(self):
        self.final_arrival()
        self.tick()
        self.follower=replace(self.follower,position_m=Vector3(
            self.nav.reference.x+.3,self.nav.reference.y,self.nav.reference.z))
        self.tick(follow=False)
        self.assertEqual(self.trial.reason,"POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertFalse(self.nav.terminated)


if __name__=="__main__":
    unittest.main()
