"""Integration tests of the actual relative navigator and entry, no sockets."""
import math
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import patch
from controller.flight_feedback import FlightFeedback
from controller.relative_navigator import RelativeNavigator,RelativeLimits
from controller.offboard_state_machine import OffboardPhase
from formation.relative_preview import IllustrativePose
from formation.relative_task import MixedReviewPlan,HorizontalOffset,RelativeWaypoint
from formation.relative_sequence import MixedReviewStatus
from safety.target_guard import FlightBounds,TargetGuard
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import Vector3
from state.yaw_state import yaw_error
from scripts.run_uav_relative_target import main


class RelativeNavigatorTests(unittest.TestCase):
    def setUp(self):
        self.plan=MixedReviewPlan("body_5","body_4","WORLD_FLU",0,1,HorizontalOffset(1,0),
                                  .5,(RelativeWaypoint(1,1,.5,20),))
        self.transform=CoordinateTransform(0,Vector3(0,0,0))
        self.guard=TargetGuard(FlightBounds(Vector3(-10,-10,-10),Vector3(10,10,10),0))
        self.records=[]
        def sender(x,y,z,*,yaw):
            self.records.append((Vector3(x,-y,-z),-yaw))
            return True
        self.nav=RelativeNavigator(self.plan,self.transform,self.guard,sender,
                                   RelativeLimits(2,math.pi,.1,.1,.1))
        self.leader=IllustrativePose("body_5","WORLD_FLU",Vector3(0,0,1),0)
        self.follower=IllustrativePose("body_4","WORLD_FLU",Vector3(-1,0,1),0)
        self.now=1_000_000_000

    def fb(self,offboard=False):
        return FlightFeedback(True,True,offboard,6 if offboard else 3,0,
                              "OFFBOARD" if offboard else "POSCTL",True,True)

    def tick(self,*,offboard=True,next_requested=False,follow=True):
        self.now+=50_000_000
        if follow and self.records:
            p,y=self.records[-1]
            self.follower=replace(self.follower,position_m=p,yaw_rad=y)
        return self.nav.update(self.leader,self.follower,self.fb(offboard),
                               now_ns=self.now,next_requested=next_requested)

    def enter(self):
        self.nav.start(self.leader,self.follower,self.fb(),SimpleNamespace(authorized=True),
                       now_ns=self.now)
        for _ in range(33):
            self.tick(offboard=False)
        self.assertIs(self.nav.fsm.phase,OffboardPhase.WAIT_OFFBOARD)
        self.tick()
        self.assertIsNotNone(self.nav.entry)

    def reach(self,stage):
        for _ in range(100):
            self.tick()
            if (self.nav.sequence.status in (MixedReviewStatus.HOLDING,MixedReviewStatus.FINAL_HOLD)
                    and self.nav.within):
                break
        self.assertFalse(self.nav.terminated,self.nav.reason)
        self.assertEqual(self.nav.sequence.active_stage,stage)
        self.assertTrue(self.nav.within)

    def test_full_sequence_moving_hold_and_manual_exit(self):
        self.enter()
        for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND","P1"):
            self.tick(next_requested=True)
            self.reach(stage)
        self.assertIs(self.nav.sequence.status,MixedReviewStatus.FINAL_HOLD)
        self.leader=replace(self.leader,position_m=Vector3(.5,.2,1.1),yaw_rad=.3)
        self.tick()
        self.assertFalse(self.nav.within)
        self.reach("P1")
        self.assertAlmostEqual(self.nav.target.z,1.6)
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw,.3+math.radians(20)),0)
        count=len(self.records)
        self.tick(offboard=False)
        self.assertEqual(self.nav.reason,"MODE_EXIT")
        self.tick()
        self.assertEqual(len(self.records),count)

    def test_no_skip_and_reference_slew(self):
        self.enter()
        self.tick(next_requested=True)
        self.reach("ALIGN_YAW")
        self.tick(next_requested=True)
        self.assertEqual(self.nav.sequence.active_stage,"ASCEND")
        previous=self.nav.reference
        self.tick(next_requested=True,follow=False)
        self.assertEqual(self.nav.sequence.active_stage,"ASCEND")
        self.assertLessEqual(math.dist(previous.as_tuple(),self.nav.reference.as_tuple()),.10000001)
        self.reach("ASCEND")
        self.leader=replace(self.leader,position_m=Vector3(0,0,1.2))
        self.reach("ASCEND")
        self.tick(next_requested=True)
        self.assertEqual(self.nav.sequence.active_stage,"TRANSIT")
        height=self.nav.transit_z
        self.leader=replace(self.leader,position_m=Vector3(0,0,1.5))
        self.tick()
        self.assertAlmostEqual(self.nav.target.z,height)

    def test_early_mode_exit_and_tx_failure(self):
        self.enter()
        self.nav.streamer.sender=lambda *args,**kwargs:False
        count=len(self.records)
        self.tick()
        self.assertTrue(self.nav.terminated)
        self.assertEqual(self.nav.reason,"TX_FAILED")
        self.tick()
        self.assertEqual(len(self.records),count)

    def test_cli_preview_and_execution_lock(self):
        args=["--leader","body_5","--follower","body_4","--upper-height","1",
              "--first-xy","1","0","--lower-height",".5","--waypoint","1","1",".5","20"]
        with patch("communication.fleet_manager.FleetManager.open",side_effect=AssertionError("No UDP")):
            main(args)
            with self.assertRaisesRegex(RuntimeError,"transmission locked"):
                main(args+["--execute"])


if __name__=="__main__":
    unittest.main(verbosity=2)
