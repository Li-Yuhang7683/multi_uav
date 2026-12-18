"""Integration tests of the actual relative navigator and entry, no sockets."""
import math
import unittest
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import Mock, patch
from controller.flight_feedback import FlightFeedback
from controller.relative_navigator import RelativeNavigator,RelativeLimits
from controller.offboard_state_machine import OffboardPhase
from formation.relative_preview import IllustrativePose
from formation.relative_task import MixedReviewPlan,HorizontalOffset,RelativeWaypoint
from formation.relative_sequence import MixedReviewStatus
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import DataTimestamp, Vector3, WorldKinematicState
from state.yaw_state import yaw_error
from scripts import run_uav_relative_target as runner
from scripts.run_uav_relative_target import (
    main, leader_reference_ready, preview_ground_endpoints, parse_args,
    validate_execution_request, check_trial_endpoints, check_hover_endpoints,
)


class RelativeNavigatorTests(unittest.TestCase):
    def setUp(self):
        self.plan=MixedReviewPlan("body_5","body_4","WORLD_FLU",0,1,HorizontalOffset(1,0),
                                  .5,(RelativeWaypoint(1,1,.5,20),))
        self.transform=CoordinateTransform(0,Vector3(0,0,0))
        self.guard=RelativeCoordinateValidator()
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
                               now_ns=self.now,follower_sample_ns=self.now,
                               next_requested=next_requested)

    def enter(self):
        self.nav.start(self.leader,self.follower,self.fb(),SimpleNamespace(authorized=True),
                       now_ns=self.now,follower_sample_ns=self.now)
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
        self.leader=replace(self.leader,position_m=Vector3(.2,.3,1.5),
                            yaw_rad=math.pi/2)
        self.tick()
        self.assertAlmostEqual(self.nav.target.x,.2)
        self.assertAlmostEqual(self.nav.target.y,1.3)
        self.assertAlmostEqual(self.nav.target.z,2.5)
        self.reach("TRANSIT")
        self.leader=replace(self.leader,position_m=Vector3(.2,.3,.8))
        self.tick()
        self.assertAlmostEqual(self.nav.target.z,1.8)
        self.assertFalse(self.nav.within)
        self.reach("TRANSIT")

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


    def test_latest_target_at_20hz_independent_of_fast_feedback_poll(self):
        self.enter()
        for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND","P1"):
            self.tick(next_requested=True)
            self.reach(stage)
        # Let the continuous reference converge to the stationary destination.
        for _ in range(10):
            self.tick()
        self.assertEqual(self.nav.streamer.period_ns,50_000_000)
        start=self.now
        start_target=self.nav.target
        start_position=self.leader.position_m
        previous=self.nav.reference
        count=len(self.records)
        with patch.object(self.nav,"_desired",wraps=self.nav._desired) as compute:
            for i in range(1,201):
                now=start+i*5_000_000
                self.leader=replace(self.leader,position_m=Vector3(
                    start_position.x+.5*(now-start)/1e9,start_position.y,start_position.z))
                pos,yaw=self.records[-1]
                self.follower=replace(self.follower,position_m=pos,yaw_rad=yaw)
                sent=self.nav.update(self.leader,self.follower,self.fb(True),now_ns=now,
                                     follower_sample_ns=now)
                self.assertEqual(sent,i%10==0)
                if sent:
                    self.assertAlmostEqual(self.nav.target.x,start_target.x+.5*(now-start)/1e9)
                    self.assertAlmostEqual(math.dist(previous.as_tuple(),self.nav.reference.as_tuple()),.025)
                    previous=self.nav.reference
                else:
                    self.assertEqual(self.nav.reference,previous)
            self.assertEqual(compute.call_count,20)
        self.assertEqual(len(self.records)-count,20)
        self.assertEqual(self.nav.streamer.get_statistics()["max_gap_ms"],50)
        # Mode exit still stops before the next send deadline.
        self.nav.update(self.leader,self.follower,self.fb(False),now_ns=start+1_005_000_000,
                        follower_sample_ns=start+1_005_000_000)
        self.assertEqual(self.nav.reason,"MODE_EXIT")
        self.assertFalse(self.nav.streamer.running)

    def test_manual_next_between_send_ticks_not_lost(self):
        self.enter()
        count=len(self.records)
        # An operator command need not land exactly on the 50 ms boundary.
        self.assertFalse(self.nav.update(self.leader,self.follower,self.fb(True),
                         now_ns=self.now+5_000_000,follower_sample_ns=self.now+5_000_000,
                         next_requested=True))
        self.assertEqual(self.nav.sequence.active_stage,"ALIGN_YAW")
        self.assertEqual(len(self.records),count)
        self.assertTrue(self.tick())
        self.assertEqual(len(self.records),count+1)
        self.assertEqual(self.nav.sequence.active_stage,"ALIGN_YAW")


    def test_continuous_line_progresses_without_intermediate_arrival(self):
        # Let TRANSIT become a diagonal 3-D move by changing the live leader pose.
        self.enter()
        for stage in ("ALIGN_YAW","ASCEND"):
            self.tick(next_requested=True)
            self.reach(stage)
        for _ in range(5):
            self.tick()
        start=self.nav.reference
        actual=self.follower.position_m
        self.tick(next_requested=True,follow=False)
        self.leader=replace(self.leader,position_m=Vector3(.5,.5,1.5))
        self.tick(follow=False)
        start=self.nav.reference
        destination=self.nav.target
        length=math.dist(start.as_tuple(),destination.as_tuple())
        self.assertGreater(length,1)
        delta=[b-a for a,b in zip(start.as_tuple(),destination.as_tuple())]
        previous=start
        for _ in range(30):
            self.tick(next_requested=True,follow=False)
            reference=self.nav.reference
            self.assertLessEqual(math.dist(previous.as_tuple(),reference.as_tuple()),.1+1e-9)
            distance=math.dist(start.as_tuple(),reference.as_tuple())
            for a,d,v in zip(start.as_tuple(),delta,reference.as_tuple()):
                self.assertAlmostEqual(v,a+d*distance/length)
            previous=reference
            self.assertEqual(self.follower.position_m,actual)
            self.assertEqual(self.nav.sequence.active_stage,"TRANSIT")
            self.assertFalse(self.nav.within)
        self.assertEqual(self.nav.reference,destination)
        self.reach("TRANSIT")

    def test_reference_updates_to_moving_destination_even_when_follower_lags(self):
        self.enter()
        for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND","P1"):
            self.tick(next_requested=True)
            self.reach(stage)
        for _ in range(5):
            self.tick()
        actual=self.follower.position_m
        for i in range(1,11):
            previous=self.nav.reference
            self.leader=replace(self.leader,position_m=Vector3(.5,i*.1,1.1))
            self.tick(follow=False)
            self.assertAlmostEqual(self.nav.target.x,1.5)
            self.assertAlmostEqual(self.nav.target.y,1+i*.1)
            self.assertAlmostEqual(self.nav.target.z,1.6)
            self.assertEqual(self.follower.position_m,actual)
            self.assertGreater(math.dist(previous.as_tuple(),self.nav.reference.as_tuple()),0)
            self.assertLessEqual(math.dist(previous.as_tuple(),self.nav.reference.as_tuple()),.1+1e-9)
            self.assertFalse(self.nav.within)

    def test_reference_clamps_to_near_destination_and_handles_zero_distance(self):
        self.enter()
        actual=self.nav.reference
        nearby=Vector3(actual.x+.01,actual.y+.02,actual.z)
        t=self.nav.last_reference_ns+50_000_000
        self.assertEqual(self.nav._slew(nearby,.0,t)[0],nearby)
        self.assertEqual(self.nav._slew(actual,.0,t)[0],actual)


    def test_ground_leader_requires_disarmed_landed_fresh_feedback(self):
        ground=FlightFeedback(False,False,False,1,0,"MANUAL",True,True)
        self.assertTrue(leader_reference_ready(ground,on_ground=True))
        self.assertFalse(leader_reference_ready(ground,on_ground=False))
        for invalid in (dict(armed=True),dict(armed=None),dict(airborne=True),
                        dict(airborne=None),dict(offboard=True),dict(offboard=None),
                        dict(heartbeat_fresh=False),dict(landed_state_fresh=False)):
            self.assertFalse(leader_reference_ready(replace(ground,**invalid),on_ground=True))
        flying=self.fb(False)
        self.assertTrue(leader_reference_ready(flying,on_ground=False))
        self.assertFalse(leader_reference_ready(flying,on_ground=True))
        self.assertFalse(leader_reference_ready(self.fb(True),on_ground=False))

    def test_ground_leader_cli_preserves_execution_lock(self):
        args=["--leader","body_5","--follower","body_4","--leader-on-ground",
              "--upper-height","1","--first-xy","1","0","--lower-height",".5"]
        with patch("communication.fleet_manager.FleetManager.open",side_effect=AssertionError("No UDP")):
            main(args)
            with self.assertRaisesRegex(RuntimeError,"transmission locked"):
                main(args+["--execute"])


    def test_console_choice_preserves_preview_and_execution_lock(self):
        args=["--leader","body_5","--follower","body_4","--leader-on-ground",
              "--upper-height","1","--first-xy","1","0","--lower-height",".5"]
        self.assertEqual(parse_args(args).console,"line")
        self.assertEqual(parse_args(args+["--console","tui"]).console,"tui")
        with patch("communication.fleet_manager.FleetManager.open",side_effect=AssertionError("No UDP")), \
             patch("scripts.run_uav_relative_target.TerminalConsole.open",side_effect=AssertionError("No TUI")):
            main(args+["--console","tui"])
            with self.assertRaisesRegex(RuntimeError,"transmission locked"):
                main(args+["--console","tui","--execute"])


    def test_stage_arrival_requires_fresh_sample_after_reference_approach(self):
        self.enter()
        self.tick(next_requested=True)
        self.reach("ALIGN_YAW")
        self.tick(next_requested=True,follow=False)
        # Synthetic follower pose already at the destination, but sample is stale.
        target=self.nav.target
        self.follower=replace(self.follower,position_m=target)
        old_stamp=self.now
        for _ in range(20):
            self.now+=50_000_000
            self.nav.update(self.leader,self.follower,self.fb(True),now_ns=self.now,
                            follower_sample_ns=old_stamp,next_requested=True)
            self.assertEqual(self.nav.sequence.active_stage,"ASCEND")
            self.assertFalse(self.nav.within)
        self.assertEqual(self.nav.reference,target)
        self.tick(follow=False)
        self.assertTrue(self.nav.within)
        self.tick(next_requested=True,follow=False)
        self.assertEqual(self.nav.sequence.active_stage,"TRANSIT")

    def test_ground_endpoint_math_uses_measured_leader_pose(self):
        leader=replace(self.leader,position_m=Vector3(.2,.3,.1),yaw_rad=math.pi/2)
        follower=replace(self.follower,position_m=Vector3(-.5,-.6,.1))
        endpoints=dict(preview_ground_endpoints(self.plan,leader,follower))
        self.assertEqual(tuple(endpoints),("ASCEND","TRANSIT","DESCEND","P1"))
        for stage, expected in (("ASCEND",(-.5,-.6,1.1)),
                                ("TRANSIT",(.2,1.3,1.1)),
                                ("DESCEND",(.2,1.3,.6)),
                                ("P1",(-.8,1.3,.6))):
            for a,b in zip(endpoints[stage].world_position_m.as_tuple(),expected):
                self.assertAlmostEqual(a,b)


    def test_first_flight_test_explicit_and_narrow(self):
        args=["--leader","body_5","--follower","body_4","--leader-on-ground",
              "--upper-height","1.3","--first-xy",".5","0","--lower-height",".5",
              "--yaw-deg","90","--speed",".3","--yaw-rate","20",
              "--tolerance",".05",".03","5","--feedback-age-ms","200",
              "--heading-confirmed","--site-confirmed"]
        with patch("scripts.run_uav_relative_target.execute_session") as execute, \
             patch("communication.fleet_manager.FleetManager.open",side_effect=AssertionError("No UDP")):
            main(args+["--flight-test"])
            execute.assert_called_once()
            self.assertTrue(execute.call_args.args[4].flight_test)
            self.assertFalse(execute.call_args.args[4].execute)
            self.assertTrue(execute.call_args.args[4].site_confirmed)
            self.assertIsInstance(execute.call_args.args[3],RelativeCoordinateValidator)
            with self.assertRaisesRegex(RuntimeError,"transmission locked"):
                main(args+["--execute"])
        parsed=parse_args(args+["--flight-test"])
        for field,value in (("leader_on_ground",False),("heading_confirmed",False),
                            ("site_confirmed",False),
                            ("waypoint",[[0,0,.5,0]]),("feedback_age_ms",3000),
                            ("speed",.31),("yaw_rate",31)):
            invalid=SimpleNamespace(**vars(parsed))
            setattr(invalid,field,value)
            with self.subTest(field=field), self.assertRaises((ValueError,RuntimeError)):
                validate_execution_request(invalid)

    def test_airborne_hover_endpoints_use_live_leader_height(self):
        guard = RelativeCoordinateValidator()
        plan = replace(self.plan,upper_height_m=1.3)
        leader = replace(self.leader,position_m=Vector3(0,0,1))
        follower = replace(self.follower,position_m=Vector3(-1,0,.5))
        check_hover_endpoints(plan,leader,follower,guard)
        endpoints = dict(preview_ground_endpoints(plan,leader,follower))
        self.assertAlmostEqual(endpoints["ASCEND"].world_position_m.z,2.3)
        self.assertAlmostEqual(endpoints["TRANSIT"].world_position_m.z,2.3)
        leader = replace(leader,position_m=Vector3(0,0,.6))
        check_hover_endpoints(plan,leader,follower,guard)
        endpoints = dict(preview_ground_endpoints(plan,leader,follower))
        self.assertAlmostEqual(endpoints["ASCEND"].world_position_m.z,1.9)
        self.assertAlmostEqual(endpoints["TRANSIT"].world_position_m.z,1.9)
        plan = replace(plan,upper_height_m=.3,lower_height_m=.1)
        follower = replace(follower,position_m=Vector3(-1,0,1))
        with self.assertRaisesRegex(RuntimeError,"not above current hover"):
            check_hover_endpoints(plan,leader,follower,guard)

    def test_airborne_entry_session_waits_for_both_hover_detectors(self):
        # Exercise the real entry loop and gate with a synthetic clock/fleet.
        # The production execution lock is bypassed only inside this mock
        # harness; there are no real clients, UDP sockets, or position sends.
        args=parse_args(["--leader","body_5","--follower","body_4",
                         "--upper-height","1","--first-xy","1","0",
                         "--lower-height",".5","--feedback-age-ms","200",
                         "--heading-confirmed","--site-confirmed","--execute"])
        clock=SimpleNamespace(now=1_000_000_000,polls=0)
        def poll(**kwargs):
            clock.now+=50_000_000
            clock.polls+=1
            return ()
        client=Mock()
        fleet=SimpleNamespace(vehicle_names=("body_4","body_5"),
                              open=Mock(),close=Mock(),
                              get_client=Mock(return_value=client),poll=poll)
        world=SimpleNamespace(transforms={"body_4":self.transform},update_many=Mock())
        def read_pair(*unused):
            leader_velocity=Vector3(.2 if clock.polls<=41 else 0,0,0)
            def sample(pose,vel,time_ns):
                return SimpleNamespace(world=WorldKinematicState(
                    position=pose.position_m,velocity=vel,frame="WORLD_FLU",
                    transform_valid=True,timestamp=DataTimestamp(receive_time_ns=time_ns)))
            return ((self.leader,sample(self.leader,leader_velocity,clock.now-10_000_000),
                     self.fb(),SimpleNamespace(ready=True)),
                    (self.follower,sample(self.follower,Vector3(0,0,0),clock.now),
                     self.fb(),SimpleNamespace(ready=True)))
        nav=Mock()
        def entry(*unused,**kwargs):
            self.assertEqual(clock.polls,82)  # leader's own 2.0 s stable dwell
            raise RuntimeError("OFFLINE_ENTRY_REACHED")
        nav.start.side_effect=entry
        with patch.object(runner,"RELATIVE_EXECUTION_VERIFIED",True), \
             patch.object(runner.sys,"stdin",SimpleNamespace(isatty=lambda:True)), \
             patch.object(runner,"HANDOVER_VERIFIED",{"body_4":True,"body_5":True}), \
             patch.object(runner.time,"monotonic",lambda:clock.now/1e9), \
             patch.object(runner.time,"monotonic_ns",lambda:clock.now), \
             patch.object(runner,"prepare_pair"), \
             patch.object(runner,"read_pair",side_effect=read_pair), \
             patch.object(runner,"RelativeNavigator",return_value=nav), \
             patch.object(runner,"evaluate_relative_flight_authorization",return_value=SimpleNamespace(authorized=True)):
            with self.assertRaisesRegex(RuntimeError,"OFFLINE_ENTRY_REACHED"):
                runner.execute_session(fleet,world,self.plan,self.guard,args,self.nav.limits)
        nav.start.assert_called_once()
        nav.stop.assert_called_once()
        fleet.close.assert_called_once()
        fleet.get_client.assert_called_once_with("body_4")
        client.send_local_position_target.assert_not_called()

    def test_airborne_flight_modes_remain_locked(self):
        args=["--leader","body_5","--follower","body_4",
              "--upper-height","1","--first-xy",".5","0","--lower-height",".5",
              "--speed",".3","--yaw-rate","20","--tolerance",".05",".03","5",
              "--feedback-age-ms","200","--heading-confirmed","--site-confirmed","--console","tui"]
        with patch("communication.fleet_manager.FleetManager.open",
                   side_effect=AssertionError("No UDP")):
            with self.assertRaisesRegex(RuntimeError,"transmission locked"):
                main(args+["--execute"])
            with self.assertRaisesRegex(RuntimeError,"requires ground leader"):
                main(args+["--flight-test"])

    def test_trial_endpoints_rechecked_without_fixed_world_bounds(self):
        check_trial_endpoints(self.plan,self.leader,self.follower,self.guard)
        leader=replace(self.leader,position_m=Vector3(0,0,9.5))
        check_trial_endpoints(self.plan,leader,self.follower,self.guard)
        target=dict(preview_ground_endpoints(self.plan,leader,self.follower))["ASCEND"]
        self.assertAlmostEqual(target.world_position_m.z,10.5)


if __name__=="__main__":
    unittest.main(verbosity=2)
