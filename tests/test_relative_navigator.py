"""Integration tests of the actual relative navigator and entry, no sockets."""
import csv
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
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
from state.vehicle_state import DataTimestamp, EulerAngles, Vector3, VehicleState, WorldKinematicState
from state.yaw_state import yaw_error
from vision.frame_timing import CaptureClock
from vision.target_stream import LatestVisionTarget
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
        self.nav=RelativeNavigator(self.plan,self.transform,self.guard,self.capture,
                                   RelativeLimits(2,math.pi,.1,.1,.1))
        self.leader=IllustrativePose("body_5","WORLD_FLU",Vector3(0,0,1),0)
        self.follower=IllustrativePose("body_4","WORLD_FLU",Vector3(-1,0,1),0)
        self.now=1_000_000_000

    def capture(self, x, y, z, *, yaw):
        self.records.append((Vector3(x, -y, -z), -yaw))
        return True

    def fb(self,offboard=False):
        return FlightFeedback(True,True,offboard,6 if offboard else 3,0,
                              "OFFBOARD" if offboard else "POSCTL",True,True)

    def tick(self,*,offboard=True,next_requested=False,follow=True,hover_ready=True):
        self.now+=50_000_000
        if follow and self.records:
            p,y=self.records[-1]
            self.follower=replace(self.follower,position_m=p,yaw_rad=y)
        return self.nav.update(self.leader,self.follower,self.fb(offboard),
                               now_ns=self.now,follower_sample_ns=self.now,
                               next_requested=next_requested,hover_ready=hover_ready)

    def wait_for_offboard(self):
        self.nav.start(self.leader,self.follower,self.fb(),SimpleNamespace(authorized=True),
                       now_ns=self.now,follower_sample_ns=self.now)
        for _ in range(33):
            self.tick(offboard=False)
        self.assertIs(self.nav.fsm.phase,OffboardPhase.WAIT_OFFBOARD)

    def enter(self):
        self.wait_for_offboard()
        self.tick()
        self.assertIsNotNone(self.nav.entry)

    def test_prestream_and_wait_mirror_the_latest_validated_pose(self):
        self.nav.start(self.leader, self.follower, self.fb(), SimpleNamespace(authorized=True),
                       now_ns=self.now, follower_sample_ns=self.now)
        for i in range(1, 42):
            pose = replace(self.follower, position_m=Vector3(-1+i*.001, -i*.001, 1+i*.001),
                           yaw_rad=math.radians(i*.5))
            self.follower = pose
            self.assertTrue(self.tick(offboard=False, follow=False, next_requested=True))
            self.assertEqual(self.records[-1][0], pose.position_m)
            self.assertAlmostEqual(yaw_error(self.records[-1][1], pose.yaw_rad), 0)
            self.assertIsNone(self.nav.entry)
            self.assertFalse(self.nav.within)
            self.assertIsNone(self.nav.sequence.active_stage)
        self.assertIs(self.nav.fsm.phase, OffboardPhase.WAIT_OFFBOARD)
        self.assertEqual(len(self.records), 41)

    def test_handover_between_ticks_latches_pose_before_next_and_holds_xyz(self):
        self.wait_for_offboard()
        count = len(self.records)
        entry = replace(self.follower, position_m=Vector3(-.97, -.02, 1.01),
                        yaw_rad=math.radians(179))
        self.assertFalse(self.nav.update(self.leader, entry, self.fb(True),
                         now_ns=self.now+5_000_000, follower_sample_ns=self.now+5_000_000,
                         next_requested=True, hover_ready=True))
        self.assertEqual(self.nav.entry, entry)
        self.assertEqual(self.nav.reference, entry.position_m)
        self.assertEqual(self.nav.reference_yaw, entry.yaw_rad)
        # Even another NEXT before the first scheduled hold cannot skip it.
        self.follower = replace(entry, position_m=Vector3(-.96, -.01, 1.02),
                                yaw_rad=math.radians(-179))
        self.leader = replace(self.leader, yaw_rad=math.radians(-160))
        self.assertFalse(self.nav.update(self.leader, self.follower, self.fb(True),
                         now_ns=self.now+10_000_000, follower_sample_ns=self.now+10_000_000,
                         next_requested=True))
        self.assertEqual(len(self.records), count)
        self.assertTrue(self.tick(follow=False, next_requested=True))
        self.assertIsNone(self.nav.sequence.active_stage)
        self.assertEqual(self.records[-1][0], entry.position_m)
        self.assertAlmostEqual(yaw_error(self.records[-1][1], entry.yaw_rad), 0)
        self.assertEqual(self.nav.streamer.max_observed_gap_ns, 50_000_000)
        self.assertFalse(self.nav.update(self.leader, self.follower, self.fb(True),
                         now_ns=self.now+5_000_000, follower_sample_ns=self.now,
                         next_requested=True))
        self.assertIsNone(self.nav.sequence.active_stage)
        self.tick(next_requested=True)
        self.assertEqual(self.nav.sequence.active_stage, "ALIGN_YAW")
        previous = entry.yaw_rad
        for i in range(10):
            xyz, yaw = self.records[-1]
            self.assertEqual(xyz, entry.position_m)
            self.assertEqual(self.nav.target, entry.position_m)
            self.assertGreaterEqual(yaw_error(yaw, previous), -1e-12)
            self.assertLessEqual(yaw_error(yaw, previous), self.nav.limits.yaw_rate_rad_s*.05+1e-12)
            previous = yaw
            self.leader = replace(self.leader, position_m=Vector3(.1*i, .2*i, 1+.1*i),
                                  yaw_rad=math.radians(-160+i))
            self.tick(follow=False)
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw, self.leader.yaw_rad), 0)
        self.assertEqual(self.nav.entry, entry)

    def test_mode_exit_between_handover_and_first_hold_does_not_transmit(self):
        self.wait_for_offboard()
        count = len(self.records)
        for offset, offboard in ((5_000_000, True), (10_000_000, False)):
            self.assertFalse(self.nav.update(self.leader, self.follower, self.fb(offboard),
                             now_ns=self.now+offset, follower_sample_ns=self.now+offset,
                             hover_ready=True))
        self.assertEqual(self.nav.reason, "MODE_EXIT")
        self.assertEqual(len(self.records), count)

    def test_missing_hover_evidence_at_handover_fails_closed(self):
        self.wait_for_offboard()
        count = len(self.records)
        self.now += 50_000_000
        self.assertFalse(self.nav.update(self.leader, self.follower, self.fb(True),
                         now_ns=self.now, follower_sample_ns=self.now))
        self.assertEqual(self.nav.reason, "HANDOVER_HOVER_LOST")
        self.assertIsNone(self.nav.entry)
        self.assertFalse(self.tick())
        self.assertEqual(len(self.records), count)

    def test_hover_must_recover_in_position_before_switching(self):
        self.wait_for_offboard()
        count = len(self.records)
        for offset, offboard in ((5_000_000, False), (10_000_000, True)):
            self.assertFalse(self.nav.update(self.leader, self.follower, self.fb(offboard),
                             now_ns=self.now+offset, follower_sample_ns=self.now+offset,
                             hover_ready=offboard))
        self.assertEqual(self.nav.reason, "HANDOVER_HOVER_LOST")
        self.assertIsNone(self.nav.entry)
        self.assertEqual(len(self.records), count)

    def test_hover_recheck_does_not_reset_the_manual_switch_timeout(self):
        self.wait_for_offboard()
        started = self.nav.fsm.phase_started_s
        for i in range(110):
            self.tick(offboard=False, hover_ready=i < 10)
            if self.nav.terminated:
                break
            self.assertEqual(self.nav.fsm.phase_started_s, started)
        self.assertEqual(self.nav.reason, "OFFBOARD_MODE_TIMEOUT")
        self.assertAlmostEqual(self.now/1e9-started, 5.05)
        self.assertIsNone(self.nav.entry)
        self.assertEqual(self.nav.streamer.max_observed_gap_ns, 50_000_000)

    def test_early_switch_during_prestream_remains_rejected(self):
        self.nav.start(self.leader, self.follower, self.fb(), SimpleNamespace(authorized=True),
                       now_ns=self.now, follower_sample_ns=self.now)
        self.tick(offboard=False)
        self.assertFalse(self.tick())
        self.assertEqual(self.nav.reason, "UNEXPECTED_OFFBOARD")
        self.assertIsNone(self.nav.entry)
        self.assertEqual(len(self.records), 1)

    def reach(self,stage):
        for _ in range(100):
            self.tick()
            if (self.nav.sequence.status in (MixedReviewStatus.HOLDING,MixedReviewStatus.FINAL_HOLD)
                    and self.nav.within):
                break
        self.assertFalse(self.nav.terminated,self.nav.reason)
        self.assertEqual(self.nav.sequence.active_stage,stage)
        self.assertTrue(self.nav.within)

    def test_ascend_captures_measured_xy_and_yaw_at_confirmation_only(self):
        self.enter()
        handover = self.nav.entry
        self.tick(next_requested=True)
        self.reach("ALIGN_YAW")
        for _ in range(5):
            self.tick()
        self.assertEqual(self.nav.sequence.active_stage, "ALIGN_YAW")
        self.assertEqual(self.nav.mission.point_entry, handover)
        # The latest sample still qualifies but differs from the Offboard
        # entry, the commanded reference and the ideal static preview.
        measured = replace(self.follower, position_m=Vector3(-.98, .01, 1),
                           yaw_rad=math.radians(-3))
        self.follower = measured
        self.tick(next_requested=True, follow=False)
        self.assertEqual(self.nav.sequence.active_stage, "ASCEND")
        self.assertEqual(self.nav.mission.point_entry, measured)
        self.assertEqual(self.nav.entry, handover)
        for heading in (0, 25, 179, -179):
            self.leader = replace(self.leader, position_m=Vector3(.2, .4, 1.2),
                                  yaw_rad=math.radians(heading))
            last, yaw = self.records[-1]
            self.assertTrue(self.tick())
            self.assertEqual(self.nav.target, Vector3(-.98, .01, 2.2))
            self.assertEqual(self.nav.target_yaw, measured.yaw_rad)
            self.assertLessEqual(math.dist(self.nav.reference.as_tuple(), last.as_tuple()),
                                 self.nav.limits.speed_mps*.05 + 1e-12)
            self.assertLessEqual(abs(yaw_error(self.nav.reference_yaw, yaw)),
                                 self.nav.limits.yaw_rate_rad_s*.05 + 1e-12)
        self.reach("ASCEND")
        self.tick(next_requested=True)
        self.assertEqual(self.nav.sequence.active_stage, "TRANSIT")
        self.assertEqual(self.nav.target, self.leader.to_world(Vector3(1, 0, 1)))
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw, self.leader.yaw_rad), 0.)

    def test_matching_feedback_and_manual_confirmations_match_automatic_workbench(self):
        from tests.synthetic_navigation import NavigationFixture
        from web.workbench_profile import default_plan
        from tests.synthetic_profile import default_profile, navigation_limits

        w = NavigationFixture(None)
        profile = default_profile()
        profile["startup"] = "auto"
        profile["vision"]["enabled"] = profile["vision"]["position"]["enabled"] = False
        w.action("start", dict(revision=0, profile=profile))
        w.action("ground_confirmed", dict(revision=1))
        w.action("pilot_takeoff", dict(revision=2))
        for _ in range(500):
            w.tick()
            if w.phase == "NAVIGATING":
                break
        self.assertEqual(w.index, 0)
        self.leader, self.follower = w.leader, w.child

        self.nav = RelativeNavigator(default_plan(), self.transform, self.guard, self.capture,
                                     navigation_limits(profile))
        self.enter()
        stages = []
        headings = iter((179, -179, 35))
        for _ in range(800):
            # The workbench has already observed the last ideal step. Supply
            # that same measurement and an explicit NEXT to the supervised path.
            confirm = self.nav.sequence.active_index != w.index
            if not confirm and w.index == 1:
                heading = next(headings, None)
                if heading is not None:
                    self.leader = w.leader = w.leader_goal = replace(
                        w.leader, position_m=Vector3(.1, -.2, 1.2), yaw_rad=math.radians(heading))
            self.assertTrue(self.tick(next_requested=confirm), self.nav.reason)
            self.assertEqual(self.nav.sequence.active_index, w.index)
            self.assertEqual(self.nav.mission.point_entry.position_m, w.point_entry.position_m)
            self.assertAlmostEqual(yaw_error(self.nav.mission.point_entry.yaw_rad,
                                             w.point_entry.yaw_rad), 0)
            if confirm:
                stages.append(self.nav.sequence.active_stage)
            w.tick()
            self.assertEqual(self.nav.reference, w.child.position_m)
            self.assertAlmostEqual(yaw_error(self.nav.reference_yaw, w.child.yaw_rad), 0)
            if w.phase == "FINAL_HOLD":
                break
        self.tick()
        self.assertEqual(stages, ["ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND"])
        self.assertEqual(w.phase, "FINAL_HOLD")
        self.assertIs(self.nav.sequence.status, MixedReviewStatus.FINAL_HOLD)
        self.assertFalse(w.snapshot()["flight_commands_enabled"])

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


    def test_reference_gate_includes_limits_and_still_requires_new_measurement(self):
        self.enter()
        for stage in ("ALIGN_YAW", "ASCEND", "TRANSIT"):
            self.tick(next_requested=True)
            self.reach(stage)
        self.tick()
        self.assertEqual(self.nav.reference, Vector3(1, 0, 2))
        # The previous TX is exactly .1 m away on each independent gate.
        # A follower already at the moved waypoint still needs a fresh sample.
        self.leader = replace(self.leader, position_m=Vector3(.1, 0, 1.1))
        self.follower = replace(self.follower, position_m=Vector3(1.1, 0, 2.1))
        self.tick(follow=False)
        self.assertTrue(self.nav.within)
        self.leader = replace(self.leader, position_m=Vector3(.3, 0, 1.1))
        self.follower = replace(self.follower, position_m=Vector3(1.3, 0, 2.1))
        self.tick(follow=False, next_requested=True)
        self.assertFalse(self.nav.within)
        self.assertEqual(self.nav.sequence.active_stage, "TRANSIT")
        previous_stamp = self.now
        for _ in range(2):
            self.now += 50_000_000
            self.nav.update(self.leader, self.follower, self.fb(True), now_ns=self.now,
                            follower_sample_ns=previous_stamp)
            self.assertFalse(self.nav.within)
        self.tick(follow=False)
        self.assertTrue(self.nav.within)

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


    def test_pair_position_and_yaw_receive_age_inclusive_one_second(self):
        now = 3_000_000_000
        fresh = DataTimestamp(receive_time_ns=now)
        zero = Vector3(0, 0, 0)
        fleet = runner.FleetManager()
        states = {}
        for name in fleet.vehicle_names:
            client = fleet.get_client(name)
            state = VehicleState(name, client.target_system_id, client.target_component_id)
            state.flight = replace(state.flight, armed=False, heartbeat_timestamp=fresh)
            state.estimator = replace(state.estimator, horizontal_position_valid=True,
                vertical_position_valid=True, horizontal_velocity_valid=True,
                vertical_velocity_valid=True, attitude_valid=True, heading_valid=True, timestamp=fresh)
            state.reset = replace(state.reset, odometry_reset_counter=0, timestamp=fresh)
            states[name] = state
        world = SimpleNamespace(get_state=states.__getitem__, is_active=lambda name: True,
                                transforms={name: self.transform for name in states})

        def read(delayed, pos_ns, yaw_ns, limit=1000):
            for name, state in states.items():
                xyz = DataTimestamp(now-pos_ns) if name == delayed else fresh
                yaw = DataTimestamp(now-yaw_ns) if name == delayed else fresh
                state.local = replace(state.local, position=zero, velocity=zero, timestamp=xyz)
                state.world = WorldKinematicState(zero, zero, "WORLD_FLU", True, xyz)
                state.attitude = replace(state.attitude, euler=EulerAngles(0, 0, 0), euler_timestamp=yaw)
            return runner.read_pair(world, fleet, self.plan, runner.SafetyMonitor(), now, limit)

        for name in states:
            with self.subTest(name=name):
                # Synthetic ages model the ground check's position and attitude gaps.
                self.assertEqual(len(read(name, 461_394_000, 439_519_000)), 2)
                self.assertEqual(len(read(name, 1_000_000_000, 1_000_000_000)), 2)
                with self.assertRaisesRegex(RuntimeError, "POSITION_STALE"):
                    read(name, 1_000_000_001, 0)
                with self.assertRaisesRegex(RuntimeError, "YAW_STALE"):
                    read(name, 0, 1_000_000_001)
                with self.assertRaisesRegex(RuntimeError, "POSITION_STALE"):
                    read(name, 461_394_000, 0, limit=200)
                with self.assertRaisesRegex(RuntimeError, "YAW_STALE"):
                    read(name, 0, 439_519_000, limit=200)

    def test_all_pair_modes_use_one_second_cap(self):
        for mode in (["--check-ground"], ["--check-airborne"],
                     ["--leader-on-ground", "--flight-test"], ["--airborne-flight-test"]):
            args = parse_args(self.airborne_trial_args()+mode)
            for age in (200, 461.394, 1000):
                with self.subTest(mode=mode, age=age):
                    args.feedback_age_ms = age
                    validate_execution_request(args)
            for age in (None, 0, -1, math.nan, math.inf, math.nextafter(1000., math.inf)):
                with self.subTest(mode=mode, age=age), self.assertRaises(ValueError):
                    args.feedback_age_ms = age
                    validate_execution_request(args)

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

    @staticmethod
    def airborne_trial_args():
        return ["--leader","body_5","--follower","body_4",
                "--upper-height","1.3","--first-xy","2","0","--lower-height",".5",
                "--yaw-deg","90","--speed",".3","--yaw-rate","20",
                "--tolerance",".05",".03","5","--feedback-age-ms","200",
                "--heading-confirmed","--site-confirmed","--console","tui"]

    def test_airborne_trial_request_is_explicit_and_narrow(self):
        args=self.airborne_trial_args()
        with patch.object(runner,"execute_session") as execute, \
             patch("communication.fleet_manager.FleetManager.open",side_effect=AssertionError("No UDP")):
            main(args+["--airborne-flight-test"])
            execute.assert_called_once()
            request=execute.call_args.args[4]
            self.assertTrue(request.airborne_flight_test)
            self.assertFalse(request.execute)
            self.assertFalse(request.flight_test)
            self.assertEqual(execute.call_args.args[2],runner.make_plan(request))
            self.assertEqual(execute.call_args.args[5],runner.make_reference_limits(request))
        parsed=parse_args(args+["--airborne-flight-test"])
        for field,value in (
            ("leader_on_ground",True),("leader","body_4"),("follower","body_5"),
            ("first_xy",[.5,0]),("upper_height",2),("lower_height",.3),("yaw_deg",0),
            ("waypoint",[[0,0,.5,0]]),("console","line"),
            ("heading_confirmed",False),("site_confirmed",False),
            ("feedback_age_ms",1001),("speed",.31),("yaw_rate",21),
            ("tolerance",None),("tolerance",[.051,.03,5]),
            ("tolerance",[.05,.031,5]),("tolerance",[.05,.03,5.1]),
            # Numerical roundoff handling must never relax requested parameter caps.
            ("tolerance",[math.nextafter(.05, math.inf),.03,5]),
            ("tolerance",[.05,math.nextafter(.03, math.inf),5]),
            ("tolerance",[.05,.03,math.nextafter(5., math.inf)]),
            ("tolerance",[0,.03,5])):
            invalid=SimpleNamespace(**{**vars(parsed),field:value})
            with self.subTest(field=field,value=value), self.assertRaises((ValueError,RuntimeError)):
                validate_execution_request(invalid)

    def test_visual_docking_fixed_route_preview_and_flight_gates(self):
        options = ["--leader", "body_5", "--follower", "body_4", "--visual-docking", "--visual-yaw"]
        args = parse_args(options)
        validate_execution_request(args)
        self.assertFalse(runner.execution_requested(args))
        plan = runner.make_plan(args)
        leader = replace(self.leader, position_m=Vector3(1.348501563, -.020667166, .213292077),
                         yaw_rad=math.radians(.554953670))
        stages = dict(runner.preview_mixed_route(plan, leader, self.follower))
        self.assertEqual(list(stages), ["ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND"])
        for stage in ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND"):
            self.assertAlmostEqual(math.degrees(stages[stage].world_yaw_rad), 162, places=6)
        for got, expected in zip(stages["DESCEND"].world_position_m.as_tuple(),
                                 (1.4031, -.50616, .52816)):
            self.assertAlmostEqual(got, expected, places=6)

        flight = parse_args(options + [
            "--airborne-flight-test", "--speed", ".3", "--yaw-rate", "20",
            "--tolerance", ".05", ".03", "5", "--feedback-age-ms", "1000",
            "--heading-confirmed", "--site-confirmed", "--console", "tui",
            "--vision-sign", "-1", "--gain-per-s", ".3", "--filter-tau-s", ".25",
            "--deadband-deg", ".5", "--max-yaw-rate-deg-s", "2", "--max-offset-deg", "15",
            "--duration-s", "15", "--vision-recovery-confirmed", "--log", "unused.csv"])
        validate_execution_request(flight)
        self.assertEqual(runner.visual_trial_config(flight).max_age_ms, 200)
        ground = SimpleNamespace(**{**vars(flight), "airborne_flight_test": False,
                                    "leader_on_ground": True, "flight_test": True})
        validate_execution_request(ground)
        self.assertEqual(runner.visual_trial_config(ground).max_age_ms, 200)
        for key, value in (("visual_yaw", False), ("follower", "body_3"), ("leader", "body_4"),
                           ("waypoint", [[1, 2, 3, 4]]), ("first_xy", [2, 0]), ("yaw_deg", 0),
                           ("upper_height", 1.3), ("lower_height", .5), ("heading_confirmed", False),
                           ("site_confirmed", False), ("vision_recovery_confirmed", False),
                           ("console", "line"), ("vision_sign", 1), ("feedback_age_ms", 1001),
                           ("tolerance", [.05, .031, 5]), ("speed", .31), ("yaw_rate", 21)):
            with self.subTest(key=key), self.assertRaises((ValueError, RuntimeError)):
                validate_execution_request(SimpleNamespace(**{**vars(flight), key: value}))
        with self.assertRaisesRegex(RuntimeError, "plan or limits differ"):
            runner.execute_session(None, None, replace(plan, descent_horizontal=None), None,
                                   flight, runner.make_reference_limits(flight))

    def test_visual_trial_is_explicit_and_preserves_existing_flight_lock(self):
        base=self.airborne_trial_args()
        values=["--vision-sign","-1","--gain-per-s","0.3","--filter-tau-s","0.25",
                "--deadband-deg","0.5","--max-yaw-rate-deg-s","2","--max-offset-deg","15",
                "--duration-s","15","--vision-recovery-confirmed","--log","/tmp/vision.csv"]
        with patch.object(runner,"execute_session") as execute, \
             patch("communication.fleet_manager.FleetManager.open",side_effect=AssertionError("No UDP")):
            main(base+["--visual-yaw"])
            execute.assert_not_called()
            with self.assertRaises(RuntimeError):
                main(base+["--visual-yaw","--airborne-flight-test"])
            with self.assertRaises(RuntimeError):
                main(base+["--visual-yaw","--execute"]+values)
            main(base+["--visual-yaw","--airborne-flight-test"]+values)
            execute.assert_called_once()
            args=execute.call_args.args[4]
            self.assertEqual(runner.visual_trial_config(args).max_offset_deg,15)
            self.assertEqual(runner.visual_trial_config(args).sign,-1)
        parsed=parse_args(base+["--visual-yaw","--airborne-flight-test"]+values)
        for field,value in (("visual_yaw",False),("vision_recovery_confirmed",False),
                            ("vision_sign",1),("max_offset_deg",15.01),
                            ("duration_s",31),("log",None),("console","line")):
            invalid=SimpleNamespace(**{**vars(parsed),field:value})
            with self.subTest(field=field), self.assertRaises((ValueError,RuntimeError)):
                validate_execution_request(invalid)

    def test_airborne_trial_session_uses_real_navigator_and_follower_only(self):
        self.run_airborne_trial(lose_leader=False)

    def test_airborne_trial_leader_mode_loss_stops_before_next_send(self):
        self.run_airborne_trial(lose_leader=True)

    def test_wait_drift_requires_new_position_dwell_then_uses_handover_pose(self):
        waiting = []

        def drift(nav, leader_data, follower_data):
            if nav.fsm.phase is not OffboardPhase.WAIT_OFFBOARD:
                return leader_data, follower_data
            waiting.append(nav.hover_ready)
            i = len(waiting)
            # Shift the original hover by 30 cm and 18 degrees. Wait for the
            # detector to recover, then supply a final change on the mode edge.
            enter = i > 40 and nav.hover_ready
            step = 40 if enter else min(i, 39)
            pose, state, _, safety = follower_data
            pose = replace(pose, position_m=Vector3(-1+.0075*step, 0, 1),
                           yaw_rad=math.radians(.45*step))
            state.world = replace(state.world, position=pose.position_m,
                                  velocity=Vector3(.15 if i <= 39 or enter else 0, 0, 0))
            if enter:
                self.assertEqual(nav.sequence.status, MixedReviewStatus.WAITING_START)
            return leader_data, (pose, state, self.fb(enter), safety)

        self.run_airborne_trial(lose_leader=False, entry_samples=drift)
        self.assertTrue(waiting[0])
        self.assertFalse(waiting[14])  # 14 x 7.5 mm exceeds the 0.10 m anchor.
        self.assertTrue(all(not ready for ready in waiting[14:-1]))
        self.assertTrue(waiting[-1])
        self.assertGreaterEqual(len(waiting)-14, 41)

    def test_hover_loss_blocks_entry_on_mode_edge_and_during_requalification(self):
        for disturbance in ("leader", "follower", "prestream", "ground_leader"):
            with self.subTest(disturbance=disturbance):
                def disturb(nav, leader_data, follower_data):
                    _, ls, _, _ = leader_data
                    _, fs, _, _ = follower_data
                    if disturbance == "prestream":
                        if nav.fsm.phase is OffboardPhase.PRESTREAM and nav.streamer.sent_count == 25:
                            ls.world = replace(ls.world, velocity=Vector3(.16, 0, 0))
                    elif nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD:
                        state = ls if disturbance == "leader" else fs
                        # The ground-leader trial retains the original stricter
                        # follower-only 0.05 m/s speed limit.
                        speed = .06 if disturbance == "ground_leader" else .16
                        state.world = replace(state.world, velocity=Vector3(speed, 0, 0))
                    return leader_data, follower_data

                self.run_airborne_trial(lose_leader=False, entry_samples=disturb,
                                        ground_leader=disturbance == "ground_leader",
                                        expected_fault="HANDOVER_HOVER_LOST")

    def test_visual_csv_from_four_stage_session(self):
        self.check_visual_csv(original_stream=False)

    def test_visual_csv_from_original_board_stream(self):
        self.check_visual_csv(original_stream=True)

    def check_visual_csv(self, *, original_stream):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "trial.csv"
            with patch("vision.read_only_receiver.ReadOnlyVisionReceiver") as receiver:
                count = self.run_airborne_trial(lose_leader=False, log_path=path,
                                                original_stream=original_stream)
                receiver.return_value.start.assert_called_once()
                receiver.return_value.stop.assert_called_once()
            with path.open(newline="", encoding="utf-8") as stream:
                rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), count)
        self.assertEqual([int(r["tx_count"]) for r in rows], list(range(1, count + 1)))
        self.assertEqual(rows[0]["tx_gap_ms"], "")
        self.assertTrue(all(float(r["tx_gap_ms"]) == 50 for r in rows[1:]))
        self.assertTrue(all(r["log_dropped"] == "0" for r in rows))
        # Entry was observed 5 ms after the last Position transmission.
        entry = next(r for r in rows if r["offboard_phase"] == "HOLD")
        self.assertAlmostEqual(float(entry["prior_tracking_error_m"]), .013)
        self.assertAlmostEqual(float(entry["tracking_error_m"]), 0)
        self.assertAlmostEqual(float(entry["reference_yaw_world_deg"]), 18)
        self.assertEqual(entry["stage"], "")
        for row in rows:
            # This fixture uses zero local-X heading. Check both fields
            # separately while target and slew reference differ.
            for level in ("target", "reference"):
                world = float(row[level+"_yaw_world_deg"])
                self.assertAlmostEqual(float(row[level+"_yaw_px4_deg"]), (180-world) % 360-180)
            if row["stage"] == "ALIGN_YAW":
                for axis in "xyz":
                    self.assertEqual(row["reference_"+axis], entry["reference_"+axis])
        moving = next(r for r in rows if r["stage"] == "TRANSIT" and float(r["reference_lag_m"]) > 1)
        self.assertAlmostEqual(float(moving["prior_tracking_error_m"]), 0)
        self.assertAlmostEqual(float(moving["tracking_error_m"]), .015)
        self.assertEqual(moving["final_arrival_reason"], "")
        qualifying = [r for r in rows if r["final_arrival_reason"] == "STABILIZING"]
        self.assertTrue(qualifying)
        self.assertTrue(all(r["sequence_status"] == "REVIEWING" and r["within"] == "True"
                            and r["vision_phase"] == "WAIT_FINAL_ARRIVAL" for r in qualifying))
        self.assertEqual(float(qualifying[-1]["final_stable_s"]), .95)
        arrived = next(r for r in rows if r["vision_phase"] == "WAIT_VISUAL_TARGET")
        self.assertEqual(arrived["final_arrival_reason"], "STABLE")
        self.assertEqual(arrived["final_qualified_ns"], arrived["tick_ns"])
        self.assertEqual(int(arrived["final_sample_pairs"]), 21)
        self.assertEqual(float(arrived["final_required_s"]), 1.)
        self.assertEqual(float(arrived["final_stable_s"]), 1.)
        self.assertAlmostEqual(float(arrived["final_relative_speed_mps"]), 0.)
        self.assertAlmostEqual(float(arrived["final_relative_yaw_rate_deg_s"]), 0.)
        primed = next(r for r in rows if r["vision_phase"] == "VISUAL_YAW")
        self.assertEqual(primed["final_qualified_ns"], arrived["tick_ns"])
        self.assertEqual(float(primed["visual_offset_deg"]), 0.)
        low = next(r for r in rows if r["vision_phase"] == "VISUAL_YAW" and r["within"] == "False")
        self.assertEqual(low["final_stable_s"], "")
        self.assertAlmostEqual(float(low["error_z_m"]), -.082)
        self.assertAlmostEqual(float(low["error_xy_m"]), math.hypot(.009, .026))
        self.assertAlmostEqual(float(low["target_error_m"]), math.hypot(.009, .026, .082))
        self.assertEqual([float(low[k]) for k in ("leader_position_age_ms", "leader_yaw_age_ms",
                         "follower_position_age_ms", "follower_yaw_age_ms")], [10, 13, 0, 3])
        self.assertEqual(float(low["filtered_error_deg"]), -8)
        self.assertEqual(float(low["raw_yaw_error_deg"]), 8)
        self.assertEqual(int(low["vision_sign"]), -1)
        self.assertEqual(float(low["signed_error_deg"]), -8)
        self.assertEqual(rows[0]["signed_error_deg"], "")
        self.assertEqual(low["tag_id"], "0")
        self.assertEqual(float(low["vision_rx_age_ms"]), 1)
        self.assertEqual(float(low["position_skew_ms"]), 10)
        self.assertEqual(low["vision_source_stamp_ns"], low["stamp_ns"])
        if original_stream:
            self.assertEqual(arrived["vision_timing_reason"], "RECEIPT_BEFORE_GATE")
            self.assertEqual(low["vision_timing_mode"], "RECEIPT")
            self.assertEqual(float(low["vision_backlog_ms"]), 0.)
            for key in ("vision_capture_earliest_ns", "vision_sent_ns", "vision_age_ms",
                        "vision_processing_ms", "vision_network_upper_ms",
                        "vision_delivery_upper_ms", "vision_age_upper_ms"):
                self.assertEqual(low[key], "")
        else:
            self.assertEqual(low["vision_timing_mode"], "CAPTURE")
            self.assertEqual(low["vision_backlog_ms"], "")
            self.assertEqual([float(low[key]) for key in (
                "vision_processing_ms", "vision_network_upper_ms",
                "vision_delivery_upper_ms", "vision_age_upper_ms")], [2, 2, 5, 6])
            self.assertEqual(int(low["vision_sent_ns"])-int(low["stamp_ns"]), 3_000_000)
            self.assertEqual(int(low["tick_ns"])-int(low["vision_capture_earliest_ns"]), 6_000_000)
        self.assertEqual(low["vision_capture_earliest_ns"], low["vision_capture_latest_ns"])
        self.assertTrue(int(low["stamp_ns"]) > 2**53)
        self.assertTrue(int(low["frame_id"]) > 0)
        hold = [r for r in rows if r["vision_phase"] == "TAKEOVER_HOLD"]
        self.assertTrue(hold)
        self.assertEqual(hold[0]["vision_reason"], "VISION_LOST_TAKEOVER")
        self.assertNotEqual(hold[0]["vision_continuity"], hold[0]["active_continuity"])
        self.assertEqual(hold[0]["vision_rx_reason"], "")
        self.assertTrue(all(r["takeover_detail"] == "INVALID_TARGET" for r in hold))
        self.assertTrue(all(r["signed_error_deg"] == "" for r in hold))
        self.assertEqual(hold[-1]["visual_offset_deg"], low["visual_offset_deg"])
        self.assertEqual(len(hold), 3)
        self.assertAlmostEqual(float(hold[0]["prior_tracking_error_m"]), math.hypot(.02, .01, .082))
        self.assertNotEqual(hold[0]["leader_yaw_world_deg"], hold[-1]["leader_yaw_world_deg"])
        for r in hold:
            self.assertEqual(r["within"], "False")
            self.assertEqual(float(r["tracking_error_m"]), 0.)
            for key in ("target", "reference"):
                self.assertEqual(tuple(float(r[key+"_"+a]) for a in "xyz"), (2.02, -.01, 1.418))
                self.assertAlmostEqual(float(r[key+"_yaw_world_deg"]), 84)

    def run_airborne_trial(self, *, lose_leader, log_path=None, entry_samples=None,
                           ground_leader=False, expected_fault=None, original_stream=False):
        # Full actual runner, authorization, hover detectors and reference
        # generator. Only transport/telemetry, clock, and operator are synthetic.
        # No execution lock override and no real messages or terminal access.
        trial = ["--leader-on-ground", "--flight-test"] if ground_leader else ["--airborne-flight-test"]
        options = self.airborne_trial_args()+trial
        if log_path:
            options += ["--visual-yaw","--vision-sign","-1","--gain-per-s",".3",
                        "--filter-tau-s",".25","--deadband-deg",".5","--max-yaw-rate-deg-s","2",
                        "--max-offset-deg","15","--duration-s","15","--vision-recovery-confirmed",
                        "--log",str(log_path)]
        args=parse_args(options)
        plan=runner.make_plan(args)
        limits=runner.make_reference_limits(args)
        clock=SimpleNamespace(now=1_000_000_000,polls=0)
        holder={}
        records=[]
        stages=[]
        loss_count=[]
        leader=replace(self.leader, position_m=Vector3(0,0,0)) if ground_leader else self.leader
        follower=self.follower
        feed = LatestVisionTarget()
        feed.begin_connection(clock=None if original_stream else CaptureClock(10**16, 0, 0, 0))
        def poll(**unused):
            nav = holder["nav"]
            # Split one 50 ms period for the CSV trial to put the mode change
            # on a fast telemetry poll and the first HOLD at its usual deadline.
            if log_path and nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD:
                clock.now += 5_000_000
            elif log_path and nav.entry is not None:
                clock.now = nav.streamer.next_send_ns
            else:
                clock.now += 50_000_000
            clock.polls+=1
            self.assertLess(clock.polls,1500)
            if log_path:
                # A brief invalid target fully recovers between two control ticks.
                if holder["nav"].visual.offset_deg >= .2 and not holder.get("lost"):
                    feed.accept('{"valid":false}', receipt_ns=clock.now-5_000_000)
                    holder["lost"] = True
                fields = dict(valid=True, frame_id=clock.polls,
                    stamp_ns=10**16+clock.now-6_000_000, tag_id=0, tag_xyz_mm=[0,0,200],
                    aircraft_yaw_deg=8, arm_yaw_deg=0, yaw_error_deg=8, yaw_ok=False)
                if not original_stream:
                    fields.update(sent_ns=10**16+clock.now-3_000_000, processing_ns=2_000_000)
                feed.accept(json.dumps(fields), receipt_ns=clock.now-1_000_000)
            return ()
        def sender(x,y,z,*,yaw):
            records.append((clock.now,Vector3(x,-y,-z),-yaw))
            nav = holder["nav"]
            if nav.entry is not None and nav.sequence.active_stage in (None, "ALIGN_YAW"):
                self.assertEqual(records[-1][1], nav.entry.position_m)
                if nav.sequence.active_stage is None:
                    self.assertAlmostEqual(yaw_error(-yaw, nav.entry.yaw_rad), 0)
            return True
        client=SimpleNamespace(send_local_position_target=Mock(side_effect=sender))
        fleet=SimpleNamespace(vehicle_names=("body_4","body_5"),
                              open=Mock(),close=Mock(),
                              get_client=Mock(return_value=client),poll=poll)
        world=SimpleNamespace(transforms={"body_4":self.transform},update_many=Mock())
        def navigator(*args, **kwargs):
            nav=RelativeNavigator(*args, **kwargs)
            holder["nav"]=nav
            return nav
        def read_pair(*unused):
            nonlocal follower, leader
            nav=holder["nav"]
            ready_to_enter=nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD or nav.entry is not None
            final=nav.sequence.status is MixedReviewStatus.FINAL_HOLD and nav.within
            if log_path:
                final = nav.visual.hold_ns is not None and clock.now - nav.visual.hold_ns >= 150_000_000
            offboard=ready_to_enter and not final
            if records and ready_to_enter:
                _,pos,yaw=records[-1]
                if log_path and nav.sequence.active_stage is None:
                    pos, yaw = Vector3(-.997, .004, 1.012), math.radians(18)
                if log_path and .09 < nav.visual.offset_deg < .19:
                    pos = Vector3(2-.009, -.026, 1.5-.082)
                if log_path and holder.get("lost"):
                    if nav.visual.hold_ns is None:
                        pos, yaw = Vector3(2.02, -.01, 1.418), math.radians(84)
                    else:
                        leader = replace(leader, position_m=Vector3(.1, .02, 1.01),
                                         yaw_rad=math.radians(-3))
                follower=replace(follower,position_m=pos,yaw_rad=yaw)
            leader_lost=lose_leader and nav.entry is not None
            if leader_lost:
                loss_count.append(len(records))
            # Leader takes longer to satisfy the dwell than follower.
            leader_velocity=Vector3(.2 if clock.polls<=41 else .12,0,0)
            def sample(pose,vel,stamp):
                return SimpleNamespace(estimator=SimpleNamespace(heading_valid=True),
                    attitude=SimpleNamespace(euler_timestamp=DataTimestamp(receive_time_ns=stamp-3_000_000)),
                    world=WorldKinematicState(position=pose.position_m,velocity=vel,
                        frame="WORLD_FLU",transform_valid=True,
                        timestamp=DataTimestamp(receive_time_ns=stamp)))
            lf = self.fb(leader_lost)
            if ground_leader:
                lf = replace(lf, armed=False, airborne=False)
                leader_velocity = Vector3(0,0,0)
            pair = ((leader,sample(leader,leader_velocity,clock.now-10_000_000),
                     lf,SimpleNamespace(ready=True)),
                    (follower,sample(follower,Vector3(0,0,0),clock.now),
                     self.fb(offboard),SimpleNamespace(ready=True)))
            if entry_samples and nav.streamer.running and nav.entry is None:
                pair = entry_samples(nav, *pair)
                if pair[1][2].offboard:
                    holder["expected_entry"] = pair[1][0]
            return pair
        def operator():
            nav=holder["nav"]
            if nav.within and nav.sequence.next_stage is not None:
                stages.append(nav.sequence.next_stage)
                return runner.OperatorCommand.NEXT
            return None
        def verify_start(*args,**kwargs):
            self.assertEqual(clock.polls,41 if ground_leader else 82)
            self.assertEqual(len(records),0)
            return real_nav_start(*args,**kwargs)
        real_nav_start=RelativeNavigator.start
        # Wrap the instance start without changing its authority checks.
        def checked_start(nav,*args,**kwargs):
            self.assertIs(holder["nav"],nav)
            return verify_start(nav,*args,**kwargs)
        # Limit the synthetic clock to the runner and receiver. Background
        # logging and the standard library must retain the real monotonic clock.
        session_time = SimpleNamespace(monotonic=lambda:clock.now/1e9, monotonic_ns=lambda:clock.now)
        observation = feed.observation
        with patch.object(runner.sys,"stdin",SimpleNamespace(isatty=lambda:True)), \
             patch.object(feed,"observation",lambda:observation(now_ns=clock.now)), \
             patch("vision.target_stream.LatestVisionTarget",return_value=feed), \
             patch.object(runner,"HANDOVER_VERIFIED",{"body_4":True,"body_5":True}), \
             patch.object(runner,"RESET_INTERLOCK_TESTED",True), \
             patch.object(runner,"time",session_time), \
             patch.object(runner,"prepare_pair",side_effect=read_pair), \
             patch.object(runner,"read_pair",side_effect=read_pair), \
             patch.object(runner,"RelativeNavigator",side_effect=navigator), \
             patch.object(RelativeNavigator,"start",checked_start), \
             patch.object(runner.TerminalConsole,"validate_terminal"), \
             patch.object(runner.TerminalConsole,"open"), \
             patch.object(runner.TerminalConsole,"close"), \
             patch.object(runner.TerminalConsole,"report"), \
             patch.object(runner.TerminalConsole,"poll_command",side_effect=operator):
            self.assertFalse(runner.RELATIVE_EXECUTION_VERIFIED)
            if lose_leader or expected_fault:
                with self.assertRaisesRegex(RuntimeError,expected_fault or "Leader Position feedback lost"):
                    runner.execute_session(fleet,world,plan,self.guard,args,limits)
            else:
                runner.execute_session(fleet,world,plan,self.guard,args,limits)
        nav=holder["nav"]
        self.assertTrue(nav.terminated)
        self.assertFalse(nav.streamer.running)
        fleet.close.assert_called_once()
        fleet.get_client.assert_called_once_with("body_4")
        self.assertGreater(len(records),0)
        self.assertEqual(client.send_local_position_target.call_count,len(records))
        if expected_fault:
            self.assertEqual(nav.reason, expected_fault)
            self.assertIsNone(nav.entry)
            self.assertIsNone(nav.sequence.active_stage)
            self.assertLess(records[-1][0], clock.now)
        elif lose_leader:
            self.assertEqual(len(loss_count),1)
            self.assertEqual(len(records),loss_count[0])
        else:
            if entry_samples:
                self.assertEqual(nav.entry, holder["expected_entry"])
            self.assertEqual(nav.reason,"MODE_EXIT")
            self.assertEqual(stages,["ALIGN_YAW","ASCEND","TRANSIT","DESCEND"])
            expected = Vector3(2.02, -.01, 1.418) if log_path else Vector3(2,0,1.5)
            self.assertEqual(nav.target,expected)
            self.assertLessEqual(math.dist(records[-1][1].as_tuple(),
                                          nav.target.as_tuple()),.03)
            self.assertEqual(nav.streamer.get_statistics()["max_gap_ms"],50)
        return len(records)

    def test_general_and_ground_entry_cannot_open_airborne_trial(self):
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
