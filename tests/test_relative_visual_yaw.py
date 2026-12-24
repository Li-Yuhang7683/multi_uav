"""Integrated synthetic dual navigation and final vision correction; no UDP."""
import json
import math
import unittest
from dataclasses import asdict, replace
from types import SimpleNamespace

from controller.relative_navigator import RelativeNavigator, RelativeLimits
from controller.relative_visual_yaw import RelativeVisualYawTrial, VISION_WAIT_NS
from controller.offboard_state_machine import OffboardPhase
from formation.relative_preview import IllustrativePose
from formation.relative_sequence import MixedReviewStatus
from formation.relative_task import VISUAL_DOCKING_PLAN, MixedReviewPlan, HorizontalOffset, RelativeWaypoint
from formation.relative_waypoint_edit import WaypointEdit
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import Vector3
from state.yaw_state import yaw_error, local_to_world_yaw, wrap_angle
from vision.frame_timing import CaptureClock, FrameTiming
from vision.position_alignment import PositionAlignment
from vision.target_stream import (LatestVisionTarget, VisionObservation, VisionTarget,
                                  iter_target_payloads)
from vision.yaw_alignment_preview import VisualYawParameters
from scripts.relative_console import RelativeStatus
from scripts.relative_tui import panel_lines

DT = 50_000_000
PARAMS = VisualYawParameters(-1,.3,.25,.5,2,15)
TRANSFORM = CoordinateTransform(math.radians(37),Vector3(.2,-.1,.3))


class RelativeVisionFixture(unittest.TestCase):
    four_stages = False
    preset = None
    visual_params = PARAMS
    initial_waypoints = (RelativeWaypoint(1,1,.7,20),)

    def setUp(self):
        points = () if self.four_stages else self.initial_waypoints
        self.plan = self.preset or MixedReviewPlan("body_5","body_4","WORLD_FLU",90,1.3,
            HorizontalOffset(2,0),.5,points)
        self.trial = RelativeVisualYawTrial(self.visual_params,tag_id=0,duration_s=15)
        self.records=[]
        self.now=1_000_000_000
        self.leader=IllustrativePose("body_5","WORLD_FLU",Vector3(0,0,1),math.radians(157))
        self.follower=IllustrativePose("body_4","WORLD_FLU",Vector3(-1,0,1),0)
        limits = RelativeLimits(2,math.pi,.05,.03,math.radians(5))
        if self.four_stages:
            self.leader = replace(self.leader, yaw_rad=0)
            self.follower = replace(self.follower, position_m=Vector3(0, .5, 1))
            limits = RelativeLimits(.3, math.radians(20), .05, .03, math.radians(5))
        def send(x,y,z,*,yaw):
            self.records.append((self.now,TRANSFORM.local_to_world_position(Vector3(x,y,z)),
                                 local_to_world_yaw(TRANSFORM,yaw),yaw))
            return True
        self.nav=RelativeNavigator(self.plan,TRANSFORM,RelativeCoordinateValidator(),send,
                                   limits, visual_trial=self.trial)

    def feedback(self,offboard):
        return SimpleNamespace(heartbeat_fresh=True,landed_state_fresh=True,armed=True,
                               airborne=True,offboard=offboard,main_mode=6 if offboard else 3)

    def tick(self, *, offboard=True, next_requested=False, edit=None, error=8,
             valid=True, tag=0, continuity=1, receipt=None, follow=True,
             follower_ns=None, leader_ns=None, velocity=None):
        self.now+=DT
        if follow and self.records:
            _,p,y,_=self.records[-1]
            self.follower=replace(self.follower,position_m=p,yaw_rad=y)
        t=VisionTarget(self.now,self.now,tag,(0,0,200),0,error,error,False) if valid else None
        received = self.now-1 if receipt is None else receipt
        o=VisionObservation(self.now,True,t,received,
                            continuity,"" if valid else "INVALID_TARGET",
                            timing=FrameTiming.simulated(received) if valid else None)
        return self.nav.update(self.leader,self.follower,self.feedback(offboard),
            now_ns=self.now,follower_sample_ns=self.now if follower_ns is None else follower_ns,
            leader_sample_ns=self.now if leader_ns is None else leader_ns,
            follower_velocity=velocity,hover_ready=True,next_requested=next_requested,
            waypoint_edit=edit,vision_observation=o)

    def enter(self):
        self.nav.start(self.leader,self.follower,self.feedback(False),
            SimpleNamespace(authorized=True),now_ns=self.now,follower_sample_ns=self.now)
        for _ in range(33):
            self.tick(offboard=False)
        self.assertIs(self.nav.fsm.phase,OffboardPhase.WAIT_OFFBOARD)
        self.tick()

    def reach(self,stage,*,valid=True,ticks=150):
        self.tick(next_requested=True,valid=valid)
        for _ in range(ticks):
            if self.nav.within and self.nav.sequence.status in (
                    MixedReviewStatus.HOLDING,MixedReviewStatus.FINAL_HOLD):
                break
            self.tick(valid=valid)
        self.assertFalse(self.nav.terminated,self.nav.reason)
        self.assertEqual(self.nav.sequence.active_stage,stage)
        self.assertTrue(self.nav.within)


class VisualDockingTests(RelativeVisionFixture):
    four_stages = True
    preset = VISUAL_DOCKING_PLAN

    def test_diagonal_descent_waits_for_measured_height_then_fresh_tag(self):
        self.enter()
        entry = self.follower.position_m
        self.reach("ALIGN_YAW", ticks=190)
        self.assertEqual(self.nav.target, entry)
        self.assertAlmostEqual(math.degrees(self.nav.target_yaw), 161.445046)
        self.reach("ASCEND")
        self.assertEqual(self.nav.target, replace(entry, z=2.3))
        self.reach("TRANSIT")
        self.assertEqual(self.nav.target, Vector3(-.5, -1, 2.3))
        self.assertIsNone(self.trial.arrived_ns)
        self.tick(next_requested=True, valid=False)
        goal = self.leader.to_world(Vector3(.049894, -.485999, .314868))
        self.assertEqual(self.nav.target, goal)
        for _ in range(90):
            self.assertTrue(self.tick(follow=False, valid=False))
        self.assertEqual(self.nav.reference, goal)
        self.follower = replace(self.follower, position_m=replace(goal, z=goal.z-.082),
                                yaw_rad=math.radians(161.445046))
        for _ in range(30):
            self.assertTrue(self.tick(follow=False))
            self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")
        for _ in range(30):
            self.assertTrue(self.tick(valid=False))
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.tick()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.tick()
        self.assertGreater(self.trial.offset_deg, 0)
        self.assertEqual(self.nav.target, goal)
        self.assertGreater(math.degrees(self.nav.target_yaw), 161.445046)


class FinalDescentVisionTests(RelativeVisionFixture):
    four_stages = True

    def start_final_descent(self):
        # Four-stage airborne profile. Keep a valid Tag visible even before arrival.
        self.enter()
        for stage in ("ALIGN_YAW", "ASCEND", "TRANSIT"):
            self.reach(stage)
            self.assertIs(self.nav.sequence.status, MixedReviewStatus.HOLDING)
            self.assertIsNone(self.trial.arrived_ns)
            self.assertEqual(self.trial.offset_deg, 0)
        self.tick(next_requested=True)
        self.assertEqual(self.nav.sequence.active_stage, "DESCEND")
        self.assertEqual(self.nav.target, self.leader.to_world(Vector3(2, 0, .5)))
        self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")

    def finish_reference_only(self):
        self.start_final_descent()
        for _ in range(60):
            self.assertTrue(self.tick(follow=False))
        self.assertEqual(self.nav.reference, self.nav.target)
        self.assertFalse(self.nav.within)

    def test_replaying_one_position_with_fresh_tag_never_activates_or_advances_time(self):
        self.finish_reference_only()
        self.tick(valid=False)
        stamp = self.now
        self.assertTrue(self.nav.within)
        for i in range(1, 5):
            self.assertTrue(self.tick(follower_ns=stamp))
            self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")
            self.assertEqual(self.trial.offset_deg, 0)
            self.assertIsNone(self.trial.arrived_ns)
            self.assertEqual(self.nav.final_arrival.stable_s, 0.)
            self.assertEqual(self.nav.final_arrival.reason,
                             "WAIT_NEW_POSITION" if i <= 2 else "SAMPLE_STALE")
        for _ in range(20):
            self.tick()
        self.assertEqual(self.nav.final_arrival.stable_s, .95)
        self.assertIs(self.nav.sequence.status, MixedReviewStatus.REVIEWING)
        status = RelativeStatus.capture(self.nav, self.follower)
        panel = panel_lines(status, leader_id="body_5", follower_id="body_4",
                            follower_xyz=self.follower.position_m.as_tuple(), ready=None, armed=None)
        self.assertIn("Final stable 0.95/1.00 s", panel[3])
        self.tick()
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.tick()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.offset_deg, 0)

    def test_tag_cannot_start_on_duplicate_feedback_even_after_qualification(self):
        self.finish_reference_only()
        for _ in range(21):
            self.tick(valid=False)
        deadline = self.trial.arrived_ns + VISION_WAIT_NS
        stamp = self.now
        for i in range(1, VISION_WAIT_NS // DT + 1):
            # Remain within the normal 200 ms telemetry freshness window.
            # Two out-of-tolerance pulses every 4 ticks prevent requalification.
            if i <= 3:
                self.tick(leader_ns=stamp)
            elif i % 4 in (0, 1):
                self.drift_tick(dz=-.082)
            else:
                self.tick()
            self.assertIsNone(self.trial.active_ns)
            self.assertEqual(self.trial.offset_deg, 0)
            if self.now < deadline:
                self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.assertEqual(self.now, deadline)
        self.assertEqual(self.trial.reason, "VISION_WAIT_TIMEOUT_TAKEOVER")
        self.assert_world_hold(self.follower)

    def test_between_tx_excursion_revokes_stability_without_an_extra_transmission(self):
        self.finish_reference_only()
        for _ in range(20):
            self.tick()
        self.assertEqual(self.nav.final_arrival.stable_s, .95)
        sent = len(self.records)
        out = replace(self.follower, position_m=Vector3(2, 0, 1.418))
        now = self.now + 5_000_000
        self.assertFalse(self.nav.update(self.leader, out, self.feedback(True), now_ns=now,
                                         follower_sample_ns=now, leader_sample_ns=now))
        self.assertEqual(len(self.records), sent)
        self.assertEqual(self.nav.final_arrival.reason, "OUTSIDE_TOLERANCE")
        for _ in range(20):
            self.assertTrue(self.tick())
            self.assertIsNone(self.trial.arrived_ns)
        self.assertEqual(self.nav.final_arrival.stable_s, .95)
        self.assertEqual(self.records[-1][0]-self.records[sent-1][0], 20*DT)

    def test_fast_visible_pass_inside_tolerance_and_high_measured_speed_both_block(self):
        self.finish_reference_only()
        for i in range(30):
            self.follower = replace(self.follower, position_m=Vector3(2+(-1)**i*.02, 0, 1.5),
                                    yaw_rad=math.pi/2)
            self.tick(follow=False, velocity=Vector3(0,0,0))
            self.assertTrue(self.nav.within)
            self.assertIsNone(self.trial.arrived_ns)
        for _ in range(25):
            self.tick(velocity=Vector3(0, 0, -.06))
            self.assertEqual(self.nav.final_arrival.reason, "RELATIVE_SPEED_HIGH")
            self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")
        for _ in range(21):
            self.tick(velocity=Vector3(0,0,0))
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")

    def test_relative_motion_and_heading_wrap_qualify_without_absolute_hover(self):
        self.leader = replace(self.leader, yaw_rad=math.radians(89.8))
        self.follower = replace(self.follower, yaw_rad=math.radians(179.8))
        self.finish_reference_only()
        previous = self.nav.target
        for i in range(1, 24):
            self.leader = replace(self.leader, position_m=Vector3(.004*i, 0, 1+.003*i),
                                  yaw_rad=math.radians(89.8+.02*i))
            pos = self.leader.to_world(Vector3(2, 0, .5))
            self.follower = replace(self.follower, position_m=pos,
                                    yaw_rad=wrap_angle(self.leader.yaw_rad + math.pi/2))
            v = Vector3(*((b-a)/.05 for a,b in zip(previous.as_tuple(), pos.as_tuple())))
            self.assertGreater(v.norm(), .05)
            self.assertTrue(self.tick(follow=False, velocity=v))
            self.assertTrue(self.nav.within)
            if i < 22:
                self.assertIsNone(self.trial.arrived_ns)
            previous = pos
        self.assertLess(self.follower.yaw_rad, 0)
        self.assertEqual(self.nav.final_arrival.qualified_ns, self.now-DT)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.offset_deg, 0)

    def test_descend_auto_starts_only_on_fresh_post_arrival_tag(self):
        self.start_final_descent()
        stream = self.nav.streamer
        # No more NEXT events. Simulated measurements follow the last sent reference.
        first_inside = None
        for _ in range(80):
            self.assertTrue(self.tick())
            if self.nav.within and first_inside is None:
                first_inside = self.now
            if self.nav.sequence.status is MixedReviewStatus.FINAL_HOLD:
                break
            self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")
            self.assertIsNone(self.trial.arrived_ns)
        self.assertGreaterEqual(self.now - first_inside, 1_000_000_000)
        self.assertEqual(self.nav.final_arrival.samples, 21)
        self.assertTrue(self.nav.within)
        self.assertIs(self.nav.sequence.status, MixedReviewStatus.FINAL_HOLD)
        self.assertEqual(self.trial.arrived_ns, self.now)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.tick(receipt=self.trial.arrived_ns - 1)
        self.tick(tag=1)
        self.assertIsNone(self.trial.active_ns)
        self.assertEqual(self.trial.offset_deg, 0)
        self.tick()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.reason, "PRIMED_NO_INTEGRATION")
        self.assertEqual(self.trial.offset_deg, 0)
        for i in range(1, 11):
            self.assertTrue(self.tick(error=8))
            # +8 deg saturates the 2 deg/s correction rate at 20 Hz.
            self.assertAlmostEqual(self.trial.offset_deg, .1 * i)
            _, xyz, yaw, _ = self.records[-1]
            self.assertAlmostEqual(math.dist(xyz.as_tuple(), (2, 0, 1.5)), 0)
            self.assertAlmostEqual(math.degrees(yaw), 90 + .1 * i)
        self.assertIs(self.nav.streamer, stream)
        self.assertEqual(stream.sent_count, len(self.records))

    def test_descend_arrival_limits_are_inclusive_on_both_sides(self):
        self.start_final_descent()
        # Finish the reference slew without reporting any in-tolerance sample.
        for _ in range(60):
            self.tick(follow=False)
        self.assertEqual(self.nav.reference, Vector3(2, 0, 1.5))
        self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")

        for dx, dy, dz, angle, inside in (
            (.050000001, 0, 0, 0, False), (-.050000001, 0, 0, 0, False),
            (.04, .04, 0, 0, False), (0, 0, -.030000001, 0, False),
            (0, 0, .030000001, 0, False), (0, 0, 0, 5.000001, False),
            (0, 0, 0, -5.000001, False),
            (.05, 0, 0, 0, True), (-.05, 0, 0, 0, True),
            (0, .05, 0, 0, True), (0, -.05, 0, 0, True),
            (0, 0, .03, 0, True), (0, 0, -.03, 0, True),
            (.03, -.04, .03, 5, True), (-.03, .04, -.03, -5, True),
        ):
            with self.subTest(dx=dx, dy=dy, dz=dz, angle=angle):
                self.follower = replace(self.follower, position_m=Vector3(2+dx, dy, 1.5+dz),
                                        yaw_rad=math.radians(90+angle))
                self.assertTrue(self.tick(follow=False, valid=False))
                self.assertIs(self.nav.within, inside)
                self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")
        # Jumping between opposite boundaries was fast motion. Remaining
        # stationary at the exact last boundary must still qualify.
        for _ in range(21):
            self.tick(follow=False, valid=False)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.tick(follow=False)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.offset_deg, 0)

    def test_descend_historical_82mm_low_blocks_until_height_recovers(self):
        self.start_final_descent()
        # Replay the signed terminal errors, not an inferred historical leader pose.
        # Hold measurements above the target until the reference finishes descending
        # so no earlier in-tolerance measurement can latch final arrival.
        for _ in range(60):
            self.assertTrue(self.tick(follow=False))
        self.assertEqual(self.nav.reference, self.nav.target)
        self.assertAlmostEqual(self.nav.reference_yaw, math.pi / 2)
        self.follower = replace(self.follower, yaw_rad=math.pi / 2,
                                position_m=Vector3(2 - .009, -.026, 1.5 - .082))
        # Even a full wait window before qualification must not consume the deadline.
        for _ in range(VISION_WAIT_NS // DT + 1):
            self.assertTrue(self.tick(follow=False))
            self.assertIs(self.nav.fsm.phase, OffboardPhase.HOLD)
            self.assertIs(self.nav.sequence.status, MixedReviewStatus.REVIEWING)
            self.assertFalse(self.nav.within)
            self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")
            self.assertIsNone(self.trial.arrived_ns)
            self.assertIsNone(self.trial.active_ns)
            self.assertEqual(self.trial.offset_deg, 0)
            self.assertAlmostEqual(self.records[-1][2], math.pi / 2)

        # Change only Z, keeping the historical horizontal errors and matching Tag.
        for mm, expected in ((31, False), (29, True)):
            pos = replace(self.follower.position_m, z=1.5 - mm / 1000)
            self.follower = replace(self.follower, position_m=pos)
            self.assertTrue(self.tick(follow=False))
            self.assertIs(self.nav.within, expected)
        for _ in range(20):
            self.assertIsNone(self.trial.arrived_ns)
            self.assertTrue(self.tick(follow=False))
        self.assertEqual(self.trial.arrived_ns, self.now)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.tick(follow=False)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.offset_deg, 0)
        self.tick(follow=False)
        self.assertGreater(self.trial.offset_deg, 0)

    def test_descend_82mm_drift_during_tag_wait_blocks_activation(self):
        self.start_final_descent()
        for _ in range(80):
            self.assertTrue(self.tick(valid=False))
        self.assertIs(self.nav.sequence.status, MixedReviewStatus.FINAL_HOLD)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        first_arrival = self.trial.arrived_ns
        self.follower = replace(self.follower, position_m=Vector3(2, 0, 1.5 - .082))
        for _ in range(20):
            self.assertTrue(self.tick(follow=False))
            self.assertFalse(self.nav.within)
            self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
            self.assertIsNone(self.trial.active_ns)
            self.assertEqual(self.trial.offset_deg, 0)
        for _ in range(21):
            self.tick()
            self.assertTrue(self.nav.within)
            self.assertIsNone(self.trial.active_ns)
            self.assertEqual(self.trial.arrived_ns, first_arrival)
        self.assertEqual(self.nav.final_arrival.qualified_ns, self.now)
        self.tick(receipt=self.nav.final_arrival.qualified_ns - 1)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.tick()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.offset_deg, 0)


    def activate_final_yaw(self, heading=0):
        if heading:
            self.leader = replace(self.leader, yaw_rad=math.radians(heading))
            self.follower = replace(self.follower, position_m=Vector3(0, 0, 1),
                                    yaw_rad=math.radians(math.remainder(heading + 90, 360)))
        self.start_final_descent()
        for _ in range(80):
            self.assertTrue(self.tick())
            if self.trial.phase == "VISUAL_YAW" and self.trial.offset_deg > 0:
                break
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertGreater(self.trial.offset_deg, 0)
        self.assertEqual(self.nav.reference, self.leader.to_world(Vector3(2, 0, .5)))
        self.assertTrue(self.nav.within)

    def drift_tick(self, dx=0, dy=0, dz=0):
        # Offset the measured pose from the previous transmitted reference.
        ref = self.nav.reference
        self.follower = replace(self.follower, position_m=Vector3(
            ref.x + dx, ref.y + dy, ref.z + dz), yaw_rad=self.nav.reference_yaw)
        self.assertTrue(self.tick(follow=False))

    def assert_world_hold(self, pose):
        self.assertTrue(self.trial.takeover_required)
        self.assertEqual(self.nav.target, pose.position_m)
        self.assertEqual(self.nav.reference, pose.position_m)
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw, pose.yaw_rad), 0)
        self.assertAlmostEqual(yaw_error(self.nav.reference_yaw, pose.yaw_rad), 0)
        _, xyz, world_yaw, local_yaw = self.records[-1]
        self.assertLess(math.dist(xyz.as_tuple(), pose.position_m.as_tuple()), 1e-12)
        self.assertAlmostEqual(yaw_error(world_yaw, pose.yaw_rad), 0)
        self.assertAlmostEqual(yaw_error(local_yaw, TRANSFORM.local_x_yaw_rad-pose.yaw_rad), 0)
        self.assertFalse(self.nav.within)

    def test_loss_latches_actual_world_pose_on_first_tick_despite_motion_and_recovery(self):
        self.activate_final_yaw()
        anchor = replace(self.follower, position_m=Vector3(2.02, -.01, 1.418),
                         yaw_rad=math.radians(84))
        self.follower = anchor
        offset = self.trial.offset_deg
        self.assertTrue(self.tick(valid=False, continuity=2, follow=False))
        self.assert_world_hold(anchor)
        start, count = self.now, len(self.records)
        # Recovered Tag, a crossing of +/-180 degrees, and new measured drift
        # must not rebase the hold or apply the frozen relative correction.
        for i in range(1, 61):
            self.leader = replace(self.leader, position_m=Vector3(.02*i, -.01*i, 1+.005*i),
                                  yaw_rad=wrap_angle(math.radians(168+i)))
            self.follower = replace(anchor, position_m=Vector3(2.05, .03, 1.47),
                                    yaw_rad=math.radians(-179))
            self.assertTrue(self.tick(error=-12, continuity=2, follow=False,
                                      next_requested=True))
            self.assert_world_hold(anchor)
            self.assertEqual(self.trial.reason, "VISION_LOST_TAKEOVER")
            self.assertEqual(self.trial.hold_ns, start)
            self.assertEqual(self.trial.offset_deg, offset)
            self.assertEqual(self.nav.sequence.active_stage, "DESCEND")
        self.assertEqual(len(self.records), count+60)
        self.assertEqual(self.nav.streamer.max_observed_gap_ns, DT)
        self.assertFalse(self.nav.update(self.leader, self.follower, self.feedback(False),
                         now_ns=self.now+1_000_000, follower_sample_ns=self.now))
        self.assertEqual(self.nav.reason, "MODE_EXIT")
        self.assertEqual(len(self.records), count+60)

    def test_fault_precedes_simultaneous_edit_and_never_sends_out_of_band(self):
        for delay in (DT, 5_000_000):
            with self.subTest(delay=delay):
                self.setUp()
                self.activate_final_yaw()
                request = WaypointEdit("insert_next", RelativeWaypoint(.8,1.2,.85,-30),
                                       "DESCEND", self.nav.waypoint_revision)
                anchor = replace(self.follower, position_m=Vector3(2.01, 0, 1.49),
                                 yaw_rad=math.radians(89))
                n = len(self.records)
                t = self.now + delay
                loss = VisionObservation(t, False, None, None, 2, "DISCONNECTED")
                sent = self.nav.update(self.leader, anchor, self.feedback(True),
                            now_ns=t, follower_sample_ns=t, next_requested=True,
                            waypoint_edit=request, vision_observation=loss)
                self.assertEqual(sent, delay == DT)
                self.assertEqual(self.trial.hold_ns, t)
                self.assertFalse(self.nav.last_waypoint_edit_result.accepted)
                self.assertEqual(self.nav.last_waypoint_edit_result.reason, "VISUAL_TAKEOVER_REQUIRED")
                self.assertEqual(self.nav.waypoint_revision, 0)
                if delay < DT:
                    self.assertEqual(len(self.records), n)
                    self.assertTrue(self.tick(continuity=2))
                self.assertEqual(len(self.records), n+1)
                self.assert_world_hold(anchor)

    def insert(self, x=1):
        return WaypointEdit("insert_next", RelativeWaypoint(x, 0, .5, 90), "DESCEND", 0)

    def poll(self, ms, *, edit=None, lost=False, next_requested=False, follower=None):
        """Poll inside the current send interval without advancing the fake sender."""
        t = self.now + ms*1_000_000
        sample = VisionTarget(t, t, 0, (0, 0, 200), 0, 8, 8, False)
        obs = (VisionObservation(t, False, None, None, 2, "DISCONNECTED") if lost else
               VisionObservation(t, True, sample, t, 1, "", timing=FrameTiming.simulated(t)))
        return self.nav.update(self.leader, follower or self.follower, self.feedback(True),
            now_ns=t, follower_sample_ns=t, waypoint_edit=edit,
            next_requested=next_requested, vision_observation=obs)

    def test_loss_before_or_after_edit_during_same_send_interval_is_latched(self):
        for edit_first in (False, True):
            with self.subTest(edit_first=edit_first):
                self.setUp()
                self.activate_final_yaw()
                count, offset = len(self.records), self.trial.offset_deg
                anchor = replace(self.follower, position_m=Vector3(2.01, -.01, 1.5))
                if edit_first:
                    self.assertFalse(self.poll(5, edit=self.insert(), next_requested=True))
                    self.assertTrue(self.nav.waypoint_edit_pending)
                    self.assertIsNone(self.nav.last_waypoint_edit_result)
                    self.assertEqual(self.trial.phase, "VISUAL_YAW")
                    self.assertEqual(self.nav.waypoint_revision, 0)
                self.assertFalse(self.poll(15, follower=anchor, lost=True))
                self.assertFalse(self.poll(30, edit=None if edit_first else self.insert()))
                self.assertEqual(self.trial.hold_ns, self.now+15_000_000)
                self.assertEqual(len(self.records), count)
                self.assertTrue(self.tick(next_requested=True))
                self.assert_world_hold(anchor)
                self.assertEqual(self.trial.offset_deg, offset)
                self.assertFalse(self.nav.waypoint_edit_pending)
                self.assertEqual(self.nav.last_waypoint_edit_result.reason, "VISUAL_TAKEOVER_REQUIRED")
                self.assertEqual(self.nav.sequence.active_stage, "DESCEND")
                self.assertEqual(self.nav.plan, self.plan)
                self.assertEqual(self.nav.waypoint_revision, 0)
                self.assertEqual(len(self.records), count+1)

    def test_missing_snapshot_between_ticks_is_loss_in_either_order(self):
        for edit_first in (False, True):
            with self.subTest(edit_first=edit_first):
                self.setUp()
                self.activate_final_yaw()
                count = len(self.records)
                if edit_first:
                    self.poll(5, edit=self.insert())
                now = self.now+12_000_000
                self.assertFalse(self.nav.update(self.leader, self.follower, self.feedback(True),
                    now_ns=now, follower_sample_ns=now, vision_observation=None))
                self.assertEqual(self.trial.hold_ns, now)
                self.assertEqual(self.trial.reason, "VISION_LOST_TAKEOVER")
                self.poll(20, edit=None if edit_first else self.insert())
                self.assertEqual(len(self.records), count)
                self.assertTrue(self.tick(next_requested=True))
                self.assertFalse(self.nav.last_waypoint_edit_result.accepted)
                self.assertEqual(self.nav.plan, self.plan)
                self.assertEqual(self.nav.waypoint_revision, 0)

    def test_between_tick_edit_commits_once_only_after_send_and_consumes_next(self):
        self.activate_final_yaw()
        count, offset = len(self.records), self.trial.offset_deg
        self.poll(5, edit=self.insert())
        self.poll(20, edit=self.insert(), next_requested=True)
        self.assertEqual(self.nav.plan, self.plan)
        self.assertEqual(len(self.records), count)
        sent = self.nav.streamer.sender
        def verify_before_commit(*args, **kwargs):
            self.assertEqual(self.nav.waypoint_revision, 0)
            self.assertEqual(self.nav.plan, self.plan)
            self.assertEqual(self.trial.phase, "VISUAL_YAW")
            return sent(*args, **kwargs)
        self.nav.streamer.sender = verify_before_commit
        self.assertTrue(self.tick(next_requested=True))
        self.nav.streamer.sender = sent
        self.assertFalse(self.nav.waypoint_edit_pending)
        self.assertTrue(self.nav.last_waypoint_edit_result.accepted)
        self.assertEqual(self.nav.waypoint_revision, 1)
        self.assertEqual(self.nav.sequence.active_stage, "DESCEND")
        self.assertEqual(self.nav.sequence.next_stage, "P1")
        self.assertEqual(self.trial.phase, "WAIT_NEXT_WAYPOINT")
        self.assertEqual(self.trial.offset_deg, offset)
        self.assertEqual(len(self.records), count+1)
        self.assertEqual(self.nav.streamer.max_observed_gap_ns, DT)
        self.assertTrue(self.tick(next_requested=True))
        self.assertEqual(self.nav.sequence.active_stage, "P1")
        self.assertEqual(self.trial.offset_deg, 0)

    def test_pending_edit_rechecked_against_latest_measurement_or_conflicting_request(self):
        for competing in (False, True):
            with self.subTest(competing=competing):
                self.setUp()
                self.activate_final_yaw()
                self.poll(5, edit=self.insert())
                if competing:
                    self.tick(edit=self.insert(1.2), next_requested=True)
                    expected = "CONFLICTING_WAYPOINT_EDITS"
                else:
                    self.drift_tick(dz=-.082)
                    expected = "EDIT_REQUIRES_MEASURED_HOLD"
                self.assertEqual(self.nav.last_waypoint_edit_result.reason, expected)
                self.assertFalse(self.nav.waypoint_edit_pending)
                self.assertEqual(self.trial.phase, "VISUAL_YAW")
                self.assertEqual(self.nav.plan, self.plan)
                self.tick(next_requested=True)
                self.assertEqual(self.nav.sequence.active_stage, "DESCEND")

    def test_stop_feedback_manual_exit_and_failed_tx_cannot_acknowledge_an_edit(self):
        for reason in ("OPERATOR_STOP", "FLIGHT_FEEDBACK_INVALID", "MODE_EXIT",
                       "SETPOINT_STREAM_LOST", "TX_FAILED", "TX_EXCEPTION"):
            with self.subTest(reason=reason):
                self.setUp()
                self.activate_final_yaw()
                count = len(self.records)
                self.poll(5, edit=self.insert())
                if reason == "OPERATOR_STOP":
                    self.nav.stop(now_ns=self.now+10_000_000)
                elif reason.startswith("TX_"):
                    def failed(*args, **kwargs):
                        if reason == "TX_EXCEPTION":
                            raise OSError("synthetic")
                        return False
                    self.nav.streamer.sender = failed
                    self.tick(next_requested=True)
                else:
                    fb = self.feedback(reason == "SETPOINT_STREAM_LOST")
                    fb.heartbeat_fresh = reason != "FLIGHT_FEEDBACK_INVALID"
                    t = self.now + (5*DT if reason == "SETPOINT_STREAM_LOST" else DT)
                    self.nav.update(self.leader, self.follower, fb, now_ns=t, follower_sample_ns=t,
                                    next_requested=True, vision_observation=None)
                self.assertTrue(self.nav.terminated)
                self.assertEqual(self.nav.reason, reason)
                self.assertEqual(self.nav.last_waypoint_edit_result.reason, reason)
                self.assertFalse(self.nav.last_waypoint_edit_result.accepted)
                self.assertFalse(self.nav.waypoint_edit_pending)
                self.assertEqual((self.nav.plan, self.nav.waypoint_revision), (self.plan, 0))
                self.assertEqual(self.trial.phase, "VISUAL_YAW")
                self.assertEqual(len(self.records), count)

    def test_takeover_cannot_override_stop_or_feedback_and_send_faults(self):
        for fault in ("OPERATOR_STOP", "FLIGHT_FEEDBACK_INVALID", "SETPOINT_STREAM_LOST", "TX_FAILED"):
            with self.subTest(fault=fault):
                self.setUp()
                self.activate_final_yaw()
                self.assertTrue(self.tick(valid=False))
                anchor, count = self.nav.takeover_pose, len(self.records)
                if fault == "OPERATOR_STOP":
                    self.nav.stop(now_ns=self.now)
                elif fault == "FLIGHT_FEEDBACK_INVALID":
                    feedback = self.feedback(True)
                    feedback.heartbeat_fresh = False
                    self.assertFalse(self.nav.update(self.leader, self.follower, feedback,
                                     now_ns=self.now+1, follower_sample_ns=self.now))
                else:
                    if fault == "SETPOINT_STREAM_LOST":
                        self.now += self.nav.streamer.max_gap_ns
                    else:
                        self.nav.streamer.sender = lambda *args, **kwargs: False
                    self.assertFalse(self.tick())
                self.assertEqual(self.nav.reason, fault)
                self.assertTrue(self.nav.terminated)
                self.assertFalse(self.nav.streamer.running)
                self.assertIsNone(self.nav.takeover_remaining_s)
                self.assertFalse(self.tick())
                self.assertEqual(len(self.records), count)
                self.assertEqual(self.nav.takeover_pose, anchor)

    def test_active_82mm_low_keeps_integrating_outside_arrival_tolerance(self):
        self.activate_final_yaw()
        initial = self.trial.offset_deg
        for i in range(1, 21):
            self.drift_tick(dz=-.082)
            self.assertFalse(self.nav.within)
            self.assertIs(self.nav.sequence.status, MixedReviewStatus.FINAL_HOLD)
            self.assertEqual(self.trial.phase, "VISUAL_YAW")
            self.assertIsNone(self.trial.hold_ns)
            self.assertAlmostEqual(self.trial.offset_deg, initial + i * .1)
            _, xyz, yaw, _ = self.records[-1]
            self.assertAlmostEqual(math.dist(xyz.as_tuple(), (2, 0, 1.5)), 0)
            self.assertAlmostEqual(math.degrees(yaw), 90 + initial + i * .1)
        self.drift_tick(dx=-.009, dy=-.026, dz=-.082)
        self.assertFalse(self.nav.within)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertAlmostEqual(self.trial.offset_deg, initial + 2.1)

    def test_active_strict_tracking_boundary_and_manual_exit(self):
        self.activate_final_yaw()
        # Include nonzero coordinates and a three-dimensional norm of 200 mm.
        for delta in ((0, .199, 0), (0, .200, 0), (.200, 0, 0), (-.200, 0, 0),
                      (0, 0, .200), (0, 0, -.200), (.12, 0, -.16), (-.12, 0, .16)):
            previous = self.trial.offset_deg
            self.drift_tick(*delta)
            self.assertEqual(self.trial.phase, "VISUAL_YAW")
            self.assertGreater(self.trial.offset_deg, previous)
        frozen = self.trial.offset_deg
        self.drift_tick(dy=.201)
        self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
        self.assertEqual(self.trial.reason, "POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertEqual(self.trial.offset_deg, frozen)
        hold = self.follower
        self.assert_world_hold(hold)
        self.assertAlmostEqual(math.degrees(self.records[-1][2]), 90 + frozen)
        status = RelativeStatus.capture(self.nav, self.follower)
        lines = panel_lines(status, leader_id="body_5", follower_id="body_4",
                            follower_xyz=self.follower.position_m.as_tuple(),
                            ready=None, armed=None)
        self.assertIn("RC: switch follower to Position now", lines)
        # Recovered XYZ and a reversed visual error must not restart integration.
        for _ in range(20):
            self.assertTrue(self.tick(error=-8))
            self.assert_world_hold(hold)
            self.assertTrue(self.trial.takeover_required)
            self.assertEqual(self.trial.offset_deg, frozen)
        sent = len(self.records)
        self.assertFalse(self.tick(offboard=False))
        self.assertEqual(self.nav.reason, "MODE_EXIT")
        self.assertFalse(self.nav.streamer.running)
        self.assertEqual(len(self.records), sent)

    def test_waiting_tracking_edge_and_small_real_excess(self):
        self.start_final_descent()
        for _ in range(80):
            self.tick(valid=False)
        self.drift_tick(dx=.20)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.assertFalse(self.nav.within)
        self.drift_tick(dx=-.200000001)
        self.assertEqual(self.trial.reason, "POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assert_world_hold(self.follower)

    def test_active_combined_xyz_deviation_latches_until_timeout(self):
        self.activate_final_yaw()
        frozen = self.trial.offset_deg
        # Each axis and the horizontal norm are below 200 mm; 3D norm is 208 mm.
        self.drift_tick(dx=.12, dy=-.12, dz=-.12)
        self.assertEqual(self.trial.reason, "POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertEqual(self.trial.hold_ns, self.now)
        self.assertEqual(self.trial.offset_deg, frozen)
        hold = self.follower
        self.assert_world_hold(hold)
        sent = len(self.records)
        for _ in range(199):
            self.assertTrue(self.tick())
            self.assert_world_hold(hold)
            self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
            self.assertEqual(self.trial.offset_deg, frozen)
        self.assertFalse(self.tick())
        self.assertEqual(self.now - self.trial.hold_ns, 10_000_000_000)
        self.assertEqual(self.nav.reason, "VISUAL_TAKEOVER_TIMEOUT")
        self.assertTrue(self.nav.terminated)
        self.assertFalse(self.nav.streamer.running)
        self.assertFalse(self.tick())
        self.assertEqual(len(self.records), sent + 199)

    def test_active_deviation_uses_sent_reference_not_live_destination(self):
        self.activate_final_yaw()
        # Synthetic destination jump with the follower still tracking the stream.
        self.leader = replace(self.leader, position_m=Vector3(.3, 0, 1))
        self.assertTrue(self.tick())
        self.assertFalse(self.nav.within)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertAlmostEqual(self.nav.target.x, 2.3)
        self.assertAlmostEqual(self.nav.reference.x, 2.015)
        frozen = self.trial.offset_deg
        self.drift_tick(dz=-.201)
        self.assertEqual(self.trial.reason, "POSITION_TRACKING_DEVIATION_TAKEOVER")
        hold = self.follower
        self.assert_world_hold(hold)
        self.assertTrue(self.tick())
        self.assertEqual(self.trial.offset_deg, frozen)
        self.assert_world_hold(hold)
        self.assertAlmostEqual(self.records[-1][1].x, 2.015)
        self.assertAlmostEqual(math.degrees(self.records[-1][2]), 90 + frozen)


    def motion_tick(self, xyz, heading, *, error=8, expect_lag=False):
        # Feed wrapped telemetry but derive expected targets from the continuous angle.
        angle = math.radians(heading)
        self.leader = replace(self.leader, position_m=Vector3(*xyz),
                              yaw_rad=math.radians(math.remainder(heading, 360)))
        previous_ns, previous_xyz, previous_yaw, previous_local = self.records[-1]
        previous_offset = self.trial.offset_deg
        self.assertTrue(self.tick(error=error))
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertIs(self.nav.sequence.status, MixedReviewStatus.FINAL_HOLD)
        now, sent_xyz, sent_yaw, local = self.records[-1]
        self.assertEqual(now - previous_ns, DT)
        self.assertEqual(self.nav.streamer.sent_count, len(self.records))
        offset = self.trial.offset_deg
        self.assertLessEqual(abs(offset - previous_offset), .1 + 1e-10)
        if error == 8:
            self.assertAlmostEqual(offset, previous_offset + .1)

        expected = (xyz[0] + 2 * math.cos(angle), xyz[1] + 2 * math.sin(angle), xyz[2] + .5)
        self.assertAlmostEqual(math.dist(self.nav.target.as_tuple(), expected), 0)
        expected_yaw = heading + 90 + offset
        self.assertAlmostEqual(math.remainder(math.degrees(self.nav.target_yaw) - expected_yaw, 360), 0)
        # Both the world and the 37-degree rotated PX4 frame must take the short arc.
        turn = math.remainder(math.degrees(sent_yaw - previous_yaw), 360)
        local_turn = math.remainder(math.degrees(local - previous_local), 360)
        self.assertAlmostEqual(local_turn, -turn)
        remaining = math.remainder(expected_yaw - math.degrees(previous_yaw), 360)
        self.assertAlmostEqual(turn, min(1, max(-1, remaining)))
        self.assertTrue(-math.pi <= local < math.pi)
        self.assertTrue(-math.pi <= sent_yaw < math.pi)
        step = math.dist(sent_xyz.as_tuple(), previous_xyz.as_tuple())
        distance = math.dist(previous_xyz.as_tuple(), expected)
        self.assertAlmostEqual(step, min(.015, distance))
        # Verify direction too: each step reduces distance by its full length.
        self.assertAlmostEqual(math.dist(sent_xyz.as_tuple(), expected), distance - step)
        if not expect_lag:
            self.assertAlmostEqual(math.dist(sent_xyz.as_tuple(), expected), 0)
            self.assertAlmostEqual(math.remainder(math.degrees(sent_yaw) - expected_yaw, 360), 0)
            self.assertAlmostEqual(math.remainder(math.degrees(local) - (37 - expected_yaw), 360), 0)

    def test_active_horizontal_translation_and_vertical_reversal(self):
        self.activate_final_yaw()
        for i in range(1, 41):
            self.motion_tick((.006 * i, -.008 * i, 1), 0)
        for i in range(1, 81):
            self.motion_tick((.24, -.32, 1 + .01 * min(i, 80 - i)), 0)
        self.assertAlmostEqual(self.trial.offset_deg, 12.1)

    def test_active_leader_wrap_both_directions_with_xyz_motion(self):
        self.activate_final_yaw(177)
        for i in range(1, 41):
            self.motion_tick((.002 * i, -.001 * i, 1 + .003 * i), 177 + .15 * i)
        self.assertLess(self.leader.yaw_rad, 0)
        for i in range(1, 41):
            self.motion_tick((.08, -.04, 1.12 - .003 * i), 183 - .15 * i, error=-8)
        self.assertGreater(self.leader.yaw_rad, 0)
        self.assertLess(self.trial.offset_deg, 2)

    def test_active_world_command_wrap_and_reverse_correction(self):
        self.activate_final_yaw(88)
        for i in range(1, 21):
            self.motion_tick((0, 0, 1), 88 + .15 * i)
        self.assertLess(self.records[-1][2], 0)
        for i in range(1, 41):
            self.motion_tick((0, 0, 1), 91 - .15 * i, error=-8)
        self.assertGreater(self.records[-1][2], 0)
        self.assertLess(self.trial.offset_deg, 0)

    def test_active_px4_command_wrap(self):
        self.activate_final_yaw(125)
        self.assertLess(self.records[-1][3], 0)
        for i in range(1, 21):
            self.motion_tick((0, 0, 1), 125 + .15 * i)
        self.assertGreater(self.records[-1][3], 0)

    def test_active_fast_rotation_slews_then_catches_up(self):
        self.activate_final_yaw(85)
        for i in range(1, 11):
            self.motion_tick((0, 0, 1), 85 + 1.5 * i, expect_lag=True)
        self.assertFalse(self.nav.within)
        self.assertGreater(math.dist(self.nav.target.as_tuple(), self.nav.reference.as_tuple()), .35)
        self.assertAlmostEqual(math.degrees(yaw_error(self.nav.target_yaw, self.nav.reference_yaw)), 6)
        for _ in range(30):
            self.motion_tick((0, 0, 1), 100, expect_lag=True)
        self.motion_tick((0, 0, 1), 100)
        self.assertTrue(self.nav.within)


class FinalSSEFixture(RelativeVisionFixture):
    """In-memory SSE bytes through the real latest-only cache and navigator."""
    four_stages = True
    ms = 1_000_000

    def setUp(self):
        super().setUp()
        self.enter()
        for stage in ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND"):
            self.reach(stage, valid=False)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.feed = LatestVisionTarget()
        self.origin = 10**13
        self.feed.begin_connection(clock=CaptureClock(self.origin, 0, 0, 0))
        self.frame = 0

    def emit(self, delay_ns, **changes):
        self.frame += 1
        # Deliberately unrelated board and local clock origins.
        fields = dict(frame_id=self.frame, stamp_ns=self.origin + self.now + delay_ns,
                      tag_id=0, valid=True, tag_xyz_mm=[0, 0, 200], arm_yaw_deg=0,
                      aircraft_yaw_deg=8, yaw_error_deg=8, yaw_ok=False)
        fields.update(changes)
        lines = [b"event: target\n", b"data: " + json.dumps(fields).encode() + b"\n", b"\n"]
        payload, = iter_target_payloads(lines)
        self.feed.accept(payload, receipt_ns=self.now + delay_ns)

    def consume(self):
        self.now += DT
        obs = self.feed.observation(now_ns=self.now)
        _, xyz, yaw, _ = self.records[-1]
        self.follower = replace(self.follower, position_m=xyz, yaw_rad=yaw)
        self.assertTrue(self.nav.update(self.leader, self.follower, self.feedback(True),
                                       now_ns=self.now, follower_sample_ns=self.now,
                                       vision_observation=obs))
        return obs

    def stream(self, n, **changes):
        for _ in range(n):
            self.emit(DT, **changes)
            self.consume()


class CombinedSSETests(FinalSSEFixture):
    def setUp(self):
        super().setUp()
        self.xyz = PositionAlignment(
            dict(camera_rpy_deg=(0,0,0), target_mm=(0,0,180), gain_per_s=1.2,
                 filter_tau_s=.15, deadband_mm=1., max_rate_mm_s=30.,
                 max_offset_mm=100., tolerance_mm=3., dwell_s=.5), (True,)*3)
        self.trial.position = self.xyz
        for _ in range(3):
            self.emit(DT)
            self.consume()
        self.assertLess(self.xyz.offset_mm[0], 0.)
        self.assertGreater(self.trial.offset_deg, 0.)
        self.frozen = self.xyz.offset_mm, self.trial.offset_deg

    def check_recovery(self):
        self.assertTrue(self.trial.takeover_required)
        hold = self.nav.target
        self.emit(DT, tag_xyz_mm=[0,0,160], yaw_error_deg=-8)
        self.consume()
        self.assertEqual(self.nav.target, hold)
        self.assertEqual(self.xyz.status, "FROZEN")
        self.assertEqual((self.xyz.offset_mm, self.trial.offset_deg), self.frozen)

    def test_combined_caches_once_through_200ms_then_latches(self):
        for age in (50, 100, 150, 200):
            self.assertEqual(self.consume().age_ms, age)
            self.assertFalse(self.trial.takeover_required)
            self.assertEqual((self.xyz.offset_mm, self.trial.offset_deg), self.frozen)
        self.now += 1
        self.trial.check_takeover(tracking_error_m=0, now_ns=self.now,
                                  observation=self.feed.observation(now_ns=self.now))
        self.assertTrue(self.trial.takeover_required)
        self.assertEqual(self.trial.takeover_detail, "STALE_TARGET")
        self.consume()
        self.check_recovery()

    def test_combined_wrong_tag_between_ticks_latches(self):
        self.emit(10*self.ms, tag_id=1)
        self.emit(20*self.ms)
        self.consume()
        self.assertEqual(self.trial.takeover_detail, "TAG_CHANGED")
        self.check_recovery()

    def test_combined_offset_rotates_with_leader_not_visual_yaw(self):
        nominal = Vector3(1,2,3)
        for heading in (90, 179, -179, -90):
            a = math.radians(heading)
            target = self.trial.target_position(a, nominal)
            forward = self.xyz.offset_mm[0]/1000
            self.assertAlmostEqual(target.x, 1+math.cos(a)*forward)
            self.assertAlmostEqual(target.y, 2+math.sin(a)*forward)
            self.assertEqual(target.z, 3)


class YawSaturationTests(FinalSSEFixture):
    def before_trip(self, error=8):
        for _ in range(200):
            self.emit(DT, yaw_error_deg=error)
            self.consume()
            if self.trial.preview.limit:
                break
        self.assertEqual(self.trial.offset_deg, math.copysign(15, error))
        self.assertEqual(self.trial.preview.limit.samples, 1)
        for _ in range(19):
            self.emit(DT, yaw_error_deg=error)
            self.consume()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.preview.limit.elapsed_ns, 950_000_000)

    def test_exact_tick_holds_measured_pose_and_retains_trigger_until_timeout(self):
        self.before_trip(-8)
        self.emit(DT, yaw_error_deg=-10)
        self.now += DT
        pose = replace(self.follower, position_m=Vector3(2.02, .03, 1.418),
                       yaw_rad=math.radians(74.7))
        self.leader = replace(self.leader, position_m=Vector3(.3, 0, 1.1), yaw_rad=math.radians(4))
        before = len(self.records)
        self.assertTrue(self.nav.update(self.leader, pose, self.feedback(True), now_ns=self.now,
            follower_sample_ns=self.now, vision_observation=self.feed.observation(now_ns=self.now)))
        self.assertEqual(len(self.records), before+1)
        self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
        self.assertEqual(self.trial.reason, "YAW_SATURATION_TAKEOVER")
        self.assertEqual(self.trial.takeover_detail, self.trial.reason)
        self.assertEqual(self.nav.takeover_pose, pose)
        self.assertEqual((self.nav.target, self.nav.reference), (pose.position_m, pose.position_m))
        self.assertEqual((self.nav.target_yaw, self.nav.reference_yaw), (pose.yaw_rad, pose.yaw_rad))
        self.assertAlmostEqual(math.degrees(self.records[-1][3]), 37-74.7)
        self.assertLess(math.dist(self.records[-1][1].as_tuple(), pose.position_m.as_tuple()), 1e-12)
        self.assertEqual(self.nav.streamer.get_statistics()["max_gap_ms"], 50.)
        saved = self.trial.preview.limit
        self.assertTrue(saved.tripped)
        self.assertEqual((saved.samples, saved.raw_error_deg), (21, -10))
        self.assertIsNone(self.trial.preview.filtered_error_deg)
        self.assertEqual(self.nav.takeover_remaining_s, 10.)
        self.leader = replace(self.leader, position_m=Vector3(1, 1, 1), yaw_rad=math.radians(90))
        for _ in range(199):
            self.assertTrue(self.tick(error=0, next_requested=True))
            self.assertEqual(self.nav.takeover_pose, pose)
            self.assertEqual(self.trial.preview.limit, saved)
            self.assertEqual(self.trial.offset_deg, -15)
            self.assertEqual(self.records[-1][1:], self.records[before][1:])
        self.assertEqual(self.nav.takeover_remaining_s, .05)
        self.assertFalse(self.tick(error=0))
        self.assertEqual(self.nav.reason, "VISUAL_TAKEOVER_TIMEOUT")
        self.assertEqual(len(self.records), before+200)

    def test_due_fault_precedes_simultaneous_edit_and_next(self):
        self.before_trip()
        def panel():
            status = RelativeStatus.capture(self.nav, self.follower)
            return panel_lines(status, leader_id="body_5", follower_id="body_4",
                               follower_xyz=self.follower.position_m.as_tuple(), ready=None, armed=None)
        self.assertIn("Yaw limit | No progress 0.95/1.00 s | 20 frames", panel())
        edit = WaypointEdit("insert_next", RelativeWaypoint(2, 0, .5, 90), "DESCEND", 0)
        self.assertTrue(self.tick(edit=edit, next_requested=True, receipt=self.now+DT))
        self.assertEqual(self.nav.last_waypoint_edit_result.reason, "VISUAL_TAKEOVER_REQUIRED")
        self.assertEqual(self.nav.waypoint_revision, 0)
        self.assertEqual(self.trial.reason, "YAW_SATURATION_TAKEOVER")
        self.assertIn("Vision: TAKEOVER_HOLD YAW_SATURATION_TAKEOVER", panel())
        self.assertEqual(panel()[3], "RC: switch follower to Position now")
        self.assertEqual(self.nav.sequence.active_stage, "DESCEND")
        count = len(self.records)
        self.assertFalse(self.tick(offboard=False))
        self.assertEqual(self.nav.reason, "MODE_EXIT")
        self.assertEqual(len(self.records), count)

    def test_reversal_at_edit_allows_pause_without_extra_step_and_clears_evidence(self):
        self.before_trip()
        edit = WaypointEdit("insert_next", RelativeWaypoint(2, 0, .5, 90), "DESCEND", 0)
        self.assertTrue(self.tick(edit=edit, error=-50, receipt=self.now+DT))
        self.assertTrue(self.nav.last_waypoint_edit_result.accepted)
        self.assertEqual(self.trial.phase, "WAIT_NEXT_WAYPOINT")
        self.assertEqual(self.trial.offset_deg, 15)
        self.assertIsNone(self.trial.preview.limit)
        self.reach("P1")
        self.tick()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertIsNone(self.trial.preview.limit)
        self.assertEqual(self.trial.offset_deg, 0)

    def test_duplicate_does_not_trip_and_invalid_observation_has_priority(self):
        self.before_trip()
        self.consume()
        self.assertFalse(self.trial.takeover_required)
        self.assertEqual(self.trial.preview.limit.samples, 20)
        self.emit(DT, tag_id=7)
        self.consume()
        self.assertEqual(self.trial.reason, "VISION_LOST_TAKEOVER")
        self.assertEqual(self.trial.takeover_detail, "WRONG_TAG")
        self.assertIsNone(self.trial.preview.limit)

    def test_four_stage_sse_and_workbench_agree_through_saturation(self):
        from tests.synthetic_navigation import resolve_target
        from tests.synthetic_profile import vision_for_pair
        from tests.synthetic_profile import default_profile
        from tests.synthetic_vision import SyntheticVision

        config = vision_for_pair(default_profile())
        config.update(enabled=True, error_deg=30, parameters=asdict(PARAMS))
        point = dict(name="DESCEND", x=2, y=0, z=.5, yaw=90)
        web = SyntheticVision(config, 0)
        web.reset_for_next(point)
        for _ in range(201):
            # At the measured heading the board error exceeds available authority.
            raw = 30 - (math.degrees(self.records[-1][2]) - 90)
            self.emit(DT, aircraft_yaw_deg=raw, yaw_error_deg=raw)
            self.consume()
            nominal = resolve_target(self.leader, self.follower, point)
            web.step(leader=self.leader, child=self.follower, nominal=nominal, within=True,
                     tracking_error_m=0, now_ns=self.now, qualified_ns=self.trial.arrived_ns, visible=True)
            self.assertEqual((web.phase, web.reason), (self.trial.phase, self.trial.reason))
            self.assertAlmostEqual(web.offset_deg, self.trial.offset_deg)
            window = self.trial.preview.limit
            self.assertEqual(web.preview.limit is None, window is None)
            if window:
                self.assertEqual(web.preview.limit.elapsed_ns, window.elapsed_ns)
                self.assertEqual(web.preview.limit.samples, window.samples)
                self.assertAlmostEqual(web.preview.limit.raw_error_deg, window.raw_error_deg)
            if self.trial.takeover_required:
                break
        self.assertEqual(web.reason, "YAW_SATURATION_TAKEOVER")
        self.assertAlmostEqual(web.preview.limit.raw_error_deg, 15.)
        self.assertEqual(web.preview.limit.elapsed_ns, 1_000_000_000)


class YawDirectionParityTests(unittest.TestCase):
    def test_independent_board_signal_matches_web_and_actual_slew_through_wrap(self):
        from tests.synthetic_navigation import resolve_target
        from tests.synthetic_profile import vision_for_pair
        from tests.synthetic_profile import default_profile
        from tests.synthetic_vision import SyntheticVision

        for control in (-1, 1):
            with self.subTest(control=control):
                flight = FinalSSEFixture()
                flight.visual_params = replace(PARAMS, sign=control)
                flight.setUp()
                point = dict(name="DESCEND", x=2, y=0, z=.5, yaw=90)
                config = vision_for_pair(default_profile())
                config.update(enabled=True, sensor_sign=-1, error_deg=8,
                              parameters=asdict(flight.visual_params))
                web = SyntheticVision(config, 0)
                web.reset_for_next(point)
                saw_lag = False
                # Turn at 25 deg/s, past both the child's and mother's wrap.
                # The real navigator slews the reference at 20 deg/s.
                for i in range(154):
                    heading = max(i-3, 0) * 1.25
                    flight.leader = replace(flight.leader, yaw_rad=wrap_angle(math.radians(heading)))
                    measured = math.degrees(flight.records[-1][2])
                    # Independent board model. No WebUI observation, preview
                    # formula or controller sign is used to generate its input.
                    raw = 8 - ((measured-heading-90+180) % 360-180)
                    flight.emit(DT, aircraft_yaw_deg=raw, yaw_error_deg=raw)
                    flight.consume()
                    nominal = resolve_target(flight.leader, flight.follower, point)
                    web.step(leader=flight.leader, child=flight.follower, nominal=nominal,
                             within=flight.nav.within, tracking_error_m=0, now_ns=flight.now,
                             qualified_ns=flight.trial.arrived_ns, visible=True)
                    self.assertEqual((flight.trial.phase, web.phase), ("VISUAL_YAW", "VISUAL_YAW"))
                    self.assertAlmostEqual(web.error_deg, raw)
                    self.assertAlmostEqual(web.preview.signed_error_deg, control*raw)
                    self.assertAlmostEqual(flight.trial.preview.signed_error_deg, control*raw)
                    self.assertAlmostEqual(web.preview.filtered_error_deg, flight.trial.preview.filtered_error_deg)
                    self.assertAlmostEqual(web.offset_deg, flight.trial.offset_deg)
                    if i < 2:
                        self.assertAlmostEqual(web.offset_deg, -control*i*.1)
                    corrected = web.corrected(flight.leader, nominal)
                    self.assertAlmostEqual(yaw_error(corrected.yaw_rad, flight.nav.target_yaw), 0.)
                    self.assertAlmostEqual(math.degrees(corrected.yaw_rad),
                        (heading+90+web.offset_deg+180) % 360-180)
                    self.assertEqual(corrected.position_m, nominal.position_m)
                    # Verify the mock sender's actual PX4 value against the
                    # rate-limited WORLD reference and a 37° local X offset.
                    ref = math.degrees(flight.nav.reference_yaw)
                    self.assertAlmostEqual(math.degrees(flight.records[-1][3]), (37-ref+180) % 360-180)
                    self.assertLessEqual(abs((ref-measured+180) % 360-180), 1.00000001)
                    saw_lag |= abs(yaw_error(corrected.yaw_rad, flight.nav.reference_yaw)) > math.radians(1)
                self.assertTrue(saw_lag)


class WaitingSSETests(FinalSSEFixture):
    def test_original_stream_faults_between_ticks_latch_even_after_recovery(self):
        for fault in ("INVALID_TARGET", "TAG_CHANGED", "DUPLICATE", "REORDERED",
                      "RECONNECTED", "STALE_BACKLOG"):
            with self.subTest(fault=fault):
                self.setUp()
                self.feed.begin_connection()
                for _ in range(3):
                    self.emit(DT)
                    self.consume()
                self.assertEqual(self.trial.phase, "VISUAL_YAW")
                last = self.origin+self.now
                if fault == "INVALID_TARGET":
                    self.emit(self.ms, valid=False)
                elif fault == "TAG_CHANGED":
                    self.emit(self.ms, tag_id=5)
                elif fault in ("DUPLICATE", "REORDERED"):
                    self.emit(self.ms, stamp_ns=last-int(fault=="REORDERED"))
                elif fault == "RECONNECTED":
                    self.feed.end_connection()
                    self.feed.begin_connection()
                else:
                    for i in range(1, 5):
                        self.emit(DT, stamp_ns=last+i*self.ms)
                        self.consume()
                    self.assertEqual(self.trial.phase, "VISUAL_YAW")
                    self.emit(10*self.ms, stamp_ns=last+5*self.ms)
                frozen = self.trial.offset_deg
                self.emit(20*self.ms)
                recovered = self.consume()
                self.assertIsNotNone(recovered.sample)
                expected = "NON_MONOTONIC_SOURCE_STAMP" if fault in ("DUPLICATE", "REORDERED") else fault
                self.assertEqual(self.trial.takeover_detail, expected)
                self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
                hold = self.records[-1][1:]
                self.emit(DT, yaw_error_deg=-10)
                self.consume()
                self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
                self.assertEqual(self.trial.offset_deg, frozen)
                self.assertEqual(self.records[-1][1:], hold)

    def test_fresh_tag_first_seen_at_sixty_seconds_cannot_override_deadline(self):
        start = self.trial.arrived_ns
        for _ in range(1199):
            self.consume()
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.emit(DT)
        self.assertIsNotNone(self.consume().sample)
        self.assertEqual(self.trial.hold_ns, start+60_000_000_000)
        self.assertIsNone(self.trial.active_ns)
        self.assertEqual(self.trial.reason, "VISION_WAIT_TIMEOUT_TAKEOVER")

    def test_constant_300ms_late_including_first_frame_cannot_start_descent_yaw(self):
        start = self.trial.arrived_ns
        for _ in range(VISION_WAIT_NS // DT):
            receipt = self.now+DT-self.ms
            self.emit(DT-self.ms, stamp_ns=self.origin+receipt-300*self.ms)
            obs = self.consume()
            self.assertEqual((obs.age_ms, obs.rx_age_ms), (301, 1))
            self.assertIsNone(self.trial.active_ns)
            self.assertEqual(self.trial.offset_deg, 0)
            if self.now < start+VISION_WAIT_NS:
                self.assertEqual(self.trial.reason, "STALE_CAPTURE")
        self.assertEqual(self.trial.hold_ns, start+VISION_WAIT_NS)
        self.assertEqual(self.trial.reason, "VISION_WAIT_TIMEOUT_TAKEOVER")

    def test_original_stream_activates_only_on_new_post_arrival_sample(self):
        self.feed.end_connection()
        self.feed.begin_connection()
        self.emit(-1)
        self.assertEqual(self.consume().timing_mode, "RECEIPT")
        self.assertEqual(self.trial.reason, "RECEIPT_BEFORE_GATE")
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.emit(DT, tag_id=7)
        self.consume()
        self.assertEqual(self.trial.reason, "WRONG_TAG")
        self.emit(DT)
        self.consume()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.reason, "PRIMED_NO_INTEGRATION")
        self.assertEqual(self.trial.offset_deg, 0)
        self.emit(DT)
        self.consume()
        self.assertAlmostEqual(self.trial.offset_deg, .1)
        frozen = self.trial.offset_deg
        for i in range(1, 5):
            self.assertEqual(self.consume().rx_age_ms, i*50)
            self.assertEqual(self.trial.phase, "VISUAL_YAW")
            self.assertEqual(self.trial.offset_deg, frozen)
        self.assertEqual(self.consume().reason, "STALE_TARGET")
        self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
        self.assertEqual(self.trial.takeover_detail, "STALE_TARGET")
        self.emit(DT)
        self.consume()
        self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
        self.assertEqual(self.trial.offset_deg, frozen)

    def test_recent_frame_captured_before_arrival_but_received_after_is_rejected(self):
        arrived = self.trial.arrived_ns
        self.emit(DT, stamp_ns=self.origin+arrived-1)
        obs = self.consume()
        self.assertEqual(obs.reason, "")
        self.assertEqual(obs.rx_age_ms, 0)
        self.assertEqual(self.trial.reason, "CAPTURE_BEFORE_GATE")
        self.assertIsNone(self.trial.active_ns)
        self.emit(DT, stamp_ns=self.origin+arrived)
        self.consume()
        self.assertEqual(self.trial.reason, "PRIMED_NO_INTEGRATION")
        self.assertEqual(self.trial.offset_deg, 0)
        self.emit(DT)
        self.consume()
        self.assertAlmostEqual(self.trial.offset_deg, .1)

    def test_82mm_requalification_rejects_old_image_without_resetting_timeout(self):
        arrived = self.trial.arrived_ns
        self.follower = replace(self.follower, position_m=Vector3(2, 0, 1.418))
        self.tick(valid=False, follow=False)
        for _ in range(21):
            self.tick(valid=False)
        gate = self.nav.final_arrival.qualified_ns
        self.assertEqual(gate, self.now)
        self.assertGreater(gate, arrived)
        self.emit(DT, stamp_ns=self.origin+gate-1)
        self.consume()
        self.assertEqual(self.trial.arrived_ns, arrived)
        self.assertEqual(self.trial.reason, "CAPTURE_BEFORE_GATE")
        self.assertIsNone(self.trial.active_ns)
        self.emit(DT, stamp_ns=self.origin+gate)
        self.consume()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.offset_deg, 0)


class WebStreamRecoveryTests(FinalSSEFixture):
    """The web policy is opt-in. The independent console tests below keep their latch."""
    def setUp(self):
        super().setUp()
        self.trial.recover_stream_loss = True
        self.trial.duration_ns = None
        self.stream(3)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")

    def consume(self):
        waiting = self.trial.recovery is not None
        previous = self.trial.offset_deg
        observation = super().consume()
        if waiting or self.trial.recovery is not None:
            # Includes both the first invalid poll and the release frame.
            self.assertEqual(self.trial.offset_deg, previous)
        return observation

    def check_wait(self, reason):
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_RECOVERY")
        self.assertEqual(self.trial.recovery.cause, reason)
        self.assertFalse(self.trial.takeover_required)
        self.assertIsNone(self.nav.takeover_remaining_s)
        self.assertIsNone(self.trial.hold_ns)
        self.assertIsNone(self.nav.takeover_pose)
        self.assertGreater(self.trial.offset_deg, 0)
        self.assertEqual(self.nav.target, self.leader.to_world(Vector3(2, 0, .5)))
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw, self.leader.yaw_rad+math.pi/2),
                               math.radians(self.trial.offset_deg))
        self.assertIsNone(self.nav.final_arrival.qualified_ns)
        self.assertFalse(self.nav.capture_ready)

    def test_cached_frames_reconnect_and_repeated_losses_need_new_evidence_each_time(self):
        for _ in range(4):
            self.consume()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")  # exactly 200 ms
        self.consume()
        self.check_wait("STALE_TARGET")
        goal = self.nav.target
        frozen = self.trial.offset_deg
        self.feed.end_connection()
        for _ in range(230):
            self.consume()
        self.assertIsNone(self.nav.takeover_pose)
        self.assertIsNotNone(self.nav.final_arrival.qualified_ns)
        self.feed.begin_connection()
        self.stream(5)
        self.assertEqual(self.trial.recovery.frames, 5)
        for _ in range(3):
            self.consume()
        self.assertEqual(self.trial.recovery.frames, 5)
        self.assertEqual(self.trial.recovery.stable_ns, 4*DT)
        # A connection boundary and invalid event hidden between send ticks
        # must each break the evidence window, even if the latest frame is good.
        self.feed.end_connection()
        self.feed.begin_connection()
        self.stream(7)
        self.assertEqual(self.trial.recovery.frames, 7)
        self.emit(DT//2, valid=False)
        self.stream(1)
        self.assertEqual(self.trial.recovery.frames, 1)
        self.stream(4)
        self.stream(1, tag_id=7)
        self.assertEqual(self.trial.recovery.frames, 0)
        self.stream(6)
        self.stream(1, frame_id=self.frame)
        self.assertEqual(self.trial.recovery.frames, 0)
        self.stream(10)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_RECOVERY")
        self.stream(1)
        self.assertEqual(self.trial.reason, "VISION_RESUMED")
        self.assertEqual(self.nav.reference, goal)
        self.assertEqual(self.trial.offset_deg, frozen)
        self.assertIsNone(self.nav.takeover_pose)
        self.feed.end_connection()
        self.consume()
        self.check_wait("DISCONNECTED")
        self.feed.begin_connection()
        self.stream(30)
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_RECOVERY")
        self.stream(3)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")

    def test_gap_and_stale_capture_hidden_between_ticks_are_recoverable(self):
        previous = self.now
        self.emit(DT, stamp_ns=self.origin+previous+self.ms)
        for _ in range(4):
            self.consume()
        self.emit(10*self.ms, stamp_ns=self.origin+previous+2*self.ms)
        self.emit(20*self.ms)
        self.consume()
        self.check_wait("STALE_CAPTURE")
        self.stream(35)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        for _ in range(4):
            self.consume()
        self.stream(1)
        self.check_wait("RECEIPT_GAP")
        self.stream(35)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")

    def test_disconnected_tracks_turning_leader_through_wrap_and_moving_resume(self):
        frozen = self.trial.offset_deg
        self.feed.end_connection()
        self.consume()
        self.check_wait("DISCONNECTED")
        # Both headings cross the +/-180 seam. The rotating 2 m arm, translation
        # and vertical component together stay below the trajectory speed cap.
        for n in range(1, 611):
            a = math.radians(.3*n)
            x, y, z = .00075*n, -.0003*n, 1+.05*math.sin(n*.02)
            self.leader = replace(self.leader, position_m=Vector3(x,y,z), yaw_rad=wrap_angle(a))
            if n == 600:
                self.feed.begin_connection()
            if n >= 600:
                self.emit(DT)
            previous = self.records[-1]
            self.consume()
            stamp, position, yaw, _ = self.records[-1]
            self.assertEqual(stamp-previous[0],DT)
            self.assertIsNone(self.nav.takeover_pose)
            self.assertLess(math.dist(position.as_tuple(),(x+2*math.cos(a),y+2*math.sin(a),z+.5)),1e-10)
            self.assertAlmostEqual(yaw_error(yaw,a+math.pi/2),math.radians(frozen))
            self.assertAlmostEqual(math.degrees(yaw_error(yaw,previous[2])),.3)
            self.assertEqual(self.trial.offset_deg,frozen)
            if n < 610:
                self.assertEqual(self.trial.phase,"WAIT_VISUAL_RECOVERY")
        self.assertEqual(self.trial.reason, "VISION_RESUMED")
        self.stream(1)
        self.assertGreater(self.trial.offset_deg,frozen)
        self.assertLessEqual(self.trial.offset_deg-frozen,PARAMS.max_rate_deg_s*DT/1e9+1e-12)

    def test_loss_between_ticks_preserves_last_reference_and_timing(self):
        self.stream(20)
        prior = self.nav.reference, self.nav.reference_yaw
        self.assertGreater(self.trial.offset_deg, 2)
        count = len(self.records)
        self.emit(10*self.ms, valid=False)
        t = self.now+10*self.ms
        measured = replace(self.follower, position_m=Vector3(2.07,0,1.5), yaw_rad=math.radians(85))
        self.assertFalse(self.nav.update(self.leader, measured, self.feedback(True),
                         now_ns=t, follower_sample_ns=t, vision_observation=self.feed.observation(now_ns=t)))
        self.check_wait("INVALID_TARGET")
        self.assertEqual(len(self.records),count)
        self.assertEqual((self.nav.reference,self.nav.reference_yaw),prior)
        self.leader = replace(self.leader,position_m=Vector3(.5,0,1))
        self.stream(1)
        self.assertEqual(len(self.records),count+1)
        self.assertAlmostEqual(self.nav.target.x,2.5)
        self.assertAlmostEqual(self.nav.reference.x,2.015)
        self.assertAlmostEqual(yaw_error(self.nav.reference_yaw,prior[1]),0)
        # A subsequent explicit abort latches the latest measurement, never
        # the pose at the earlier image loss or the moving waypoint.
        self.trial.request_takeover(self.now)
        self.consume()
        self.assertEqual(self.nav.takeover_pose,self.follower)
        self.assertNotEqual(self.nav.takeover_pose,measured)
        self.assertEqual(self.trial.phase,"TAKEOVER_HOLD")
        self.leader = replace(self.leader,position_m=Vector3(.8,.2,1.2))
        self.stream(5)
        self.assertEqual(self.nav.reference,self.nav.takeover_pose.position_m)

    def test_original_protocol_backlog_blocks_recovery_until_source_catches_up(self):
        self.feed.end_connection()
        self.feed.begin_connection()
        self.stream(1)
        self.check_wait("RECONNECTED")
        self.stream(35)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        prior = self.origin+self.now
        for i in range(1,6):
            self.stream(1, stamp_ns=prior+i*self.ms)
        self.check_wait("STALE_BACKLOG")
        for i in range(6,44):
            self.stream(1, stamp_ns=prior+i*self.ms)
        self.assertEqual(self.trial.recovery.frames, 0)
        self.assertEqual(self.trial.recovery.issue, "STALE_BACKLOG")
        self.stream(11)
        self.assertEqual(self.trial.reason, "VISION_RESUMED")

    def test_wrong_heading_stale_pair_and_82mm_bias_block_recovery(self):
        self.stream(1, valid=False)
        self.check_wait("INVALID_TARGET")
        nominal = replace(self.follower, position_m=self.nav.target, yaw_rad=self.nav.target_yaw)
        leader = self.leader
        self.leader = replace(leader, yaw_rad=math.radians(8),
                              position_m=Vector3(2-2*math.cos(math.radians(8)), -2*math.sin(math.radians(8)), 1))
        # The reference follows the new yaw but the measurement has not turned.
        self.follower = nominal
        for _ in range(40):
            self.assertTrue(self.tick(follow=False))
        self.assertAlmostEqual(math.degrees(self.nav.reference_yaw), 98+self.trial.offset_deg)
        self.assertEqual(self.nav.final_arrival.reason, "OUTSIDE_TOLERANCE")
        self.leader = leader
        self.stream(32)
        self.assertGreater(self.trial.recovery.frames, 0)
        old = self.now
        for _ in range(16):
            self.assertTrue(self.tick(leader_ns=old))
        self.assertEqual(self.nav.final_arrival.reason, "SAMPLE_STALE")
        self.assertEqual(self.trial.recovery.frames, 0)
        self.follower = replace(nominal, position_m=replace(nominal.position_m, z=nominal.position_m.z-.082))
        for _ in range(36):
            self.assertTrue(self.tick(follow=False))
        self.assertEqual(self.nav.final_arrival.reason, "OUTSIDE_TOLERANCE")
        self.assertEqual(self.nav.reference, nominal.position_m)
        self.assertEqual(self.nav.reference_yaw, nominal.yaw_rad)
        self.follower = replace(nominal, position_m=replace(nominal.position_m, z=nominal.position_m.z-.201))
        self.assertTrue(self.tick(follow=False))
        self.assertTrue(self.trial.takeover_required)
        self.assertEqual(self.nav.takeover_pose, self.follower)
        self.assertEqual(self.trial.reason, "POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.stream(40)
        self.assertTrue(self.trial.takeover_required)

    def test_mode_exit_wins_at_release_tick(self):
        self.stream(1, valid=False)
        for _ in range(40):
            self.stream(1)
            if self.trial.recovery.stable_ns == 9*DT:
                break
        self.assertEqual(self.trial.recovery.stable_ns, 9*DT)
        count = len(self.records)
        self.assertFalse(self.tick(offboard=False))
        self.assertEqual(self.nav.reason, "MODE_EXIT")
        self.assertEqual(len(self.records), count)
        self.assertTrue(self.nav.terminated)


class WebCombinedRecoveryTests(FinalSSEFixture):
    """All three body offsets and yaw must survive the same interruption."""

    def enable_combined(self, *, limit_mm=100.):
        self.trial.recover_stream_loss = True
        self.trial.duration_ns = None
        self.xyz = PositionAlignment(
            dict(camera_rpy_deg=(0,0,0), target_mm=(0,0,200), gain_per_s=1.2,
                 filter_tau_s=.15, deadband_mm=1., max_rate_mm_s=30.,
                 max_offset_mm=limit_mm, max_error_mm=100., tolerance_mm=3., dwell_s=.5),
            (True,)*3)
        self.trial.position = self.xyz

    def test_nominal_pose_cannot_requalify_a_displaced_goal_and_repeated_losses_keep_offsets(self):
        self.enable_combined()
        self.stream(61, tag_xyz_mm=[30,20,240])
        offsets, yaw = self.xyz.offset_mm, self.trial.offset_deg
        self.assertTrue(all(abs(v)>30 for v in offsets))
        self.assertGreater(yaw,5)
        self.stream(1,valid=False)
        self.assertEqual(self.xyz.status,"FROZEN")
        # Measured at the original waypoint, inside the tracking protection
        # but outside the corrected waypoint's position and yaw tolerances.
        self.follower = replace(self.follower, position_m=Vector3(2,0,1.5), yaw_rad=math.pi/2)
        for _ in range(42):
            self.assertTrue(self.tick(follow=False, error=0))
        self.assertEqual(self.nav.final_arrival.reason,"OUTSIDE_TOLERANCE")
        self.assertEqual(self.trial.recovery.frames,0)
        # Return to the corrected goal. Repeat with a stale cache and a
        # disconnected stream, then let a fresh opposite error unwind it.
        for cause in ("INVALID_TARGET","STALE_TARGET","DISCONNECTED"):
            if cause == "STALE_TARGET":
                for _ in range(5):
                    self.consume()
            elif cause == "DISCONNECTED":
                self.feed.end_connection()
                self.consume()
                self.feed.begin_connection()
            self.assertEqual(self.trial.recovery.cause,cause)
            self.assertIsNone(self.xyz.filtered_mm)
            self.assertIsNone(self.trial.preview.filtered_error_deg)
            for _ in range(45):
                self.stream(1,yaw_error_deg=0,aircraft_yaw_deg=0)
                self.assertEqual((self.xyz.offset_mm,self.trial.offset_deg),(offsets,yaw))
                self.assertEqual(self.nav.target,self.nav.reference)
            self.assertEqual(self.trial.phase,"VISUAL_YAW")
        self.feed.end_connection()
        self.consume()
        self.feed.begin_connection()
        for _ in range(45):
            self.stream(1, tag_xyz_mm=[-30,-20,160], yaw_error_deg=-8, aircraft_yaw_deg=-8)
            self.assertEqual((self.xyz.offset_mm,self.trial.offset_deg),(offsets,yaw))
            if self.trial.recovery is None:
                break
        self.assertEqual(self.trial.reason,"VISION_RESUMED")
        self.stream(1, tag_xyz_mm=[-30,-20,160], yaw_error_deg=-8, aircraft_yaw_deg=-8)
        self.assertAlmostEqual(math.dist(self.xyz.offset_mm,offsets),1.5)
        self.assertLess(math.hypot(*self.xyz.offset_mm),math.hypot(*offsets))
        self.assertAlmostEqual(self.trial.offset_deg,yaw-.1)

    def test_priming_at_existing_xyz_limit_preserves_takeover_protection(self):
        self.enable_combined(limit_mm=2.)
        # A 2 mm residual reaches the configured bound within 3 mm tolerance.
        self.stream(22,tag_xyz_mm=[0,0,202])
        self.assertTrue(self.xyz.saturated)
        self.assertFalse(self.trial.takeover_required)
        self.stream(1,valid=False)
        self.assertEqual(self.xyz.status,"FROZEN")
        self.assertTrue(self.xyz.saturated)
        for _ in range(45):
            self.stream(1,tag_xyz_mm=[0,0,210])
            if self.trial.takeover_required:
                break
            self.assertEqual(self.trial.phase,"WAIT_VISUAL_RECOVERY")
        self.assertEqual(self.trial.reason,"XYZ_SATURATION_TAKEOVER")
        self.assertEqual(self.xyz.offset_mm,(-2.,0.,0.))
        self.assertEqual(self.nav.takeover_pose,self.follower)
        self.stream(40)
        self.assertEqual(self.trial.phase,"TAKEOVER_HOLD")


class ActiveSSETests(FinalSSEFixture):
    def setUp(self):
        super().setUp()
        for _ in range(3):
            self.emit(DT)
            self.consume()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertAlmostEqual(self.trial.offset_deg, .2)

    def assert_latched(self, frozen):
        # Even fresh observations with reversed error cannot restart the loop.
        hold = self.follower
        for i in range(21):
            if i:
                self.emit(DT, aircraft_yaw_deg=-8, yaw_error_deg=-8)
                self.consume()
            self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
            self.assertEqual(self.trial.reason, "VISION_LOST_TAKEOVER")
            self.assertEqual(self.trial.offset_deg, frozen)
            self.assertAlmostEqual(math.degrees(self.records[-1][2]), 90 + frozen)
            self.assertEqual(self.nav.reference, hold.position_m)
            self.assertEqual(self.nav.target, hold.position_m)
            self.assertEqual(self.nav.reference_yaw, hold.yaw_rad)

    def test_delayed_frame_expires_after_receipt_and_latches_before_integration(self):
        previous = self.now
        self.emit(DT, stamp_ns=self.origin+previous+self.ms)
        for _ in range(4):
            self.consume()
        frozen = self.trial.offset_deg
        # 195 ms at receipt + 10 ms in the local cache. Advance source
        # timestamps, and exercise a separate receive-to-use expiry.
        self.emit(40*self.ms, stamp_ns=self.origin+previous+45*self.ms)
        obs = self.consume()
        self.assertEqual((obs.age_ms, obs.rx_age_ms, obs.reason), (205, 10, "STALE_CAPTURE"))
        self.assertEqual(obs.continuity, self.trial.continuity)
        self.assert_latched(frozen)

    def test_old_frame_hidden_by_recovery_before_tick_still_latches(self):
        prior = self.now
        self.emit(DT, stamp_ns=self.origin+prior+self.ms)
        for _ in range(4):
            self.consume()
        frozen = self.trial.offset_deg
        self.emit(10*self.ms, stamp_ns=self.origin+prior+2*self.ms)
        self.emit(20*self.ms)
        obs = self.consume()
        self.assertIsNotNone(obs.sample)
        self.assertEqual(obs.reason, "")
        self.assertEqual(obs.last_break_reason, "STALE_CAPTURE")
        self.assertEqual(self.trial.takeover_detail, "STALE_CAPTURE")
        self.assertNotEqual(obs.continuity, self.trial.continuity)
        self.assert_latched(frozen)

    def test_expired_after_snapshot_takes_priority_over_between_tick_edit(self):
        self.emit(DT, stamp_ns=self.origin+self.now+self.ms)
        for _ in range(4):
            self.consume()
        frozen, count = self.trial.offset_deg, len(self.records)
        t = self.now+self.ms+1
        obs = self.feed.observation(now_ns=self.now)
        self.assertEqual(obs.rejection(self.now, 200), "")
        self.assertEqual(obs.rejection(t, 200), "STALE_CAPTURE")
        request = WaypointEdit("insert_next", RelativeWaypoint(.8,1.2,.85,-30), "DESCEND", 0)
        self.assertFalse(self.nav.update(self.leader, self.follower, self.feedback(True),
                         now_ns=t, follower_sample_ns=t, waypoint_edit=request, vision_observation=obs))
        self.assertEqual(self.trial.hold_ns, t)
        self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
        self.assertEqual(self.trial.reason, "VISION_LOST_TAKEOVER")
        self.assertEqual(self.trial.takeover_detail, "STALE_CAPTURE")
        self.assertEqual(self.trial.offset_deg, frozen)
        self.assertFalse(self.nav.last_waypoint_edit_result.accepted)
        self.assertEqual(self.nav.waypoint_revision, 0)
        self.assertEqual(len(self.records), count)

    def test_100hz_latest_only_once_per_20hz_tick(self):
        initial = self.trial.offset_deg
        for i in range(1, 21):
            for ms in (10, 20, 30, 40):
                self.emit(ms * self.ms, aircraft_yaw_deg=-8, yaw_error_deg=-8)
            self.emit(DT)
            obs = self.consume()
            self.assertEqual(obs.sample.frame_id, self.frame)
            self.assertEqual(self.trial.error_deg, 8)
            self.assertAlmostEqual(self.trial.offset_deg, initial + .1 * i)

    def test_cached_sample_valid_through_200ms_without_reintegration(self):
        frozen = self.trial.offset_deg
        for age in (50, 100, 150, 200):
            obs = self.consume()
            self.assertEqual(obs.age_ms, age)
            self.assertIsNotNone(obs.sample)
            self.assertEqual(self.trial.phase, "VISUAL_YAW")
            self.assertEqual(self.trial.offset_deg, frozen)
        self.assertEqual(self.consume().reason, "STALE_TARGET")
        self.assert_latched(frozen)

    def test_pending_edit_checks_age_at_send_without_reintegrating_a_cached_frame(self):
        for extra_ns in (0, 1):
            with self.subTest(extra_ns=extra_ns):
                self.setUp()
                for _ in range(3):
                    obs = self.consume()
                self.assertEqual(obs.age_ms, 150)
                request = WaypointEdit("insert_next", RelativeWaypoint(1, 0, .5, 90), "DESCEND", 0)
                before, count = self.trial.preview.snapshot(), len(self.records)
                for ms in (5, 10, 20, 30, 40, 49):
                    t = self.now+ms*self.ms
                    self.assertFalse(self.nav.update(self.leader, self.follower, self.feedback(True),
                        now_ns=t, follower_sample_ns=t, vision_observation=obs,
                        waypoint_edit=request if ms == 10 else None))
                    self.assertEqual(self.trial.preview.snapshot(), before)
                    self.assertEqual(self.nav.waypoint_edit_pending, ms >= 10)
                self.assertEqual(len(self.records), count)
                self.now += DT + extra_ns
                self.assertTrue(self.nav.update(self.leader, self.follower, self.feedback(True),
                    now_ns=self.now, follower_sample_ns=self.now, vision_observation=obs))
                self.assertEqual(len(self.records), count+1)
                self.assertEqual(self.trial.offset_deg, before["offset_deg"])
                self.assertFalse(self.nav.waypoint_edit_pending)
                self.assertEqual(self.nav.last_waypoint_edit_result.accepted, extra_ns == 0)
                if extra_ns:
                    self.assertEqual(self.trial.reason, "VISION_LOST_TAKEOVER")
                    self.assertEqual(self.nav.plan, self.plan)
                else:
                    self.assertEqual(self.trial.phase, "WAIT_NEXT_WAYPOINT")
                    self.assertEqual(self.nav.sequence.next_stage, "P1")

    def test_direct_trial_cannot_suspend_a_lost_frame_by_leaving_final_hold(self):
        offset = self.trial.offset_deg
        self.trial.step(final_hold=False, within=False, tracking_error_m=0,
                        observation=None, now_ns=self.now+DT)
        self.assertEqual(self.trial.phase, "TAKEOVER_HOLD")
        self.assertEqual(self.trial.reason, "VISION_LOST_TAKEOVER")
        self.assertEqual(self.trial.offset_deg, offset)

    def test_stale_by_one_nanosecond(self):
        self.emit(DT - 1)
        self.consume()
        frozen = self.trial.offset_deg
        for _ in range(3):
            self.consume()
            self.assertEqual(self.trial.phase, "VISUAL_YAW")
        obs = self.consume()
        self.assertEqual(self.now - obs.receipt_ns, 200 * self.ms + 1)
        self.assertEqual(obs.reason, "STALE_TARGET")
        self.assert_latched(frozen)

    def test_gap_at_limit_accepts_next_sample(self):
        before = self.trial.offset_deg
        for _ in range(3):
            self.consume()
        self.emit(DT, frame_id=self.frame + 20)
        self.consume()
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        # The calculator uses elapsed time since the last distinct sample.
        self.assertAlmostEqual(self.trial.offset_deg - before, .4)

    def test_short_gap_with_frame_skips_uses_elapsed_tick_time(self):
        before = self.trial.offset_deg
        for _ in range(2):
            self.consume()
        self.emit(DT - self.ms, frame_id=self.frame + 15)
        obs = self.consume()
        self.assertEqual(obs.age_ms, 1)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertAlmostEqual(self.trial.offset_deg - before, .3)

    def test_stamp_orders_samples_even_when_frame_id_repeats_or_regresses(self):
        # Characterize the current contract: frame_id is not a deduplication key.
        previous = self.feed.observation(now_ns=self.now)
        for frame_id in (previous.sample.frame_id, previous.sample.frame_id - 1):
            before = self.trial.offset_deg
            self.emit(DT, frame_id=frame_id)
            obs = self.consume()
            self.assertGreater(obs.sample.stamp_ns, previous.sample.stamp_ns)
            self.assertEqual(obs.continuity, previous.continuity)
            self.assertEqual(self.trial.phase, "VISUAL_YAW")
            self.assertAlmostEqual(self.trial.offset_deg - before, .1)
            previous = obs

    def test_gap_over_limit_detected_even_with_fresh_latest_sample(self):
        frozen = self.trial.offset_deg
        for _ in range(4):
            self.consume()
        self.emit(1)
        obs = self.consume()
        self.assertIsNotNone(obs.sample)
        self.assertNotEqual(obs.continuity, self.trial.continuity)
        self.assert_latched(frozen)

    def test_temporary_loss_and_recovery_between_ticks(self):
        frozen = self.trial.offset_deg
        self.emit(10 * self.ms, valid=False)
        self.emit(20 * self.ms)
        obs = self.consume()
        self.assertEqual(obs.sample.tag_id, 0)
        self.assertNotEqual(obs.continuity, self.trial.continuity)
        self.assert_latched(frozen)

    def test_wrong_tag_visible_at_tick(self):
        frozen = self.trial.offset_deg
        self.emit(DT, tag_id=1)
        self.assertEqual(self.consume().sample.tag_id, 1)
        self.assert_latched(frozen)

    def test_wrong_tag_recovers_between_ticks(self):
        frozen = self.trial.offset_deg
        self.emit(10 * self.ms, tag_id=1)
        self.emit(20 * self.ms)
        self.assertEqual(self.consume().sample.tag_id, 0)
        self.assert_latched(frozen)

    def test_replayed_source_sample_invalidates_continuity(self):
        frozen = self.trial.offset_deg
        last = self.feed.observation(now_ns=self.now).sample
        self.emit(DT, stamp_ns=last.stamp_ns, frame_id=last.frame_id)
        self.assertEqual(self.consume().reason, "NON_MONOTONIC_SOURCE_STAMP")
        self.assert_latched(frozen)

    def test_300ms_old_image_after_newer_frame_matches_workbench_takeover(self):
        frozen = self.trial.offset_deg
        self.emit(DT, stamp_ns=self.origin+self.now+DT-300*self.ms)
        obs = self.consume()
        self.assertEqual((obs.reason, obs.age_ms, obs.rx_age_ms), ("STALE_CAPTURE", 300, 0))
        self.assertIsNone(obs.sample)
        self.assertEqual(self.trial.takeover_detail, "STALE_CAPTURE")
        self.assert_latched(frozen)

    def test_out_of_order_then_new_frame_between_ticks(self):
        frozen = self.trial.offset_deg
        last = self.feed.observation(now_ns=self.now).sample
        self.emit(10 * self.ms, stamp_ns=last.stamp_ns - 1)
        invalid = self.feed.observation(now_ns=self.now + 10 * self.ms)
        self.assertEqual(invalid.reason, "NON_MONOTONIC_SOURCE_STAMP")
        self.emit(20 * self.ms)
        self.assertIsNotNone(self.consume().sample)
        self.assert_latched(frozen)

    def test_disconnect_then_reconnect_after_tick(self):
        frozen = self.trial.offset_deg
        self.feed.end_connection()
        self.assertEqual(self.consume().reason, "DISCONNECTED")
        self.assertTrue(self.trial.takeover_required)
        self.feed.begin_connection(clock=CaptureClock(self.origin, 0, 0, 0))
        self.assert_latched(frozen)

    def test_reconnect_between_ticks_even_with_source_clock_reset(self):
        frozen = self.trial.offset_deg
        self.feed.end_connection()
        restart = self.now + 10 * self.ms
        self.origin = 1 - restart
        self.feed.begin_connection(clock=CaptureClock(1, restart, restart, 0))
        self.emit(10 * self.ms, frame_id=0, stamp_ns=1)
        obs = self.consume()
        self.assertTrue(obs.connected)
        self.assertEqual(obs.sample.stamp_ns, 1)
        self.assert_latched(frozen)


class RelativeVisionTests(RelativeVisionFixture):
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

    def test_loss_freezes_world_pose_on_appended_waypoint_and_mode_exit(self):
        self.final_arrival()
        self.tick()
        self.tick()
        offset=self.trial.offset_deg
        self.tick(valid=False,continuity=2)
        hold=self.follower
        self.assertTrue(self.trial.takeover_required)
        self.assertEqual(self.trial.reason,"VISION_LOST_TAKEOVER")
        self.leader=replace(self.leader,position_m=Vector3(.02,0,1),
                            yaw_rad=math.radians(159))
        self.tick(error=-20,continuity=2)
        self.assertEqual(self.trial.offset_deg,offset)
        self.assertEqual(self.nav.target,hold.position_m)
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw,hold.yaw_rad),0)
        n=len(self.records)
        self.tick(offboard=False)
        self.assertEqual(self.nav.reason,"MODE_EXIT")
        self.assertEqual(len(self.records),n)

    def test_invalid_and_old_tag_wait_then_timeout(self):
        self.final_arrival(valid=False)
        arrived=self.now
        self.tick(receipt=arrived-1)
        self.assertEqual(self.trial.phase,"WAIT_VISUAL_TARGET")
        for _ in range(VISION_WAIT_NS // DT - 1):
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
        self.assertEqual(status.phase, "TAKEOVER_HOLD")
        self.assertEqual(status.destination, self.follower.position_m.as_tuple())
        self.assertEqual(status.hold_yaw_deg, math.degrees(self.follower.yaw_rad))
        self.assertEqual(status.takeover_remaining_s, 10.)
        lines=panel_lines(status,leader_id="body_5",follower_id="body_4",
                          follower_xyz=self.follower.position_m.as_tuple(),ready=None,armed=None)
        self.assertIn("RC: switch follower to Position now",lines)
        self.assertTrue(any("Relative yaw offset:" in line for line in lines))
        self.assertTrue(any("WORLD_FLU hold:" in line for line in lines))
        self.assertTrue(any("Hold left: 10.00 s" in line for line in lines))
        self.tick()
        self.assertEqual(RelativeStatus.capture(self.nav,self.follower).takeover_remaining_s, 9.95)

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


class MultiPointVisionEditTests(RelativeVisionFixture):
    initial_waypoints = (RelativeWaypoint(1, 1, .7, 20), RelativeWaypoint(2, .5, .8, 45))

    def test_replacing_and_appending_points_restarts_vision_at_new_final_point(self):
        self.enter()

        def edit(action, point):
            request = WaypointEdit(action, point, self.nav.sequence.active_stage,
                                   self.nav.waypoint_revision)
            self.tick(edit=request, next_requested=True)
            self.assertTrue(self.nav.last_waypoint_edit_result.accepted)

        for stage in ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND", "P1"):
            self.reach(stage)
        replaced = RelativeWaypoint(1.2, .9, .6, 30)
        inserted = RelativeWaypoint(1.3, .7, .75, 0)
        edit("replace_next", replaced)
        edit("insert_next", inserted)
        self.assertEqual(self.nav.plan.waypoints, (self.initial_waypoints[0], inserted, replaced))
        self.reach("P2")
        self.assertEqual(self.trial.phase, "WAIT_FINAL_ARRIVAL")
        self.reach("P3")
        for _ in range(11):
            self.tick(error=8)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertAlmostEqual(self.trial.offset_deg, 1)
        edit("insert_next", RelativeWaypoint(.8, 1.2, .85, -30))
        self.tick(error=-8)
        self.assertEqual(self.trial.phase, "WAIT_NEXT_WAYPOINT")
        self.assertAlmostEqual(self.trial.offset_deg, 1)
        edit("replace_next", RelativeWaypoint(.9, 1.1, .8, -45))
        self.reach("P4")
        self.assertEqual(self.trial.phase, "WAIT_VISUAL_TARGET")
        self.assertEqual(self.trial.offset_deg, 0)
        self.tick(error=-8)
        self.assertEqual(self.trial.phase, "VISUAL_YAW")
        self.assertEqual(self.trial.offset_deg, 0)
        for _ in range(10):
            self.tick(error=-8)
        self.assertAlmostEqual(self.trial.offset_deg, -1)
        self.assertEqual(self.nav.target, self.leader.to_world(Vector3(.9, 1.1, .8)))
        self.assertAlmostEqual(yaw_error(self.nav.target_yaw, self.leader.yaw_rad + math.radians(-46)), 0)


if __name__=="__main__":
    unittest.main()
