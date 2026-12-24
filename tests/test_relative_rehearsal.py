"""Synthetic rehearsal integration tests. No live navigator or transport."""
import unittest
import math
from dataclasses import replace
from localization.diagnostics import DiagnosticReport, DiagnosticContext, DiagnosticLimits, OfflineLocalizationDiagnostics, RecordedEvidence
from localization.models import LocalizationObservation

from formation.relative_rehearsal import (
    OfflineRehearsal, MockOutcome, MixedReferenceRehearsal,
    EntryCaptureReview, EntryReviewPhase, RelativeSessionRehearsal,
    RelativeStreamRehearsal,
)
from controller.flight_feedback import FlightFeedback
from controller.setpoint_streamer import SetpointStreamer
from state.coordinate_transform import CoordinateTransform
from state.yaw_state import yaw_error
from formation.relative_sequence import STAGES, Stage, ReviewStatus, MixedReviewStatus
from formation.relative_preview import IllustrativePose
from formation.relative_task import RelativeTask, HorizontalOffset, MixedReviewPlan, RelativeWaypoint
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from vehicles.profiles import VehicleProfile, VehicleRegistry
from state.vehicle_state import Vector3


class RehearsalTests(unittest.TestCase):
    def make_rehearsal(self, leader_yaw=0):
        registry = VehicleRegistry(tuple(
            VehicleProfile(f"id-{i}",f"candidate-{i}",i,1,f"192.0.2.{i}",
                           14550,15000+i,True,"sitl") for i in (1,2)
        ),source_system_id=245)
        catalog = LocalizationCatalog(
            (MissionFrame("site","sitl","WORLD_FLU","origin","SITE_RELATIVE"),),
            (LocalizationAssignment("id-1","site"),LocalizationAssignment("id-2","site")))
        task = RelativeTask("id-1","id-2","site",0,3,
                            HorizontalOffset(4,-2),1,HorizontalOffset(5,1))
        leader = IllustrativePose("id-1","site",Vector3(0,0,0),leader_yaw)
        follower = IllustrativePose("id-2","site",Vector3(-2,-3,0),0)
        return OfflineRehearsal(task,leader,follower,catalog,registry)

    def test_full_rehearsal_separate_confirmations(self):
        rehearsal = self.make_rehearsal()
        for index,stage in enumerate(STAGES):
            self.assertIs(rehearsal.review.status,ReviewStatus.WAITING_CONFIRMATION)
            self.assertEqual(rehearsal.completed,STAGES[:index])
            record = rehearsal.confirm(stage)
            self.assertIs(record.stage,stage)
            self.assertIs(rehearsal.review.status,ReviewStatus.REVIEWING)
            rehearsal.record_mock_outcome(stage,MockOutcome.ARRIVED)
        self.assertIs(rehearsal.review.status,ReviewStatus.REHEARSAL_COMPLETE)
        self.assertEqual(rehearsal.completed,STAGES)
        self.assertIsNone(rehearsal.termination)
        with self.assertRaises(ValueError):
            rehearsal.confirm(STAGES[0])

    def test_no_skip_duplicate_or_unsolicited_arrival(self):
        rehearsal = self.make_rehearsal()
        for stage in STAGES:
            with self.assertRaises(ValueError):
                rehearsal.record_mock_outcome(stage,MockOutcome.ARRIVED)
        with self.assertRaises(ValueError):
            rehearsal.confirm(Stage.ASCEND)
        rehearsal.confirm(Stage.ALIGN_YAW)
        with self.assertRaises(ValueError):
            rehearsal.confirm(Stage.ALIGN_YAW)
        with self.assertRaises(ValueError):
            rehearsal.record_mock_outcome(Stage.ASCEND,MockOutcome.ARRIVED)
        with self.assertRaises(ValueError):
            rehearsal.record_mock_outcome(Stage.ALIGN_YAW,"ARRIVED")
        self.assertEqual(rehearsal.completed,())
        rehearsal.record_mock_outcome(Stage.ALIGN_YAW,MockOutcome.ARRIVED)
        with self.assertRaises(ValueError):
            rehearsal.record_mock_outcome(Stage.ALIGN_YAW,MockOutcome.ARRIVED)

    def test_failure_and_mode_exit_at_every_stage(self):
        for outcome,status in ((MockOutcome.FAILED,ReviewStatus.FAULT),
                               (MockOutcome.MODE_EXIT,ReviewStatus.STOPPED)):
            for index,stage in enumerate(STAGES):
                rehearsal = self.make_rehearsal()
                for previous in STAGES[:index]:
                    rehearsal.confirm(previous)
                    rehearsal.record_mock_outcome(previous,MockOutcome.ARRIVED)
                rehearsal.confirm(stage)
                rehearsal.record_mock_outcome(stage,outcome)
                self.assertIs(rehearsal.review.status,status)
                self.assertEqual(rehearsal.completed,STAGES[:index])
                self.assertEqual(rehearsal.termination,outcome.value)
                with self.assertRaises(ValueError):
                    rehearsal.confirm(stage)
                with self.assertRaises(ValueError):
                    rehearsal.record_mock_outcome(stage,MockOutcome.ARRIVED)
                rehearsal.stop()
                self.assertEqual(rehearsal.termination,outcome.value)

    def test_operator_stop_before_or_during_each_stage(self):
        for index,stage in enumerate(STAGES):
            for active in (False,True):
                rehearsal = self.make_rehearsal()
                for previous in STAGES[:index]:
                    rehearsal.confirm(previous)
                    rehearsal.record_mock_outcome(previous,MockOutcome.ARRIVED)
                if active:
                    rehearsal.confirm(stage)
                rehearsal.stop()
                self.assertIs(rehearsal.review.status,ReviewStatus.STOPPED)
                self.assertEqual(rehearsal.termination,"OPERATOR_STOP")
                self.assertEqual(rehearsal.completed,STAGES[:index])
                with self.assertRaises(ValueError):
                    rehearsal.confirm(stage)
                with self.assertRaises(ValueError):
                    rehearsal.record_mock_outcome(stage,MockOutcome.ARRIVED)


    def inspect(self, rehearsal, pose, report):
        # Synthetic fixtures only.
        return rehearsal.inspect_leader(pose,report,position_limit_m=.25,yaw_limit_rad=.25)

    def test_reference_boundary_and_wrap(self):
        rehearsal = self.make_rehearsal(math.pi-.05)
        pose = IllustrativePose("id-1","site",Vector3(.25,0,0),-math.pi+.05)
        self.inspect(rehearsal,pose,DiagnosticReport("NO_ANOMALY_UNVERIFIED",(),0))
        self.assertIs(rehearsal.review.status,ReviewStatus.WAITING_CONFIRMATION)
        self.assertIsNone(rehearsal.termination)

    def test_reference_faults_latch_at_every_stage(self):
        pose = IllustrativePose("id-1","site",Vector3(0,0,0),0)
        good = DiagnosticReport("NO_ANOMALY_UNVERIFIED",(),0)
        for changed,report,reason in (
            (replace(pose,position_m=Vector3(0,0,.26)),good,"REFERENCE_POSITION_CHANGED"),
            (replace(pose,yaw_rad=.3),good,"REFERENCE_YAW_CHANGED"),
            (replace(pose,vehicle_id="id-2"),good,"REFERENCE_IDENTITY_MISMATCH"),
            (replace(pose,frame_id="other"),good,"REFERENCE_IDENTITY_MISMATCH"),
            (None,good,"REFERENCE_POSE_MISSING_OR_INVALID"),
            (pose,None,"REFERENCE_DIAGNOSTIC_FAULT"),
        ):
            for index,stage in enumerate(STAGES):
                for active in (False,True):
                    rehearsal = self.make_rehearsal()
                    for previous in STAGES[:index]:
                        rehearsal.confirm(previous)
                        rehearsal.record_mock_outcome(previous,MockOutcome.ARRIVED)
                    if active:
                        rehearsal.confirm(stage)
                    self.inspect(rehearsal,changed,report)
                    self.assertIs(rehearsal.review.status,ReviewStatus.FAULT)
                    self.assertEqual(rehearsal.termination,reason)
                    self.assertEqual(rehearsal.completed,STAGES[:index])
                    self.inspect(rehearsal,pose,good)
                    self.assertEqual(rehearsal.termination,reason)
                    with self.assertRaises(ValueError):
                        rehearsal.confirm(stage)
                    with self.assertRaises(ValueError):
                        rehearsal.record_mock_outcome(stage,MockOutcome.ARRIVED)

    def test_existing_diagnostic_fault_propagates(self):
        context = DiagnosticContext("id-1","site","SYNTHETIC","run","clock","a"*64,1)
        pose = IllustrativePose("id-1","site",Vector3(0,0,0),0)
        obs = LocalizationObservation("id-1","site","SYNTHETIC",100,
                                      position_m=pose.position_m,reset_counter=1)
        evidence = RecordedEvidence(context,100,100,True,True)
        for sample,ev,now in ((obs,evidence,201),
                             (replace(obs,reset_counter=2),evidence,100),
                             (obs,replace(evidence,vertical_valid=False),100)):
            report = OfflineLocalizationDiagnostics(context,DiagnosticLimits(100,100,100)).inspect(
                sample,ev,now_ns=now,clock_id="clock")
            self.assertEqual(report.status,"FAULT_LATCHED")
            rehearsal = self.make_rehearsal()
            self.inspect(rehearsal,pose,report)
            self.assertEqual(rehearsal.termination,"REFERENCE_DIAGNOSTIC_FAULT")

    def test_invalid_reference_review_limits(self):
        pose = IllustrativePose("id-1","site",Vector3(0,0,0),0)
        good = DiagnosticReport("NO_ANOMALY_UNVERIFIED",(),0)
        for distance,yaw in ((True,.25),(0,.25),(.25,float("nan")),(.25,math.pi+1)):
            rehearsal = self.make_rehearsal()
            rehearsal.inspect_leader(pose,good,position_limit_m=distance,yaw_limit_rad=yaw)
            self.assertEqual(rehearsal.termination,"REFERENCE_POLICY_INVALID")



class MixedReferenceRehearsalTests(unittest.TestCase):
    def setUp(self):
        self.registry = VehicleRegistry(tuple(
            VehicleProfile(f"id-{i}",f"candidate-{i}",i,1,f"192.0.2.{i}",
                           14550,15000+i,True,"sitl") for i in (1,2)
        ),source_system_id=245)
        self.catalog = LocalizationCatalog(
            (MissionFrame("site","sitl","WORLD_FLU","origin","SITE_RELATIVE"),),
            (LocalizationAssignment("id-1","site"),LocalizationAssignment("id-2","site")))
        self.plan = MixedReviewPlan("id-1","id-2","site",15,3,
                                    HorizontalOffset(1,2),1,
                                    (RelativeWaypoint(3,-2,4,20),
                                     RelativeWaypoint(-1,2,-1,-30)))
        self.entry = IllustrativePose("id-2","site",Vector3(12,24,29),0)
        self.leader = IllustrativePose("id-1","site",Vector3(10,20,30),math.pi/2)
        self.moved = replace(self.leader, position_m=Vector3(30,40,50), yaw_rad=0)

    def make_review(self, plan=None):
        return MixedReferenceRehearsal(plan or self.plan,self.entry,self.catalog,self.registry)

    def assert_xyz(self, record, expected):
        self.assertIsNotNone(record)
        for value, target in zip(record.world_position_m.as_tuple(), expected):
            self.assertAlmostEqual(value,target,places=10)

    def transit_pose(self, height=33.25):
        return replace(self.entry,position_m=Vector3(12,24,height))

    def confirm_stage(self, review, stage):
        if stage == "TRANSIT":
            return review.confirm(stage,transit_follower=self.transit_pose())
        return review.confirm(stage)

    def advance_prefix(self, review):
        for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND"):
            self.confirm_stage(review,stage)
            review.record_mock_arrival(stage)

    def test_mixed_prefix_uses_fixed_entry_and_explicit_held_height(self):
        review = self.make_review()
        self.assertIsNone(review.preview(self.leader))
        review.confirm("ALIGN_YAW")
        self.assert_xyz(review.preview(self.leader),(12,24,29))
        review.record_mock_arrival("ALIGN_YAW")
        self.assert_xyz(review.preview(self.moved),(12,24,29))
        self.assertAlmostEqual(math.degrees(review.preview(self.moved).world_yaw_rad),15)
        review.confirm("ASCEND")
        self.assert_xyz(review.preview(self.leader),(12,24,33))
        review.record_mock_arrival("ASCEND")
        self.assertIsNone(review.held_world_height_m)
        self.assert_xyz(review.preview(self.moved),(12,24,53))
        review.confirm("TRANSIT",transit_follower=self.transit_pose(53.25))
        self.assert_xyz(review.preview(self.leader),(8,21,53.25))
        review.record_mock_arrival("TRANSIT")
        self.assert_xyz(review.preview(self.moved),(31,42,53.25))
        self.assertEqual(review.held_world_height_m,53.25)
        review.confirm("DESCEND")
        self.assert_xyz(review.preview(self.leader),(8,21,31))
        review.record_mock_arrival("DESCEND")
        self.assert_xyz(review.preview(self.moved),(31,42,51))

    def test_waiting_recomputes_same_relative_waypoint_until_confirmation(self):
        review = self.make_review()
        self.advance_prefix(review)
        review.confirm("P1")
        self.assert_xyz(review.preview(self.leader),(12,23,34))
        review.record_mock_arrival("P1")
        state = review.review
        self.assertEqual(state.next_stage,"P2")
        for _ in range(3):
            self.assert_xyz(review.preview(self.moved),(33,38,54))
            self.assert_xyz(review.preview(self.leader),(12,23,34))
            self.assertAlmostEqual(math.degrees(review.preview(self.moved).world_yaw_rad),20)
            self.assertIs(review.review,state)
        review.confirm("P2")
        self.assert_xyz(review.preview(self.moved),(29,42,49))
        review.record_mock_arrival("P2")
        self.assertIs(review.review.status,MixedReviewStatus.FINAL_HOLD)
        self.assert_xyz(review.preview(self.leader),(8,19,29))
        self.assertAlmostEqual(math.degrees(review.preview(self.leader).world_yaw_rad),60)

    def test_invalid_arrival_does_not_change_stage_or_capture(self):
        review = self.make_review()
        state = review.review
        with self.assertRaises(ValueError):
            review.confirm("ALIGN_YAW",transit_follower=self.transit_pose())
        self.assertIs(review.review,state)
        review.confirm("ALIGN_YAW")
        state = review.review
        with self.assertRaises(ValueError):
            review.record_mock_arrival("ASCEND")
        self.assertIs(review.review,state)
        review.record_mock_arrival("ALIGN_YAW")
        review.confirm("ASCEND")
        review.record_mock_arrival("ASCEND")
        state = review.review
        for bad in (None,True,self.leader,replace(self.entry,frame_id="other")):
            with self.assertRaises(ValueError):
                review.confirm("TRANSIT",transit_follower=bad)
            self.assertIs(review.review,state)
            self.assertIsNone(review.held_world_height_m)
        review.confirm("TRANSIT",transit_follower=self.transit_pose())
        state = review.review
        with self.assertRaises(ValueError):
            review.confirm("TRANSIT",transit_follower=self.transit_pose(9))
        self.assertIs(review.review,state)
        self.assertEqual(review.held_world_height_m,33.25)

    def test_stop_fault_and_wrong_reference_no_preview(self):
        for action in ("stop","fault"):
            review = self.make_review()
            self.advance_prefix(review)
            review.confirm("P1")
            review.record_mock_arrival("P1")
            getattr(review,action)()
            self.assertIsNone(review.preview(self.leader))
            with self.assertRaises(ValueError):
                review.confirm("P2")
        for bad in (None,replace(self.leader,vehicle_id="other"),
                    replace(self.leader,frame_id="other")):
            review = self.make_review()
            review.confirm("ALIGN_YAW")
            with self.assertRaises(ValueError):
                review.preview(bad)
            self.assertIs(review.review.status,MixedReviewStatus.FAULT)
            self.assertIsNone(review.preview(self.leader))

    def test_plan_validation_and_zero_subsequent_waypoints(self):
        for changes in (dict(waypoints=[]),dict(waypoints=(object(),)),
                        dict(upper_height_m=0),dict(lower_height_m=3),
                        dict(relative_yaw_deg=181),dict(leader_vehicle_id="id-2")):
            with self.assertRaises(ValueError):
                replace(self.plan,**changes)
        with self.assertRaises(ValueError):
            MixedReferenceRehearsal(self.plan,self.leader,self.catalog,self.registry)
        review = self.make_review(replace(self.plan,waypoints=()))
        self.advance_prefix(review)
        self.assertIs(review.review.status,MixedReviewStatus.FINAL_HOLD)
        self.assert_xyz(review.preview(self.moved),(31,42,51))


    def entry_review(self):
        return EntryCaptureReview(self.plan,self.catalog,self.registry)

    def mock_flight(self, mode=3, **changes):
        feedback = FlightFeedback(True,True,mode==6,mode,0,
                                  "OFFBOARD" if mode==6 else "POSCTL",True,True)
        return replace(feedback,**changes)

    def ready_entry_review(self):
        review = self.entry_review()
        review.observe(self.entry,self.mock_flight())
        review.mark_mock_prestream_ready()
        return review

    def test_entry_capture_uses_first_confirmed_offboard_pose(self):
        review = self.entry_review()
        self.assertIs(review.phase,EntryReviewPhase.WAIT_POSITION)
        self.assertIsNone(review.entry)
        self.assertIs(review.observe(self.entry,self.mock_flight()),
                      EntryReviewPhase.WAIT_PRESTREAM_REVIEW)
        self.assertIsNone(review.entry)
        review.mark_mock_prestream_ready()
        moved = replace(self.entry,position_m=Vector3(13,25,30))
        review.observe(moved,self.mock_flight())
        self.assertIsNone(review.entry)
        captured = replace(moved,position_m=Vector3(14,26,31),yaw_rad=.3)
        self.assertIs(review.observe(captured,self.mock_flight(6)),EntryReviewPhase.CAPTURED)
        self.assertEqual(review.entry,captured)
        review.observe(self.entry,self.mock_flight(6))
        self.assertEqual(review.entry,captured)
        # Only exercise existing display math, not a control interface.
        rehearsal = MixedReferenceRehearsal(self.plan,review.entry,self.catalog,self.registry)
        rehearsal.confirm("ALIGN_YAW")
        self.assert_xyz(rehearsal.preview(self.moved),(14,26,31))

    def test_entry_requires_position_and_mock_prestream_order(self):
        for observed_position in (False,True):
            review = self.entry_review()
            if observed_position:
                review.observe(self.entry,self.mock_flight())
            else:
                with self.assertRaises(ValueError):
                    review.mark_mock_prestream_ready()
            self.assertIs(review.observe(self.entry,self.mock_flight(6)),
                          EntryReviewPhase.FAULT)
            self.assertEqual(review.reason,"UNEXPECTED_OFFBOARD")
            self.assertIsNone(review.entry)
        review = self.ready_entry_review()
        with self.assertRaises(ValueError):
            review.mark_mock_prestream_ready()
        review.observe(self.entry,self.mock_flight(2))
        self.assertEqual(review.reason,"INITIAL_POSITION_REQUIRED")

    def test_entry_invalid_feedback_or_identity_never_captured(self):
        for feedback in (None,self.mock_flight(6,heartbeat_fresh=False),
                         self.mock_flight(6,landed_state_fresh=False),
                         self.mock_flight(6,armed=False),
                         self.mock_flight(6,airborne=False),
                         self.mock_flight(6,offboard=False)):
            review = self.ready_entry_review()
            self.assertIs(review.observe(self.entry,feedback),EntryReviewPhase.FAULT)
            self.assertEqual(review.reason,"MOCK_FEEDBACK_INVALID")
            self.assertIsNone(review.entry)
        for pose in (None,self.leader,replace(self.entry,frame_id="other")):
            review = self.ready_entry_review()
            self.assertIs(review.observe(pose,self.mock_flight(6)),EntryReviewPhase.FAULT)
            self.assertEqual(review.reason,"MOCK_ENTRY_REFERENCE_INVALID")
            self.assertIsNone(review.entry)

    def test_entry_mode_exit_latches_and_does_not_recapture(self):
        review = self.ready_entry_review()
        review.observe(self.entry,self.mock_flight(6))
        self.assertIs(review.observe(self.entry,self.mock_flight(3)),EntryReviewPhase.STOPPED)
        self.assertEqual(review.reason,"MODE_EXIT")
        moved = replace(self.entry,position_m=Vector3(20,30,40))
        self.assertIs(review.observe(moved,self.mock_flight(6)),EntryReviewPhase.STOPPED)
        self.assertEqual(review.entry,self.entry)
        self.assertEqual(review.reason,"MODE_EXIT")

    def test_entry_operator_stop_at_every_phase(self):
        for stage in (0,1,2,3):
            review = self.entry_review()
            if stage>=1:
                review.observe(self.entry,self.mock_flight())
            if stage>=2:
                review.mark_mock_prestream_ready()
            if stage>=3:
                review.observe(self.entry,self.mock_flight(6))
            original = review.entry
            self.assertIs(review.stop(),EntryReviewPhase.STOPPED)
            self.assertEqual(review.reason,"OPERATOR_STOP")
            self.assertIs(review.observe(self.entry,self.mock_flight(6)),EntryReviewPhase.STOPPED)
            self.assertEqual(review.entry,original)
            with self.assertRaises(ValueError):
                review.mark_mock_prestream_ready()


    def session_review(self):
        return RelativeSessionRehearsal(self.plan,self.catalog,self.registry)

    def captured_session(self):
        session = self.session_review()
        session.observe_follower(self.entry,self.mock_flight())
        session.mark_mock_prestream_ready()
        captured = replace(self.entry,position_m=Vector3(14,26,31))
        session.observe_follower(captured,self.mock_flight(6))
        return session

    def test_session_no_task_before_entry(self):
        session = self.session_review()
        self.assertIsNone(session.review)
        for _ in range(3):
            self.assertIsNone(session.preview(self.leader))
            with self.assertRaises(ValueError):
                session.confirm("ALIGN_YAW")
            with self.assertRaises(ValueError):
                session.record_mock_arrival("ALIGN_YAW")
            if session.phase is EntryReviewPhase.WAIT_POSITION:
                session.observe_follower(self.entry,self.mock_flight())
            elif session.phase is EntryReviewPhase.WAIT_PRESTREAM_REVIEW:
                session.mark_mock_prestream_ready()
        self.assertIs(session.phase,EntryReviewPhase.WAIT_OFFBOARD)
        self.assertIsNone(session.entry)
        self.assertIsNone(session.review)

    def test_session_full_manual_sequence_and_final_hold(self):
        session = self.captured_session()
        captured = session.entry
        self.assertIs(session.phase,EntryReviewPhase.CAPTURED)
        self.assertIsNone(session.preview(self.leader))
        session.confirm("ALIGN_YAW")
        self.assert_xyz(session.preview(self.leader),(14,26,31))
        session.observe_follower(self.entry,self.mock_flight(6))
        session.record_mock_arrival("ALIGN_YAW")
        self.assert_xyz(session.preview(self.moved),(14,26,31))
        session.confirm("ASCEND")
        self.assert_xyz(session.preview(self.leader),(14,26,33))
        session.record_mock_arrival("ASCEND")
        self.confirm_stage(session,"TRANSIT")
        self.assert_xyz(session.preview(self.moved),(31,42,33.25))
        session.record_mock_arrival("TRANSIT")
        session.confirm("DESCEND")
        self.assert_xyz(session.preview(self.leader),(8,21,31))
        session.record_mock_arrival("DESCEND")
        session.confirm("P1")
        session.record_mock_arrival("P1")
        self.assertEqual(session.review.next_stage,"P2")
        self.assert_xyz(session.preview(self.moved),(33,38,54))
        self.assert_xyz(session.preview(self.leader),(12,23,34))
        session.confirm("P2")
        session.record_mock_arrival("P2")
        self.assertIs(session.review.status,MixedReviewStatus.FINAL_HOLD)
        self.assert_xyz(session.preview(self.moved),(29,42,49))
        self.assertEqual(session.entry,captured)
        with self.assertRaises(ValueError):
            session.confirm("P1")

    def test_session_exit_stop_and_invalid_feedback_terminate_both_reviews(self):
        for action in ("exit","stop","feedback_fault"):
            for end in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND","P1","P2"):
                for arrived in (False,True):
                    session = self.captured_session()
                    for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND","P1","P2"):
                        self.confirm_stage(session,stage)
                        if stage == end and not arrived:
                            break
                        session.record_mock_arrival(stage)
                        if stage == end:
                            break
                    if action == "exit":
                        session.observe_follower(self.entry,self.mock_flight(3))
                    elif action == "stop":
                        session.stop()
                    else:
                        session.observe_follower(self.entry,self.mock_flight(6,heartbeat_fresh=False))
                    expected = (EntryReviewPhase.FAULT if action == "feedback_fault"
                                else EntryReviewPhase.STOPPED)
                    self.assertIs(session.phase,expected)
                    self.assertTrue(session.review.terminal)
                    self.assertIsNone(session.preview(self.leader))
                    captured,reason = session.entry,session.reason
                    session.observe_follower(self.entry,self.mock_flight(6))
                    session.stop()
                    self.assertEqual(session.entry,captured)
                    self.assertEqual(session.reason,reason)
                    with self.assertRaises(ValueError):
                        session.confirm(end)
                    with self.assertRaises(ValueError):
                        session.record_mock_arrival(end)

    def test_session_wrong_leader_reference_latches_fault(self):
        session = self.captured_session()
        session.confirm("ALIGN_YAW")
        with self.assertRaises(ValueError):
            session.preview(self.entry)
        self.assertIs(session.phase,EntryReviewPhase.FAULT)
        self.assertIs(session.review.status,MixedReviewStatus.FAULT)
        self.assertEqual(session.reason,"MOCK_LEADER_REFERENCE_INVALID")
        self.assertIsNone(session.preview(self.leader))
        session.observe_follower(self.entry,self.mock_flight(6))
        with self.assertRaises(ValueError):
            session.confirm("ASCEND")

    def test_session_early_offboard_and_stop_before_capture(self):
        for action in ("early","stop"):
            session = self.session_review()
            if action == "early":
                session.observe_follower(self.entry,self.mock_flight(6))
                self.assertIs(session.phase,EntryReviewPhase.FAULT)
            else:
                session.stop()
                self.assertIs(session.phase,EntryReviewPhase.STOPPED)
            self.assertIsNone(session.entry)
            self.assertIsNone(session.review)
            self.assertIsNone(session.preview(self.leader))
            session.observe_follower(self.entry,self.mock_flight())
            with self.assertRaises(ValueError):
                session.mark_mock_prestream_ready()
            with self.assertRaises(ValueError):
                session.confirm("ALIGN_YAW")


    def inspect_pose_error(self, session, leader, follower, **overrides):
        # Synthetic tolerances, not flight settings.
        limits = dict(horizontal_tolerance_m=.1,vertical_tolerance_m=.1,
                      yaw_tolerance_rad=.1)
        limits.update(overrides)
        return session.inspect_arrival(leader,follower,**limits)

    def session_at_p1(self):
        session = self.captured_session()
        self.advance_prefix(session)
        session.confirm("P1")
        return session

    def test_arrival_review_tracks_moving_leader_without_advancing(self):
        session = self.session_at_p1()
        state = session.review
        for leader,position,yaw in (
            (self.leader,Vector3(12,23,34),math.radians(110)),
            (self.moved,Vector3(33,38,54),math.radians(20)),
        ):
            follower = replace(self.entry,position_m=position,yaw_rad=yaw)
            result = self.inspect_pose_error(session,leader,follower)
            self.assertEqual(result.stage,"P1")
            self.assertTrue(result.within_tolerance)
            self.assertAlmostEqual(result.horizontal_error_m,0)
            self.assertAlmostEqual(result.vertical_error_m,0)
            self.assertAlmostEqual(result.yaw_error_rad,0)
            self.assertIs(session.review,state)
        self.assertFalse(self.inspect_pose_error(
            session,self.moved,replace(self.entry,position_m=Vector3(12,23,34),
                                      yaw_rad=math.radians(110))).within_tolerance)
        with self.assertRaises(ValueError):
            session.confirm("P2")

    def test_arrival_review_limit_is_symmetric_at_nonzero_coordinates(self):
        session = self.session_at_p1()
        original = session.review
        for sign in (-1, 1):
            for extra in (0, 1e-9):
                follower = replace(self.entry,
                    position_m=Vector3(12+sign*(.03+extra), 23+sign*.04, 34+sign*.03),
                    yaw_rad=math.radians(110+sign*5))
                result = self.inspect_pose_error(session, self.leader, follower,
                    horizontal_tolerance_m=.05, vertical_tolerance_m=.03,
                    yaw_tolerance_rad=math.radians(5))
                self.assertIs(result.within_tolerance, extra == 0)
                self.assertIs(session.review, original)

    def test_arrival_review_rechecks_hold_and_only_manual_advances(self):
        session = self.session_at_p1()
        follower = replace(self.entry,position_m=Vector3(33,38,54),yaw_rad=math.radians(20))
        self.assertTrue(self.inspect_pose_error(session,self.moved,follower).within_tolerance)
        session.record_mock_arrival("P1")
        state = session.review
        self.assertEqual(state.next_stage,"P2")
        self.assertFalse(self.inspect_pose_error(session,self.leader,follower).within_tolerance)
        self.assertEqual(session.review.active_stage,"P1")
        self.assertIs(session.review,state)
        session.confirm("P2")
        self.assertFalse(self.inspect_pose_error(session,self.moved,follower).within_tolerance)
        session.record_mock_arrival("P2")
        self.assertIs(session.review.status,MixedReviewStatus.FINAL_HOLD)
        final = replace(self.entry,position_m=Vector3(29,42,49),yaw_rad=math.radians(-30))
        self.assertTrue(self.inspect_pose_error(session,self.moved,final).within_tolerance)

    def test_arrival_review_mixed_axes_and_wrapped_heading(self):
        session = self.captured_session()
        session.confirm("ALIGN_YAW")
        leader = replace(self.moved,yaw_rad=math.radians(164))
        follower = replace(self.entry,position_m=Vector3(14,26,31),yaw_rad=math.radians(-179))
        result = self.inspect_pose_error(session,leader,follower)
        self.assertTrue(result.within_tolerance)
        self.assertAlmostEqual(math.degrees(result.yaw_error_rad),-2)
        displaced = replace(follower,position_m=Vector3(14.3,26,31.2))
        result = self.inspect_pose_error(session,leader,displaced)
        self.assertFalse(result.within_tolerance)
        self.assertAlmostEqual(result.horizontal_error_m,.3)
        self.assertAlmostEqual(result.vertical_error_m,.2)
        session.record_mock_arrival("ALIGN_YAW")
        session.confirm("ASCEND")
        session.record_mock_arrival("ASCEND")
        self.confirm_stage(session,"TRANSIT")
        follower = replace(self.entry,position_m=Vector3(31,42,33.25),
                           yaw_rad=math.radians(15))
        self.assertTrue(self.inspect_pose_error(session,self.moved,follower).within_tolerance)
        self.assertFalse(self.inspect_pose_error(session,self.moved,
            replace(follower,position_m=Vector3(31,42,53))).within_tolerance)

    def test_arrival_review_invalid_input_and_inactive_session(self):
        for session in (self.session_review(),self.captured_session()):
            self.assertIsNone(self.inspect_pose_error(session,self.leader,self.entry))
        session = self.session_at_p1()
        state = session.review
        for overrides in (dict(horizontal_tolerance_m=0),
                          dict(vertical_tolerance_m=True),
                          dict(yaw_tolerance_rad=float("nan")),
                          dict(yaw_tolerance_rad=math.pi+1)):
            with self.assertRaises(ValueError):
                self.inspect_pose_error(session,self.leader,self.entry,**overrides)
        with self.assertRaises(ValueError):
            self.inspect_pose_error(session,self.leader,self.leader)
        self.assertIs(session.review,state)
        session.stop()
        self.assertIsNone(self.inspect_pose_error(session,self.leader,self.entry))


    def test_local_reference_uses_follower_transform_and_current_leader(self):
        transform = CoordinateTransform(math.pi/2,Vector3(1,2,3))
        session = self.session_at_p1()
        for leader,expected,yaw_deg in (
            (self.leader,(21,11,-31),-20),
            (self.moved,(36,32,-51),70),
        ):
            pos,yaw = session.preview_local(leader,follower_transform=transform)
            for a,b in zip(pos.as_tuple(),expected):
                self.assertAlmostEqual(a,b)
            self.assertAlmostEqual(math.degrees(yaw),yaw_deg)
        self.assertEqual(session.review.active_stage,"P1")
        session.record_mock_arrival("P1")
        pos,yaw = session.preview_local(self.moved,follower_transform=transform)
        self.assertAlmostEqual(pos.x,36)
        self.assertAlmostEqual(math.degrees(yaw),70)
        session.confirm("P2")
        pos,yaw = session.preview_local(self.moved,follower_transform=transform)
        for a,b in zip(pos.as_tuple(),(40,28,-46)):
            self.assertAlmostEqual(a,b)
        self.assertAlmostEqual(math.degrees(yaw),120)

    def test_local_reference_roundtrip_and_unavailable_states(self):
        transform = CoordinateTransform(.71,Vector3(3,-2,1))
        for session in (self.session_review(),self.captured_session()):
            self.assertIsNone(session.preview_local(self.leader,follower_transform=transform))
        session = self.session_at_p1()
        expected = session.preview(self.moved)
        pos,yaw = session.preview_local(self.moved,follower_transform=transform)
        for a,b in zip(transform.local_to_world_position(pos).as_tuple(),
                       expected.world_position_m.as_tuple()):
            self.assertAlmostEqual(a,b)
        self.assertAlmostEqual(yaw_error(transform.local_x_yaw_rad-yaw,
                                         expected.world_yaw_rad),0)
        with self.assertRaises(ValueError):
            session.preview_local(self.leader,follower_transform=None)
        session.stop()
        self.assertIsNone(session.preview_local(self.leader,follower_transform=transform))

    def test_existing_streamer_accepts_dynamic_reference_in_memory(self):
        # Use only a list recorder, never a MAVLink sender.
        transform = CoordinateTransform(math.pi/2,Vector3(1,2,3))
        session = self.session_at_p1()
        packets = []
        def record(x,y,z,*,yaw):
            packets.append((x,y,z,yaw))
            return True
        streamer = SetpointStreamer(record)
        now = 1_000_000_000
        streamer.start(now)
        # Synthetic clock; unchanged streamer defaults, not approved flight settings.
        for i in range(61):
            now = 1_000_000_000+i*50_000_000
            if i == 20:
                session.record_mock_arrival("P1")
            if i == 40:
                session.confirm("P2")
            leader = self.leader if i%2 == 0 else self.moved
            pos,yaw = session.preview_local(leader,follower_transform=transform)
            self.assertTrue(streamer.tick(pos,now_ns=now,yaw=yaw))
            # Independent expected local coordinates and yaw.
            if i < 40:
                xyz,deg = ((21,11,-31),-20) if i%2 == 0 else ((36,32,-51),70)
            else:
                xyz,deg = ((17,7,-26),120-90) if i%2 == 0 else ((40,28,-46),120)
            # P2 at leader=(10,20,30), yaw=90deg:
            # world=(8,19,29), world yaw=60deg, local=(17,7,-26), yaw=30deg.
            for a,b in zip(packets[-1][:3],xyz):
                self.assertAlmostEqual(a,b)
            self.assertAlmostEqual(math.degrees(packets[-1][3]),deg)
            if i < 40:
                self.assertEqual(session.review.active_stage,"P1")
            self.assertFalse(streamer.tick(pos,now_ns=now+1_000_000,yaw=yaw))
        self.assertEqual(len(packets),61)
        self.assertEqual(streamer.get_statistics()["max_gap_ms"],50)
        self.assertFalse(streamer.failed)
        # Explicit offline harness cleanup, not a runtime ownership implementation.
        session.stop()
        streamer.stop()
        self.assertIsNone(session.preview_local(self.moved,follower_transform=transform))
        self.assertFalse(streamer.tick(pos,now_ns=now+50_000_000,yaw=yaw))
        self.assertEqual(len(packets),61)

    def test_existing_streamer_failure_is_not_success_or_arrival(self):
        session = self.session_at_p1()
        transform = CoordinateTransform(0,Vector3(0,0,0))
        pos,yaw = session.preview_local(self.leader,follower_transform=transform)
        for failure in ("TX_FAILED","SEND_GAP_TIMEOUT"):
            packets = []
            def record(x,y,z,*,yaw):
                packets.append((x,y,z,yaw))
                return failure != "TX_FAILED"
            streamer = SetpointStreamer(record)
            now = 1_000_000_000
            streamer.start(now)
            first = streamer.tick(pos,now_ns=now,yaw=yaw)
            if failure == "SEND_GAP_TIMEOUT":
                self.assertTrue(first)
                self.assertFalse(streamer.tick(pos,now_ns=now+201_000_000,yaw=yaw))
            else:
                self.assertFalse(first)
            self.assertTrue(streamer.failed)
            self.assertEqual(streamer.reason,failure)
            self.assertFalse(streamer.tick(pos,now_ns=now+250_000_000,yaw=yaw))
            self.assertEqual(len(packets),1)
            self.assertEqual(session.review.active_stage,"P1")
            self.assertIs(session.review.status,MixedReviewStatus.REVIEWING)
            # Sender failure is demonstrated, not yet wired to session ownership.
            streamer.stop()


    def stream_review(self):
        return RelativeStreamRehearsal(
            self.plan,self.catalog,self.registry,
            follower_transform=CoordinateTransform(math.pi/2,Vector3(1,2,3)))

    def prestream_review(self):
        stream = self.stream_review()
        for i in range(31):
            now = 1_000_000_000+i*50_000_000
            follower = replace(self.entry,position_m=Vector3(12+i/30,24,29))
            self.assertTrue(stream.tick(self.leader,follower,self.mock_flight(),now_ns=now))
            self.assertIsNone(stream.entry)
            if i < 30:
                self.assertIs(stream.phase,EntryReviewPhase.WAIT_PRESTREAM_REVIEW)
        self.assertIs(stream.phase,EntryReviewPhase.WAIT_OFFBOARD)
        self.assertEqual(len(stream.records),31)
        return stream,now

    def captured_stream_review(self):
        stream,now = self.prestream_review()
        captured = replace(self.entry,position_m=Vector3(14,26,31),yaw_rad=.3)
        now += 50_000_000
        self.assertTrue(stream.tick(self.leader,captured,self.mock_flight(6),now_ns=now))
        self.assertIs(stream.phase,EntryReviewPhase.CAPTURED)
        self.assertEqual(stream.entry,captured)
        return stream,now

    def assert_record(self, stream, xyz, yaw_deg):
        for actual,expected in zip(stream.records[-1][1:4],xyz):
            self.assertAlmostEqual(actual,expected)
        self.assertAlmostEqual(math.degrees(stream.records[-1][4]),yaw_deg)

    def test_stream_session_prestream_capture_and_initial_hold(self):
        stream,now = self.captured_stream_review()
        self.assert_record(stream,(24,13,-28),90-math.degrees(.3))
        self.assertIsNone(stream.review.reference_mode)
        # Recorder tuple: (time_ns, local_x, local_y, local_z, local_yaw).
        for actual, expected in zip(stream.records[0][1:4], (22,11,-26)):
            self.assertAlmostEqual(actual,expected)
        for actual, expected in zip(stream.records[30][1:4], (22,12,-26)):
            self.assertAlmostEqual(actual,expected)
        now += 50_000_000
        self.assertTrue(stream.tick(self.moved,self.entry,self.mock_flight(6),now_ns=now))
        self.assert_record(stream,(24,13,-28),90-math.degrees(.3))
        self.assertFalse(stream.tick(self.moved,self.entry,self.mock_flight(6),now_ns=now+1_000_000))
        stream.confirm("ALIGN_YAW")
        self.assertTrue(stream.tick(self.moved,self.entry,self.mock_flight(6),now_ns=now+50_000_000))
        self.assert_record(stream,(24,13,-28),75)
        self.assertEqual(stream.statistics()["max_gap_ms"],50)
        stream.stop()
        self.assertFalse(stream.statistics()["running"])

    def test_stream_session_full_manual_sequence_and_mode_exit(self):
        stream,now = self.captured_stream_review()
        for stage,leader,xyz,yaw in (
            ("ALIGN_YAW",self.leader,(24,13,-28),-15),
            ("ASCEND",self.leader,(24,13,-30),-15),
            ("TRANSIT",self.moved,(40,30,-30.25),75),
            ("DESCEND",self.leader,(19,7,-28),-15),
            ("P1",self.leader,(21,11,-31),-20),
            ("P2",self.moved,(40,28,-46),120),
        ):
            self.confirm_stage(stream,stage)
            now += 50_000_000
            self.assertTrue(stream.tick(leader,self.entry,self.mock_flight(6),now_ns=now))
            self.assert_record(stream,xyz,yaw)
            stream.record_mock_arrival(stage)
            now += 50_000_000
            self.assertTrue(stream.tick(leader,self.entry,self.mock_flight(6),now_ns=now))
            self.assertEqual(stream.review.active_stage,stage)
        self.assertIs(stream.review.status,MixedReviewStatus.FINAL_HOLD)
        now += 50_000_000
        self.assertTrue(stream.tick(self.leader,self.entry,self.mock_flight(6),now_ns=now))
        self.assert_record(stream,(17,7,-26),30)
        count=len(stream.records)
        self.assertFalse(stream.tick(self.leader,self.entry,self.mock_flight(3),now_ns=now+50_000_000))
        self.assertEqual(stream.reason,"MODE_EXIT")
        self.assertTrue(stream.terminal)
        self.assertTrue(stream.review.terminal)
        self.assertFalse(stream.statistics()["running"])
        self.assertFalse(stream.tick(self.leader,self.entry,self.mock_flight(6),now_ns=now+100_000_000))
        self.assertEqual(len(stream.records),count)

    def test_stream_session_fault_stops_recording_and_task(self):
        for fault in ("TX_FAILED","SEND_GAP_TIMEOUT","feedback","leader","clock","stop"):
            with self.subTest(fault=fault):
                stream,now = self.captured_stream_review()
                stream.confirm("ALIGN_YAW")
                count = len(stream.records)
                if fault == "stop":
                    stream.stop()
                else:
                    self.assertFalse(stream.tick(
                        self.entry if fault=="leader" else self.leader,
                        self.entry,
                        self.mock_flight(6,heartbeat_fresh=False) if fault=="feedback" else self.mock_flight(6),
                        now_ns=now+({"SEND_GAP_TIMEOUT":201_000_000,"clock":-1}.get(fault,50_000_000)),
                        mock_tx_ok=fault!="TX_FAILED"))
                self.assertTrue(stream.terminal)
                self.assertTrue(stream.review.terminal)
                self.assertFalse(stream.statistics()["running"])
                self.assertEqual(len(stream.records),count)
                if fault in ("TX_FAILED","SEND_GAP_TIMEOUT"):
                    self.assertEqual(stream.reason,fault)
                self.assertFalse(stream.tick(self.leader,self.entry,self.mock_flight(6),now_ns=now+300_000_000))
                self.assertEqual(len(stream.records),count)
                with self.assertRaises(ValueError):
                    stream.confirm("ASCEND")

    def test_stream_session_rejects_early_entry_or_expired_prestream(self):
        stream = self.stream_review()
        self.assertFalse(stream.tick(self.leader,self.entry,self.mock_flight(6),now_ns=1_000_000_000))
        self.assertEqual(stream.reason,"UNEXPECTED_OFFBOARD")
        self.assertIsNone(stream.entry)
        self.assertEqual(len(stream.records),0)
        stream,now = self.prestream_review()
        count=len(stream.records)
        self.assertFalse(stream.tick(self.leader,self.entry,self.mock_flight(6),now_ns=now+201_000_000))
        self.assertEqual(stream.reason,"MOCK_PRESTREAM_LOST")
        self.assertIsNone(stream.entry)
        self.assertEqual(len(stream.records),count)
        self.assertFalse(stream.statistics()["running"])


    def test_stream_transit_height_captured_at_confirmation_after_wait(self):
        stream,now = self.captured_stream_review()
        stream.confirm("ALIGN_YAW")
        now += 50_000_000
        self.assertTrue(stream.tick(self.leader,self.entry,self.mock_flight(6),now_ns=now))
        stream.record_mock_arrival("ALIGN_YAW")
        stream.confirm("ASCEND")
        now += 50_000_000
        self.assertTrue(stream.tick(self.leader,self.transit_pose(33),
                                    self.mock_flight(6),now_ns=now))
        self.assert_record(stream,(24,13,-30),-15)
        stream.record_mock_arrival("ASCEND")
        for leader_z,actual_z in ((30.5,33.4),(32,34.8)):
            now += 50_000_000
            leader = replace(self.leader,position_m=Vector3(10,20,leader_z))
            follower = self.transit_pose(actual_z)
            self.assertTrue(stream.tick(leader,follower,self.mock_flight(6),now_ns=now))
            self.assert_record(stream,(24,13,3-(leader_z+3)),-15)
            self.assertEqual(stream.review.active_stage,"ASCEND")
        # Capture supplied follower measurement, not commanded Z=35 or earlier Z=33.
        stream.confirm("TRANSIT",transit_follower=follower)
        now += 50_000_000
        self.assertTrue(stream.tick(self.moved,self.transit_pose(35.4),
                                    self.mock_flight(6),now_ns=now))
        self.assert_record(stream,(40,30,3-34.8),75)
        stream.record_mock_arrival("TRANSIT")
        now += 50_000_000
        self.assertTrue(stream.tick(self.leader,self.transit_pose(36),
                                    self.mock_flight(6),now_ns=now))
        self.assert_record(stream,(19,7,3-34.8),-15)
        stream.confirm("DESCEND")
        now += 50_000_000
        self.assertTrue(stream.tick(self.moved,self.entry,self.mock_flight(6),now_ns=now))
        self.assert_record(stream,(40,30,-48),75)


if __name__ == "__main__":
    unittest.main(verbosity=2)
