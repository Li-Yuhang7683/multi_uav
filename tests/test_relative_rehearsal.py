"""Synthetic rehearsal integration tests. No live navigator or transport."""
import unittest

from formation.relative_rehearsal import OfflineRehearsal, MockOutcome
from formation.relative_sequence import STAGES, Stage, ReviewStatus
from formation.relative_preview import IllustrativePose
from formation.relative_task import RelativeTask, HorizontalOffset
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from vehicles.profiles import VehicleProfile, VehicleRegistry
from state.vehicle_state import Vector3


class RehearsalTests(unittest.TestCase):
    def make_rehearsal(self):
        registry = VehicleRegistry(tuple(
            VehicleProfile(f"id-{i}",f"candidate-{i}",i,1,f"192.0.2.{i}",
                           14550,15000+i,True,"sitl") for i in (1,2)
        ),source_system_id=245)
        catalog = LocalizationCatalog(
            (MissionFrame("site","sitl","WORLD_FLU","origin","SITE_RELATIVE"),),
            (LocalizationAssignment("id-1","site"),LocalizationAssignment("id-2","site")))
        task = RelativeTask("id-1","id-2","site",0,3,
                            HorizontalOffset(4,-2),1,HorizontalOffset(5,1))
        leader = IllustrativePose("id-1","site",Vector3(0,0,0),0)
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
