"""Offline sequence rehearsal tests; no aircraft connections."""
import unittest

from formation.relative_sequence import (
    Stage, STAGES, ReviewStatus, SequenceReview,
    MixedSequenceReview, MixedReviewStatus,
)


class SequenceReviewTests(unittest.TestCase):
    def test_five_stages_require_separate_confirmation(self):
        state = SequenceReview()
        self.assertEqual(STAGES, (Stage.ALIGN_YAW, Stage.ASCEND, Stage.TRANSIT,
                                  Stage.DESCEND, Stage.FINAL_TRANSIT))
        for stage in STAGES:
            self.assertIs(state.stage, stage)
            self.assertIs(state.status, ReviewStatus.WAITING_CONFIRMATION)
            with self.assertRaises(ValueError):
                state.record_complete(stage)
            state = state.confirm(stage)
            self.assertIs(state.status, ReviewStatus.REVIEWING)
            state = state.record_complete(stage)
        self.assertTrue(state.terminal)
        self.assertIs(state.status, ReviewStatus.REHEARSAL_COMPLETE)

    def test_skip_and_duplicate_events_rejected(self):
        initial = SequenceReview()
        with self.assertRaises(ValueError):
            initial.confirm(Stage.ASCEND)
        running = initial.confirm(Stage.ALIGN_YAW)
        with self.assertRaises(ValueError):
            running.confirm(Stage.ALIGN_YAW)
        with self.assertRaises(ValueError):
            running.record_complete(Stage.ASCEND)
        waiting = running.record_complete(Stage.ALIGN_YAW)
        with self.assertRaises(ValueError):
            waiting.record_complete(Stage.ALIGN_YAW)
        self.assertIs(initial.status, ReviewStatus.WAITING_CONFIRMATION)

    def test_stop_and_fault_latch_at_every_stage(self):
        state = SequenceReview()
        for stage in STAGES:
            for candidate in (state, state.confirm(stage)):
                for terminal, status in ((candidate.stop(), ReviewStatus.STOPPED),
                                         (candidate.fault(), ReviewStatus.FAULT)):
                    self.assertTrue(terminal.terminal)
                    self.assertIs(terminal.stage, stage)
                    self.assertIs(terminal.status, status)
                    with self.assertRaises(ValueError):
                        terminal.confirm(stage)
                    with self.assertRaises(ValueError):
                        terminal.record_complete(stage)
                    self.assertIs(terminal.stop(), terminal)
                    self.assertIs(terminal.fault(), terminal)
            state = state.confirm(stage).record_complete(stage)

    def test_invalid_state_rejected(self):
        for args in (("ALIGN_YAW",ReviewStatus.REVIEWING),
                     (Stage.ALIGN_YAW,"REVIEWING"),
                     (Stage.ALIGN_YAW,ReviewStatus.REHEARSAL_COMPLETE)):
            with self.assertRaises(ValueError):
                SequenceReview(*args)

    def test_completed_rehearsal_cannot_restart(self):
        state = SequenceReview()
        for stage in STAGES:
            state = state.confirm(stage).record_complete(stage)
        with self.assertRaises(ValueError):
            state.confirm(Stage.ALIGN_YAW)
        with self.assertRaises(ValueError):
            state.record_complete(Stage.FINAL_TRANSIT)



class MixedSequenceReviewTests(unittest.TestCase):
    def test_variable_length_and_manual_confirmation(self):
        for count in (0, 1, 6):
            stages = ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND") + tuple(
                f"P{i+1}" for i in range(count))
            state = MixedSequenceReview(count)
            self.assertIsNone(state.active_stage)
            self.assertIsNone(state.reference_mode)
            self.assertEqual(state.stage_count, len(stages))
            for i, stage in enumerate(stages):
                self.assertEqual(state.next_stage, stage)
                running = state.confirm(stage)
                self.assertEqual(running.active_stage, stage)
                self.assertIsNone(running.next_stage)
                self.assertIs(running.status, MixedReviewStatus.REVIEWING)
                state = running.record_mock_arrival(stage)
                self.assertEqual(state.active_stage, stage)
                self.assertEqual(state.reference_mode, running.reference_mode)
                self.assertIs(state.status, MixedReviewStatus.FINAL_HOLD
                              if i == len(stages)-1 else MixedReviewStatus.HOLDING)
            self.assertIsNone(state.next_stage)

    def test_waiting_retains_active_reference(self):
        state = MixedSequenceReview(2)
        stages = ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND", "P1", "P2")
        modes = ("ALIGN_YAW", "ASCEND", "TRANSIT", "RELATIVE_XYZ",
                 "RELATIVE_XYZ", "RELATIVE_XYZ")
        for stage, mode in zip(stages, modes):
            state = state.confirm(stage).record_mock_arrival(stage)
            self.assertEqual(state.active_stage, stage)
            self.assertEqual(state.reference_mode, mode)
            # Repeated reads do not select the pending next stage.
            for _ in range(10):
                self.assertEqual(state.active_stage, stage)
                self.assertEqual(state.reference_mode, mode)

    def test_skip_duplicate_and_unsolicited_events(self):
        start = MixedSequenceReview(2)
        for wrong in (None, "ASCEND", "P1"):
            with self.assertRaises(ValueError):
                start.confirm(wrong)
        with self.assertRaises(ValueError):
            start.record_mock_arrival("ALIGN_YAW")
        running = start.confirm("ALIGN_YAW")
        for wrong in ("ALIGN_YAW", "ASCEND", None):
            with self.assertRaises(ValueError):
                running.confirm(wrong)
        with self.assertRaises(ValueError):
            running.record_mock_arrival("ASCEND")
        held = running.record_mock_arrival("ALIGN_YAW")
        for wrong in ("ALIGN_YAW", "TRANSIT", "P2"):
            with self.assertRaises(ValueError):
                held.confirm(wrong)
        with self.assertRaises(ValueError):
            held.record_mock_arrival("ALIGN_YAW")
        self.assertEqual(held.next_stage, "ASCEND")

    def test_stop_and_fault_latch_during_every_state(self):
        state = MixedSequenceReview(2)
        candidates = [state]
        for stage in ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND", "P1", "P2"):
            running = state.confirm(stage)
            state = running.record_mock_arrival(stage)
            candidates.extend((running, state))
        for candidate in candidates:
            for terminal, status in ((candidate.stop(), MixedReviewStatus.STOPPED),
                                     (candidate.fault(), MixedReviewStatus.FAULT)):
                self.assertTrue(terminal.terminal)
                self.assertIs(terminal.status, status)
                self.assertEqual(terminal.active_stage, candidate.active_stage)
                self.assertIsNone(terminal.next_stage)
                self.assertIsNone(terminal.reference_mode)
                with self.assertRaises(ValueError):
                    terminal.confirm(candidate.next_stage)
                with self.assertRaises(ValueError):
                    terminal.record_mock_arrival(candidate.active_stage)
                self.assertIs(terminal.stop(), terminal)
                self.assertIs(terminal.fault(), terminal)

    def test_final_hold_requires_no_automatic_handover(self):
        state = MixedSequenceReview(0)
        for stage in ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND"):
            state = state.confirm(stage).record_mock_arrival(stage)
        self.assertIs(state.status, MixedReviewStatus.FINAL_HOLD)
        self.assertFalse(state.terminal)
        self.assertEqual(state.reference_mode, "RELATIVE_XYZ")
        for wrong in (None, "P1", "ALIGN_YAW"):
            with self.assertRaises(ValueError):
                state.confirm(wrong)
        with self.assertRaises(ValueError):
            state.record_mock_arrival("DESCEND")
        self.assertTrue(state.stop().terminal)

    def test_invalid_mixed_state_rejected(self):
        for count in (-1, True, 2.5):
            with self.assertRaises(ValueError):
                MixedSequenceReview(count)
        for index, status in (
            (0, MixedReviewStatus.WAITING_START),
            (-1, MixedReviewStatus.REVIEWING),
            (3, MixedReviewStatus.HOLDING),
            (2, MixedReviewStatus.FINAL_HOLD),
            (4, MixedReviewStatus.REVIEWING),
            (True, MixedReviewStatus.REVIEWING),
            (-1, "WAITING_START"),
        ):
            with self.assertRaises(ValueError):
                MixedSequenceReview(0, index, status)


if __name__ == "__main__":
    unittest.main(verbosity=2)
