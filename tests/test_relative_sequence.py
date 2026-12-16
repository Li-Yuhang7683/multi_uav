"""Offline sequence rehearsal tests; no aircraft connections."""
import unittest

from formation.relative_sequence import Stage, STAGES, ReviewStatus, SequenceReview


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


if __name__ == "__main__":
    unittest.main(verbosity=2)
