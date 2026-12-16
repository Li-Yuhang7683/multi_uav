"""In-memory rehearsal adapter. No navigator, network or aircraft commands."""
from enum import Enum

from .relative_preview import illustrate
from .relative_sequence import SequenceReview, ReviewStatus


class MockOutcome(Enum):
    ARRIVED = "ARRIVED"
    FAILED = "FAILED"
    MODE_EXIT = "MODE_EXIT"


class OfflineRehearsal:
    """Connect static illustrations to manual review events, not real feedback.

    Single-threaded, one rehearsal instance. The supplied outcomes are
    synthetic annotations and cannot establish actual arrival or takeover.
    """

    def __init__(self, task, leader, follower, localization, registry):
        self._illustrations = illustrate(task,leader,follower,localization,registry)
        self._review = SequenceReview()
        self._completed = ()
        self._termination = None

    @property
    def review(self):
        return self._review

    @property
    def completed(self):
        return self._completed

    @property
    def termination(self):
        return self._termination

    def confirm(self, stage):
        """Confirm one stage for offline review and return its display record."""
        next_review = self._review.confirm(stage)
        record = next(p for p in self._illustrations if p.stage is stage)
        self._review = next_review
        return record

    def record_mock_outcome(self, stage, outcome):
        if not isinstance(outcome,MockOutcome):
            raise ValueError("Expected synthetic outcome")
        if self._review.status is not ReviewStatus.REVIEWING or self._review.stage is not stage:
            raise ValueError("No matching active rehearsal stage")
        if outcome is MockOutcome.ARRIVED:
            self._review = self._review.record_complete(stage)
            self._completed += (stage,)
        elif outcome is MockOutcome.MODE_EXIT:
            self._review = self._review.stop()
            self._termination = outcome.value
        else:
            self._review = self._review.fault()
            self._termination = outcome.value
        return self._review

    def stop(self):
        if not self._review.terminal:
            self._review = self._review.stop()
            self._termination = "OPERATOR_STOP"
        return self._review
