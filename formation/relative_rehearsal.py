"""In-memory rehearsal adapter. No navigator, network or aircraft commands."""
from enum import Enum
import math
from localization.diagnostics import DiagnosticReport
from localization.models import finite_number
from state.yaw_state import yaw_error

from .relative_preview import IllustrativePose, illustrate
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
        self._leader_reference = leader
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

    def inspect_leader(self, pose, diagnostic, *, position_limit_m, yaw_limit_rad):
        """Explicit synthetic review event, not a runtime interlock."""
        if self._review.terminal:
            return self._review
        ref = self._leader_reference
        reason = None
        if (not finite_number(position_limit_m) or position_limit_m <= 0
                or not finite_number(yaw_limit_rad) or not 0 < yaw_limit_rad <= math.pi):
            reason = "REFERENCE_POLICY_INVALID"
        elif not isinstance(pose, IllustrativePose):
            reason = "REFERENCE_POSE_MISSING_OR_INVALID"
        elif (pose.vehicle_id, pose.frame_id) != (ref.vehicle_id, ref.frame_id):
            reason = "REFERENCE_IDENTITY_MISMATCH"
        elif (not isinstance(diagnostic, DiagnosticReport)
              or diagnostic.status != "NO_ANOMALY_UNVERIFIED"
              or diagnostic.reasons
              or type(diagnostic.observation_age_ns) is not int
              or diagnostic.observation_age_ns < 0):
            reason = "REFERENCE_DIAGNOSTIC_FAULT"
        elif math.dist(pose.position_m.as_tuple(), ref.position_m.as_tuple()) > position_limit_m:
            reason = "REFERENCE_POSITION_CHANGED"
        elif abs(yaw_error(pose.yaw_rad, ref.yaw_rad)) > yaw_limit_rad:
            reason = "REFERENCE_YAW_CHANGED"
        if reason is not None:
            self._review = self._review.fault()
            self._termination = reason
        return self._review
