"""Offline rehearsal of the operator-supervised sequence.

No telemetry, setpoints, mode commands, authorization or runtime control.
Events are rehearsal annotations, not proof of aircraft state.
"""
from dataclasses import dataclass
from enum import Enum


class Stage(Enum):
    ALIGN_YAW = "ALIGN_YAW"
    ASCEND = "ASCEND"
    TRANSIT = "TRANSIT"
    DESCEND = "DESCEND"
    FINAL_TRANSIT = "FINAL_TRANSIT"


STAGES = tuple(Stage)


class ReviewStatus(Enum):
    WAITING_CONFIRMATION = "WAITING_CONFIRMATION"
    REVIEWING = "REVIEWING"
    REHEARSAL_COMPLETE = "REHEARSAL_COMPLETE"
    STOPPED = "STOPPED"
    FAULT = "FAULT"


@dataclass(frozen=True)
class SequenceReview:
    stage: Stage = Stage.ALIGN_YAW
    status: ReviewStatus = ReviewStatus.WAITING_CONFIRMATION

    def __post_init__(self):
        if not isinstance(self.stage, Stage) or not isinstance(self.status, ReviewStatus):
            raise ValueError("Invalid review state")
        if self.status is ReviewStatus.REHEARSAL_COMPLETE and self.stage is not STAGES[-1]:
            raise ValueError("Incomplete sequence")

    @property
    def terminal(self):
        return self.status in (ReviewStatus.REHEARSAL_COMPLETE,
                               ReviewStatus.STOPPED, ReviewStatus.FAULT)

    def confirm(self, expected_stage):
        if (self.status is not ReviewStatus.WAITING_CONFIRMATION
                or expected_stage is not self.stage):
            raise ValueError("Unexpected stage confirmation")
        return SequenceReview(self.stage, ReviewStatus.REVIEWING)

    def record_complete(self, expected_stage):
        if self.status is not ReviewStatus.REVIEWING or expected_stage is not self.stage:
            raise ValueError("Unexpected stage completion")
        index = STAGES.index(self.stage)
        if index == len(STAGES)-1:
            return SequenceReview(self.stage, ReviewStatus.REHEARSAL_COMPLETE)
        return SequenceReview(STAGES[index+1], ReviewStatus.WAITING_CONFIRMATION)

    def stop(self):
        if self.terminal:
            return self
        return SequenceReview(self.stage, ReviewStatus.STOPPED)

    def fault(self):
        if self.terminal:
            return self
        return SequenceReview(self.stage, ReviewStatus.FAULT)


class MixedReviewStatus(Enum):
    WAITING_START = "WAITING_START"
    REVIEWING = "REVIEWING"
    HOLDING = "HOLDING"
    FINAL_HOLD = "FINAL_HOLD"
    STOPPED = "STOPPED"
    FAULT = "FAULT"


_MIXED_PREFIX = ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND")


@dataclass(frozen=True)
class MixedSequenceReview:
    """Pure manual sequence review for mixed-reference stages.

    One initial prefix and zero or more subsequent relative waypoints.
    Events are synthetic annotations, not measurements or flight authorization.
    Arrival does not select the next reference. No acquisition, motion,
    safety supervision, command ownership or actual handover is implemented.
    """
    waypoint_count: int
    active_index: int = -1
    status: MixedReviewStatus = MixedReviewStatus.WAITING_START

    def __post_init__(self):
        if type(self.waypoint_count) is not int or self.waypoint_count < 0:
            raise ValueError("Invalid subsequent waypoint count")
        if (type(self.active_index) is not int
                or not -1 <= self.active_index < self.stage_count
                or not isinstance(self.status, MixedReviewStatus)):
            raise ValueError("Invalid mixed review state")
        if self.status is MixedReviewStatus.WAITING_START:
            valid = self.active_index == -1
        elif self.status is MixedReviewStatus.REVIEWING:
            valid = self.active_index >= 0
        elif self.status is MixedReviewStatus.HOLDING:
            valid = 0 <= self.active_index < self.stage_count - 1
        elif self.status is MixedReviewStatus.FINAL_HOLD:
            valid = self.active_index == self.stage_count - 1
        else:
            valid = True
        if not valid:
            raise ValueError("Inconsistent mixed review state")

    @property
    def stage_count(self):
        return len(_MIXED_PREFIX) + self.waypoint_count

    def _label(self, index):
        if not 0 <= index < self.stage_count:
            return None
        if index < len(_MIXED_PREFIX):
            return _MIXED_PREFIX[index]
        return f"P{index - len(_MIXED_PREFIX) + 1}"

    @property
    def active_stage(self):
        """Historical active label, including after termination."""
        return self._label(self.active_index)

    @property
    def next_stage(self):
        if self.status in (MixedReviewStatus.WAITING_START, MixedReviewStatus.HOLDING):
            return self._label(self.active_index + 1)
        return None

    @property
    def terminal(self):
        return self.status in (MixedReviewStatus.STOPPED, MixedReviewStatus.FAULT)

    @property
    def reference_mode(self):
        """Display-only current reference; never advance or authorize control."""
        if self.status not in (MixedReviewStatus.REVIEWING,
                               MixedReviewStatus.HOLDING,
                               MixedReviewStatus.FINAL_HOLD):
            return None
        if self.active_index < 3:
            return self.active_stage
        return "RELATIVE_XYZ"

    def confirm(self, expected_stage):
        if (not isinstance(expected_stage, str)
                or self.next_stage is None or expected_stage != self.next_stage):
            raise ValueError("Unexpected mixed stage confirmation")
        return MixedSequenceReview(self.waypoint_count, self.active_index + 1,
                                   MixedReviewStatus.REVIEWING)

    def record_mock_arrival(self, expected_stage):
        if (self.status is not MixedReviewStatus.REVIEWING
                or not isinstance(expected_stage, str)
                or expected_stage != self.active_stage):
            raise ValueError("Unexpected synthetic arrival")
        status = (MixedReviewStatus.FINAL_HOLD
                  if self.active_index == self.stage_count - 1
                  else MixedReviewStatus.HOLDING)
        return MixedSequenceReview(self.waypoint_count, self.active_index, status)

    def stop(self):
        if self.terminal:
            return self
        return MixedSequenceReview(self.waypoint_count, self.active_index,
                                   MixedReviewStatus.STOPPED)

    def fault(self):
        if self.terminal:
            return self
        return MixedSequenceReview(self.waypoint_count, self.active_index,
                                   MixedReviewStatus.FAULT)
