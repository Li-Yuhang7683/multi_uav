"""Pure sequence transitions for operator-supervised and automatic progression.

No telemetry, setpoints, mode commands, authorization or runtime control.
Events are rehearsal annotations, not proof of aircraft state.
"""
from dataclasses import dataclass, replace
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
class WaypointSequence:
    """Arrival and selection are distinct events, even in automatic rehearsal."""
    prefix = ()
    waypoint_count: int
    active_index: int = -1
    status: MixedReviewStatus = MixedReviewStatus.WAITING_START

    def __post_init__(self):
        if (type(self.waypoint_count) is not int or self.waypoint_count < 0
                or self.stage_count == 0):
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
        return len(self.prefix) + self.waypoint_count

    @property
    def at_last(self):
        return self.active_index == self.stage_count - 1

    def _label(self, index):
        if not 0 <= index < self.stage_count:
            return None
        if index < len(self.prefix):
            return self.prefix[index]
        return f"P{index - len(self.prefix) + 1}"

    @property
    def labels(self):
        return tuple(self._label(i) for i in range(self.stage_count))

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
        if self.active_stage in ("ALIGN_YAW", "ASCEND", "TRANSIT"):
            return self.active_stage
        return "RELATIVE_XYZ"

    def confirm(self, expected_stage):
        if (not isinstance(expected_stage, str)
                or self.next_stage is None or expected_stage != self.next_stage):
            raise ValueError("Unexpected mixed stage confirmation")
        return replace(self, active_index=self.active_index+1, status=MixedReviewStatus.REVIEWING)

    def record_arrival(self, expected_stage):
        if (self.status is not MixedReviewStatus.REVIEWING
                or not isinstance(expected_stage, str)
                or expected_stage != self.active_stage):
            raise ValueError("Unexpected stage arrival")
        status = MixedReviewStatus.FINAL_HOLD if self.at_last else MixedReviewStatus.HOLDING
        return replace(self, status=status)

    def with_waypoint_count(self, count):
        """Edit only the future. A newly exposed final point must qualify again."""
        if self.terminal or type(count) is not int:
            raise ValueError("Invalid waypoint edit")
        status = self.status
        if status is MixedReviewStatus.FINAL_HOLD and count > self.waypoint_count:
            status = MixedReviewStatus.HOLDING
        elif status is MixedReviewStatus.HOLDING and self.active_index == len(self.prefix)+count-1:
            status = MixedReviewStatus.REVIEWING
        return replace(self, waypoint_count=count, status=status)

    def stop(self):
        if self.terminal:
            return self
        return replace(self, status=MixedReviewStatus.STOPPED)

    def fault(self):
        if self.terminal:
            return self
        return replace(self, status=MixedReviewStatus.FAULT)


@dataclass(frozen=True)
class MixedSequenceReview(WaypointSequence):
    """The reviewed four stages followed by zero or more relative waypoints."""
    prefix = _MIXED_PREFIX

    def record_mock_arrival(self, expected_stage):
        """Compatibility entry for discrete, explicitly synthetic reviews."""
        return self.record_arrival(expected_stage)
