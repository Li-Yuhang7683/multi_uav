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
