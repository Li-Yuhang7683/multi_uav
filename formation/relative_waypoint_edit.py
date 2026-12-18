"""Pure, optimistic edit of the next relative waypoint after an arrived stage.

No transport or flight authorization. Call on the navigation owner thread;
UI requests carry the observed stage and revision, not a mutable plan.
"""
from dataclasses import dataclass, replace
from formation.relative_sequence import MixedSequenceReview, MixedReviewStatus
from formation.relative_task import MixedReviewPlan, RelativeWaypoint


@dataclass(frozen=True)
class WaypointEdit:
    action: str
    point: RelativeWaypoint
    expected_stage: str
    expected_revision: int

    def __post_init__(self):
        if self.action not in ("insert_next", "replace_next"):
            raise ValueError("Invalid waypoint edit action")
        if not isinstance(self.point, RelativeWaypoint):
            raise ValueError("Expected relative waypoint")
        if not isinstance(self.expected_stage, str):
            raise ValueError("Expected active stage")
        if type(self.expected_revision) is not int or self.expected_revision < 0:
            raise ValueError("Invalid waypoint revision")


@dataclass(frozen=True)
class WaypointEditResult:
    accepted: bool
    revision: int
    reason: str = ""


def edit_next_waypoint(plan, sequence, revision, request, *, within):
    """Return new immutable plan and sequence; never advance the current stage.

    Only the next future waypoint may be inserted/replaced. At FINAL_HOLD,
    insertion creates a new pending stage. Existing completed/active points
    and initial four stages cannot be modified.
    """
    if not isinstance(request, WaypointEdit):
        raise ValueError("Invalid waypoint edit request")
    if not isinstance(plan, MixedReviewPlan) or not isinstance(sequence, MixedSequenceReview):
        raise ValueError("Invalid mission state")
    if sequence.waypoint_count != len(plan.waypoints):
        raise ValueError("Inconsistent mission waypoint count")
    if request.expected_revision != revision or request.expected_stage != sequence.active_stage:
        raise ValueError("STALE_WAYPOINT_EDIT")
    if (within is not True or sequence.status not in
            (MixedReviewStatus.HOLDING, MixedReviewStatus.FINAL_HOLD)):
        raise ValueError("EDIT_REQUIRES_MEASURED_HOLD")
    prefix_count = sequence.stage_count - sequence.waypoint_count
    index = sequence.active_index + 1 - prefix_count
    if index < 0:
        raise ValueError("EDIT_REQUIRES_DESCEND_OR_LATER")
    if request.action == "replace_next":
        if index >= len(plan.waypoints):
            raise ValueError("NO_NEXT_WAYPOINT")
        points = plan.waypoints[:index] + (request.point,) + plan.waypoints[index+1:]
    else:
        points = plan.waypoints[:index] + (request.point,) + plan.waypoints[index:]
    return (replace(plan, waypoints=points),
            MixedSequenceReview(len(points), sequence.active_index, MixedReviewStatus.HOLDING))
