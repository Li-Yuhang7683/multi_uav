"""In-memory rehearsal adapter. No navigator, network or aircraft commands."""
from dataclasses import dataclass
from enum import Enum
import math
from localization.diagnostics import DiagnosticReport
from localization.models import finite_number
from state.yaw_state import yaw_error, world_to_local_yaw
from state.coordinate_transform import CoordinateTransform
from controller.flight_feedback import FlightFeedback
from controller.setpoint_streamer import SetpointStreamer

from .relative_preview import IllustrativePose, illustrate, illustrate_reference
from .relative_sequence import SequenceReview, ReviewStatus, MixedSequenceReview
from .relative_task import MixedReviewPlan, HorizontalOffset
from .relative_tolerance import within_arrival_tolerance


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


class MixedReferenceRehearsal:
    """In-memory display adapter, not a mission runtime.

    Entry, leader and transit-start follower poses are explicit synthetic
    inputs. The transit height is captured at confirmation, not at the
    earlier ascent-arrival annotation. No timers,
    transport, mode ownership, control, path checks or readiness determination.
    """

    def __init__(self, plan, entry, localization, registry):
        if not isinstance(plan, MixedReviewPlan):
            raise ValueError("Expected mixed review plan")
        plan.validate_references(localization, registry)
        if (not isinstance(entry, IllustrativePose)
                or (entry.vehicle_id, entry.frame_id) !=
                   (plan.follower_vehicle_id, plan.frame_id)):
            raise ValueError("Entry identity/frame mismatch")
        self._plan = plan
        self._entry = entry
        self._review = MixedSequenceReview(len(plan.waypoints))
        self._held_world_height_m = None

    @property
    def review(self):
        return self._review

    @property
    def held_world_height_m(self):
        return self._held_world_height_m

    def confirm(self, expected_stage, *, transit_follower=None):
        next_review = self._review.confirm(expected_stage)
        if expected_stage == "TRANSIT":
            if (not isinstance(transit_follower, IllustrativePose)
                    or (transit_follower.vehicle_id, transit_follower.frame_id) !=
                       (self._plan.follower_vehicle_id, self._plan.frame_id)):
                raise ValueError("Explicit synthetic transit-start follower pose required")
            self._held_world_height_m = transit_follower.position_m.z
        elif transit_follower is not None:
            raise ValueError("Unexpected synthetic transit-start pose")
        self._review = next_review
        return self._review

    def record_mock_arrival(self, expected_stage):
        self._review = self._review.record_mock_arrival(expected_stage)
        return self._review

    def preview(self, leader):
        """Recompute only the selected display reference; never select next stage."""
        mode = self._review.reference_mode
        if self._review.terminal:
            return None
        plan = self._plan
        if (not isinstance(leader, IllustrativePose)
                or (leader.vehicle_id, leader.frame_id) !=
                   (plan.leader_vehicle_id, plan.frame_id)):
            self.fault()
            raise ValueError("Leader illustration identity/frame mismatch")
        if mode is None:
            return None
        kwargs = dict(mode=mode, relative_yaw_deg=plan.relative_yaw_deg)
        if mode == "ASCEND":
            kwargs["relative_height_m"] = plan.upper_height_m
        elif mode == "TRANSIT":
            kwargs["horizontal"] = plan.first_horizontal
            kwargs["held_world_height_m"] = self._held_world_height_m
        elif mode == "RELATIVE_XYZ":
            if self._review.active_stage == "DESCEND":
                kwargs["horizontal"] = plan.descent_xy
                kwargs["relative_height_m"] = plan.lower_height_m
            else:
                point = plan.waypoints[int(self._review.active_stage[1:]) - 1]
                kwargs["horizontal"] = HorizontalOffset(point.forward_m, point.left_m)
                kwargs["relative_height_m"] = point.up_m
                kwargs["relative_yaw_deg"] = point.relative_yaw_deg
        try:
            return illustrate_reference(leader, self._entry, **kwargs)
        except ValueError:
            self.fault()
            raise

    def stop(self):
        self._review = self._review.stop()
        return self._review

    def fault(self):
        self._review = self._review.fault()
        return self._review


class EntryReviewPhase(Enum):
    WAIT_POSITION = "WAIT_POSITION"
    WAIT_PRESTREAM_REVIEW = "WAIT_PRESTREAM_REVIEW"
    WAIT_OFFBOARD = "WAIT_OFFBOARD"
    CAPTURED = "CAPTURED"
    STOPPED = "STOPPED"
    FAULT = "FAULT"


class EntryCaptureReview:
    """Synthetic review of entry capture, not an Offboard controller.

    Only the supplied follower pose at the first observed Offboard feedback
    is recorded. The prestream annotation is hypothetical, not evidence
    that a real setpoint stream exists. No timestamps, transport, actual
    mode changes, command authority, or runtime loss handling are provided.
    """

    def __init__(self, plan, localization, registry):
        if not isinstance(plan, MixedReviewPlan):
            raise ValueError("Expected mixed review plan")
        plan.validate_references(localization, registry)
        self._plan = plan
        self._phase = EntryReviewPhase.WAIT_POSITION
        self._entry = None
        self._reason = None

    @property
    def phase(self):
        return self._phase

    @property
    def entry(self):
        """Historical display-only entry pose, retained after termination."""
        return self._entry

    @property
    def reason(self):
        return self._reason

    @property
    def terminal(self):
        return self._phase in (EntryReviewPhase.STOPPED, EntryReviewPhase.FAULT)

    def _end(self, phase, reason):
        if not self.terminal:
            self._phase = phase
            self._reason = reason
        return self._phase

    def stop(self):
        return self._end(EntryReviewPhase.STOPPED, "OPERATOR_STOP")

    def mark_mock_prestream_ready(self):
        if self._phase is not EntryReviewPhase.WAIT_PRESTREAM_REVIEW:
            raise ValueError("No Position observation awaiting synthetic prestream")
        self._phase = EntryReviewPhase.WAIT_OFFBOARD
        return self._phase

    def observe(self, follower, feedback):
        if self.terminal:
            return self._phase
        if (not isinstance(feedback, FlightFeedback)
                or feedback.heartbeat_fresh is not True
                or feedback.landed_state_fresh is not True
                or feedback.armed is not True
                or feedback.airborne is not True
                or type(feedback.offboard) is not bool
                or type(feedback.main_mode) is not int
                or feedback.offboard != (feedback.main_mode == 6)):
            return self._end(EntryReviewPhase.FAULT, "MOCK_FEEDBACK_INVALID")
        if (not isinstance(follower, IllustrativePose)
                or (follower.vehicle_id, follower.frame_id) !=
                   (self._plan.follower_vehicle_id, self._plan.frame_id)):
            return self._end(EntryReviewPhase.FAULT, "MOCK_ENTRY_REFERENCE_INVALID")

        if self._phase is EntryReviewPhase.CAPTURED:
            if not feedback.offboard:
                return self._end(EntryReviewPhase.STOPPED, "MODE_EXIT")
            return self._phase

        if feedback.offboard:
            if self._phase is not EntryReviewPhase.WAIT_OFFBOARD:
                return self._end(EntryReviewPhase.FAULT, "UNEXPECTED_OFFBOARD")
            self._entry = follower
            self._phase = EntryReviewPhase.CAPTURED
        elif feedback.main_mode != 3:
            return self._end(EntryReviewPhase.FAULT, "INITIAL_POSITION_REQUIRED")
        elif self._phase is EntryReviewPhase.WAIT_POSITION:
            self._phase = EntryReviewPhase.WAIT_PRESTREAM_REVIEW
        return self._phase


@dataclass(frozen=True)
class RelativeArrivalReview:
    """Instantaneous display-only pose error, not a stable arrival event."""
    stage: str
    horizontal_error_m: float
    vertical_error_m: float
    yaw_error_rad: float
    within_tolerance: bool


class RelativeSessionRehearsal:
    """Compose existing entry and mixed-reference reviews in one offline session.

    All poses, flight feedback and arrival/prestream events are synthetic.
    No real control ownership, acquisition, timers, transport or setpoints.
    A stopped or faulted session cannot resume. Historical entry and review
    remain readable, but never provide further previews after termination.
    """

    def __init__(self, plan, localization, registry):
        self._capture = EntryCaptureReview(plan, localization, registry)
        self._plan = plan
        self._localization = localization
        self._registry = registry
        self._mission = None

    @property
    def phase(self):
        return self._capture.phase

    @property
    def entry(self):
        return self._capture.entry

    @property
    def reason(self):
        return self._capture.reason

    @property
    def terminal(self):
        return self._capture.terminal

    @property
    def review(self):
        return None if self._mission is None else self._mission.review

    def _sync_termination(self):
        if self._mission is not None:
            if self.phase is EntryReviewPhase.STOPPED:
                self._mission.stop()
            elif self.phase is EntryReviewPhase.FAULT:
                self._mission.fault()

    def observe_follower(self, pose, feedback):
        phase = self._capture.observe(pose, feedback)
        if phase is EntryReviewPhase.CAPTURED and self._mission is None:
            try:
                self._mission = MixedReferenceRehearsal(
                    self._plan, self.entry, self._localization, self._registry)
            except ValueError:
                self._capture._end(EntryReviewPhase.FAULT, "MOCK_MISSION_INIT_FAILED")
                raise
        self._sync_termination()
        return self.phase

    def mark_mock_prestream_ready(self):
        return self._capture.mark_mock_prestream_ready()

    def _require_mission(self):
        if self.phase is not EntryReviewPhase.CAPTURED or self._mission is None:
            raise ValueError("No active synthetic relative session")
        return self._mission

    def confirm(self, expected_stage, *, transit_follower=None):
        return self._require_mission().confirm(
            expected_stage, transit_follower=transit_follower)

    def record_mock_arrival(self, expected_stage):
        return self._require_mission().record_mock_arrival(expected_stage)

    def preview(self, leader):
        if self.phase is not EntryReviewPhase.CAPTURED:
            return None
        mission = self._require_mission()
        try:
            return mission.preview(leader)
        except ValueError:
            self._capture._end(EntryReviewPhase.FAULT, "MOCK_LEADER_REFERENCE_INVALID")
            self._sync_termination()
            raise

    def preview_local(self, leader, *, follower_transform):
        """Convert the active illustrative reference for offline interface checks.

        Caller supplies the synthetic follower transform, not the leader's.
        The return value is not a validated, authorized or smoothed setpoint.
        No sender, scheduling or actual transform activation is performed.
        """
        if not isinstance(follower_transform, CoordinateTransform):
            raise ValueError("Expected illustrative follower transform")
        target = self.preview(leader)
        if target is None:
            return None
        local = follower_transform.world_to_local_position(target.world_position_m)
        yaw = world_to_local_yaw(follower_transform, target.world_yaw_rad)
        if not all(finite_number(v) for v in (*local.as_tuple(), yaw)):
            raise ValueError("Invalid illustrative local reference")
        return local, yaw

    def inspect_arrival(self, leader, follower, *, horizontal_tolerance_m,
                        vertical_tolerance_m, yaw_tolerance_rad):
        """Compare supplied synthetic poses against the current moving reference.

        Explicit test tolerances only. No speed/settling claim, no timestamps,
        no implicit arrival annotation or advancement, no flight authorization.
        """
        if (self.phase is not EntryReviewPhase.CAPTURED
                or self.review.reference_mode is None):
            return None
        for value in (horizontal_tolerance_m, vertical_tolerance_m, yaw_tolerance_rad):
            if not finite_number(value) or value <= 0:
                raise ValueError("Invalid illustrative arrival tolerance")
        if yaw_tolerance_rad > math.pi:
            raise ValueError("Invalid illustrative yaw tolerance")
        if (not isinstance(follower, IllustrativePose)
                or (follower.vehicle_id, follower.frame_id) !=
                   (self._plan.follower_vehicle_id, self._plan.frame_id)):
            raise ValueError("Follower illustration identity/frame mismatch")
        target = self.preview(leader)
        actual, desired = follower.position_m, target.world_position_m
        horizontal = math.hypot(actual.x-desired.x, actual.y-desired.y)
        vertical = abs(actual.z-desired.z)
        heading = yaw_error(target.world_yaw_rad, follower.yaw_rad)
        if not all(math.isfinite(v) for v in (horizontal, vertical, heading)):
            raise ValueError("Invalid illustrative pose error")
        return RelativeArrivalReview(
            self.review.active_stage, horizontal, vertical, heading,
            within_arrival_tolerance(horizontal, vertical, heading,
                                     xy_tolerance_m=horizontal_tolerance_m,
                                     z_tolerance_m=vertical_tolerance_m,
                                     yaw_tolerance_rad=yaw_tolerance_rad))

    def fault(self, reason):
        self._capture._end(EntryReviewPhase.FAULT, reason)
        self._sync_termination()
        return self.phase

    def stop(self):
        self._capture.stop()
        self._sync_termination()
        return self.phase


class RelativeStreamRehearsal:
    """Single memory-only integration harness, not a flight controller.

    Owns the existing synthetic session and the actual scheduling primitive.
    The only sender is an internal list recorder. All inputs and clock values
    are synthetic, including the injected send result. No live transport,
    flight authorization, feedback acquisition or reference shaping.
    """

    def __init__(self, plan, localization, registry, *, follower_transform):
        if not isinstance(follower_transform, CoordinateTransform):
            raise ValueError("Expected illustrative follower transform")
        self._session = RelativeSessionRehearsal(plan, localization, registry)
        self._transform = follower_transform
        self._records = []
        self._now_ns = None
        self._mock_tx_ok = True
        self._streamer = SetpointStreamer(self._record)

    def _record(self, x, y, z, *, yaw):
        if not self._mock_tx_ok:
            return False
        self._records.append((self._now_ns, x, y, z, yaw))
        return True

    @property
    def records(self):
        return tuple(self._records)

    @property
    def phase(self):
        return self._session.phase

    @property
    def entry(self):
        return self._session.entry

    @property
    def review(self):
        return self._session.review

    @property
    def reason(self):
        return self._session.reason

    @property
    def terminal(self):
        return self._session.terminal

    def statistics(self):
        return self._streamer.get_statistics()

    def stop(self):
        self._session.stop()
        self._streamer.stop()
        return self.phase

    def _fault(self, reason):
        self._session.fault(reason)
        self._streamer.stop()
        return False

    def confirm(self, expected_stage, *, transit_follower=None):
        return self._session.confirm(
            expected_stage, transit_follower=transit_follower)

    def record_mock_arrival(self, expected_stage):
        return self._session.record_mock_arrival(expected_stage)

    def _local_pose(self, pose):
        return (self._transform.world_to_local_position(pose.position_m),
                world_to_local_yaw(self._transform, pose.yaw_rad))

    def tick(self, leader, follower, feedback, *, now_ns, mock_tx_ok=True):
        """One synthetic observation, at most one successful memory record."""
        if self.terminal:
            return False
        if (type(now_ns) is not int or now_ns < 0
                or (self._now_ns is not None and now_ns < self._now_ns)):
            return self._fault("MOCK_CLOCK_INVALID")
        if type(mock_tx_ok) is not bool:
            return self._fault("MOCK_TX_INPUT_INVALID")
        self._now_ns = now_ns
        self._mock_tx_ok = mock_tx_ok

        # Do not capture entry after an expired prestream.
        if (self.phase is EntryReviewPhase.WAIT_OFFBOARD
                and not self._streamer.prestream_confirmed(now_ns)):
            return self._fault("MOCK_PRESTREAM_LOST")
        try:
            self._session.observe_follower(follower, feedback)
            if self.terminal:
                self._streamer.stop()
                return False
            if not self._streamer.started:
                self._streamer.start(now_ns)
            if self.phase is EntryReviewPhase.CAPTURED:
                reference = self._session.preview_local(
                    leader, follower_transform=self._transform)
                if reference is None:
                    reference = self._local_pose(self.entry)
            else:
                # Preview only: follow the supplied Position observation
                # until confirmed Offboard; do not latch an early entry pose.
                reference = self._local_pose(follower)
            pos, yaw = reference
            sent = self._streamer.tick(pos, now_ns=now_ns, yaw=yaw)
            if self._streamer.failed:
                return self._fault(self._streamer.reason)
            if (self.phase is EntryReviewPhase.WAIT_PRESTREAM_REVIEW
                    and self._streamer.prestream_confirmed(now_ns)):
                self._session.mark_mock_prestream_ready()
            return sent
        except (ValueError, RuntimeError, OverflowError):
            return self._fault("MOCK_REFERENCE_OR_SESSION_ERROR")
