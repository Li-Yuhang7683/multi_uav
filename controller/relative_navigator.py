"""Operator-supervised relative target session.

Uses the existing Offboard FSM, streamer and mixed-coordinate arithmetic.
The caller owns validated measurements, authorization and the transport.
No arming, mode command, automatic next waypoint or collision prediction.
"""
import math
from dataclasses import dataclass

from controller.offboard_state_machine import OffboardInputs, OffboardPhase, OffboardStateMachine
from controller.setpoint_streamer import SetpointStreamer
from formation.relative_preview import IllustrativePose, illustrate_reference
from formation.relative_sequence import MixedSequenceReview, MixedReviewStatus
from formation.relative_task import HorizontalOffset, MixedReviewPlan
from localization.models import finite_number
from state.vehicle_state import Vector3
from state.yaw_state import wrap_angle, yaw_error, world_to_local_yaw


TARGET_UPDATE_HZ = 20.0
POINT_STEP_M = 0.05


@dataclass(frozen=True)
class RelativeLimits:
    """Explicit operator inputs; no new default flight parameters."""
    speed_mps: float
    yaw_rate_rad_s: float
    horizontal_tolerance_m: float
    vertical_tolerance_m: float
    yaw_tolerance_rad: float

    def __post_init__(self):
        if not all(finite_number(v) and v > 0 for v in (
            self.speed_mps, self.yaw_rate_rad_s, self.horizontal_tolerance_m,
            self.vertical_tolerance_m, self.yaw_tolerance_rad,
        )) or self.yaw_tolerance_rad > math.pi:
            raise ValueError("Invalid relative reference limits")


class RelativeNavigator:
    """One session; actual feedback supplied by the entry program.

    The reference slew limits position and heading steps, not actual aircraft
    speed or acceleration. It does not certify dynamic feasibility.
    """

    def __init__(self, plan, transform, guard, sender, limits):
        if not isinstance(plan, MixedReviewPlan) or not isinstance(limits, RelativeLimits):
            raise ValueError("Invalid relative navigation configuration")
        self.plan = plan
        self.transform = transform
        self.guard = guard
        self.limits = limits
        self.fsm = OffboardStateMachine()
        self.streamer = SetpointStreamer(sender, frequency_hz=TARGET_UPDATE_HZ)
        self.sequence = MixedSequenceReview(len(plan.waypoints))
        self.entry = None
        self.transit_z = None
        self.reference = None
        self.reference_yaw = None
        # target: latest relative mission destination A.
        # navigation_point: latched short waypoint B, in WORLD_FLU.
        self.target = None
        self.target_yaw = None
        self.navigation_point = None
        self.point_generation = 0
        self.point_sample_ns = None
        self.last_follower_sample_ns = None
        # Reuse explicit arrival tolerances, but prevent a full 5 cm step
        # from being declared reached at its starting position.
        self.point_tolerance_m = min(limits.horizontal_tolerance_m,
                                     limits.vertical_tolerance_m, POINT_STEP_M/2)
        self.last_ns = None
        self.last_reference_ns = None
        self.terminated = False
        self.reason = ""
        self.within = False

    def _poses(self, leader, follower):
        for pose, name in ((leader, self.plan.leader_vehicle_id),
                           (follower, self.plan.follower_vehicle_id)):
            if (not isinstance(pose, IllustrativePose)
                    or (pose.vehicle_id, pose.frame_id) != (name, self.plan.frame_id)):
                raise ValueError("Relative pose identity/frame mismatch")

    def _check_target(self, position):
        check = self.guard.check_target(position, frame="WORLD_FLU")
        if not check.accepted:
            raise ValueError("|".join(check.reasons))

    @staticmethod
    def _valid_feedback(feedback):
        return (feedback.heartbeat_fresh and feedback.landed_state_fresh
                and feedback.armed is True and feedback.airborne is True
                and feedback.offboard in (True, False)
                and feedback.offboard is not None)

    def start(self, leader, follower, feedback, authorization, *,
              now_ns, follower_sample_ns):
        if self.terminated or self.fsm.phase is not OffboardPhase.IDLE:
            raise RuntimeError("Session cannot restart")
        self._poses(leader, follower)
        if (authorization.authorized is not True or not self._valid_feedback(feedback)
                or feedback.main_mode != 3 or feedback.offboard is not False):
            raise RuntimeError("Initial Position authorization required")
        if type(now_ns) is not int or now_ns < 0:
            raise ValueError("Invalid clock")
        if type(follower_sample_ns) is not int or not 0 <= follower_sample_ns <= now_ns:
            raise ValueError("Invalid follower position receive timestamp")
        self.last_follower_sample_ns = follower_sample_ns
        self.point_sample_ns = follower_sample_ns
        self._check_target(follower.position_m)
        self.fsm.start(OffboardInputs(data_ready=True, flight_authorized=True,
            armed=True, airborne=True), now_s=now_ns/1e9)
        self.reference = follower.position_m
        self.navigation_point = follower.position_m
        self.reference_yaw = follower.yaw_rad
        self.last_ns = now_ns
        self.last_reference_ns = now_ns
        self.streamer.start(now_ns)

    def stop(self, reason="OPERATOR_STOP", *, now_ns=None, fault=False):
        if not self.terminated:
            self.terminated = True
            self.reason = reason
            self.sequence = self.sequence.fault() if fault else self.sequence.stop()
            self.streamer.stop()
            self.fsm.abort(reason, now_s=(now_ns/1e9 if now_ns is not None else None))
        return False

    def _desired(self, leader):
        if self.entry is None:
            return self.reference, self.reference_yaw
        mode = self.sequence.reference_mode
        if mode is None:
            return self.entry.position_m, self.entry.yaw_rad
        p = self.plan
        kwargs = dict(mode=mode, relative_yaw_deg=p.relative_yaw_deg)
        if mode == "ASCEND":
            kwargs["relative_height_m"] = p.upper_height_m
        elif mode == "TRANSIT":
            kwargs.update(horizontal=p.first_horizontal, held_world_height_m=self.transit_z)
        elif mode == "RELATIVE_XYZ":
            if self.sequence.active_stage == "DESCEND":
                kwargs.update(horizontal=p.first_horizontal, relative_height_m=p.lower_height_m)
            else:
                point = p.waypoints[int(self.sequence.active_stage[1:])-1]
                kwargs.update(horizontal=HorizontalOffset(point.forward_m, point.left_m),
                              relative_height_m=point.up_m, relative_yaw_deg=point.relative_yaw_deg)
        target = illustrate_reference(leader, self.entry, **kwargs)
        return target.world_position_m, target.world_yaw_rad

    def _point_reached(self, follower, sample_ns):
        return (self.navigation_point is not None
                and self.point_sample_ns is not None
                and sample_ns > self.point_sample_ns
                and math.dist(follower.position_m.as_tuple(),
                              self.navigation_point.as_tuple()) <= self.point_tolerance_m)

    @staticmethod
    def _next_point(actual, destination):
        """Straight 3-D lookahead from the measured follower, never from TX reference."""
        delta = tuple(b-a for a,b in zip(actual.as_tuple(),destination.as_tuple()))
        distance = math.hypot(*delta)
        if distance <= POINT_STEP_M:
            return destination
        return Vector3(*(a+d*POINT_STEP_M/distance for a,d in zip(actual.as_tuple(),delta)))

    def _at_target(self, follower, position, yaw, sample_ns):
        l = self.limits
        actual = follower.position_m
        return (self._point_reached(follower,sample_ns)
                and math.hypot(actual.x-position.x, actual.y-position.y) <= l.horizontal_tolerance_m
                and abs(actual.z-position.z) <= l.vertical_tolerance_m
                and abs(yaw_error(yaw, follower.yaw_rad)) <= l.yaw_tolerance_rad
                and math.hypot(self.reference.x-position.x,self.reference.y-position.y)
                    <= l.horizontal_tolerance_m
                and abs(self.reference.z-position.z) <= l.vertical_tolerance_m
                and abs(yaw_error(yaw,self.reference_yaw)) <= l.yaw_tolerance_rad)

    def _slew(self, position, yaw, now_ns):
        dt = (now_ns-self.last_reference_ns)/1e9
        delta = tuple(b-a for a,b in zip(self.reference.as_tuple(),position.as_tuple()))
        distance = math.hypot(*delta)
        step = self.limits.speed_mps*dt
        if distance <= step:
            result = position
        else:
            result = Vector3(*(a+d*step/distance for a,d in zip(self.reference.as_tuple(),delta)))
        error = yaw_error(yaw,self.reference_yaw)
        max_yaw = self.limits.yaw_rate_rad_s*dt
        new_yaw = yaw if abs(error) <= max_yaw else wrap_angle(
            self.reference_yaw+math.copysign(max_yaw,error))
        return result,new_yaw

    def update(self, leader, follower, feedback, *, now_ns,
               follower_sample_ns, next_requested=False):
        """Read current poses at the 20 Hz send tick and refresh destination A.

        Keep one short position target B until measured follower arrival.
        Replan from measured XYZ toward the latest A only after reaching B.
        Manual stage confirmation is separate from automatic short-point arrival.
        Mode exit is checked on every poll; yaw follows the live stage heading.
        """
        if self.terminated:
            return False
        if self.fsm.phase is OffboardPhase.IDLE:
            raise RuntimeError("Session not started")
        if type(now_ns) is not int or now_ns < self.last_ns:
            return self.stop("CLOCK_INVALID", fault=True)
        self.last_ns = now_ns
        if (type(follower_sample_ns) is not int
                or not 0 <= follower_sample_ns <= now_ns
                or follower_sample_ns < self.last_follower_sample_ns):
            return self.stop("FOLLOWER_SAMPLE_TIME_INVALID",now_ns=now_ns,fault=True)
        self.last_follower_sample_ns = follower_sample_ns
        try:
            self._poses(leader, follower)
            if not self._valid_feedback(feedback):
                return self.stop("FLIGHT_FEEDBACK_INVALID", now_ns=now_ns, fault=True)
            if self.entry is not None and feedback.offboard is False:
                return self.stop("MODE_EXIT", now_ns=now_ns)
            if not feedback.offboard and feedback.main_mode != 3:
                return self.stop("UNEXPECTED_MODE", now_ns=now_ns, fault=True)
            self._check_target(follower.position_m)
            phase = self.fsm.update(OffboardInputs(
                data_ready=True, flight_authorized=True, armed=True, airborne=True,
                offboard=feedback.offboard, prestream_confirmed=self.streamer.prestream_confirmed(now_ns),
                tx_ok=self.streamer.running and not self.streamer.failed), now_s=now_ns/1e9)
            if phase is OffboardPhase.ABORTED:
                return self.stop(self.fsm.reason, now_ns=now_ns, fault=True)
            just_entered = phase is OffboardPhase.HOLD and self.entry is None
            if just_entered:
                self.entry = follower
                self.navigation_point = follower.position_m
                self.point_sample_ns = follower_sample_ns
            # One clock for the target generator and existing sender. Keep
            # the fast telemetry loop independent, including immediate mode exit.
            due = now_ns >= self.streamer.next_send_ns
            if not due and not next_requested:
                return False
            position,yaw = self._desired(leader)
            self._check_target(position)
            self.within = self.entry is not None and self._at_target(follower,position,yaw,follower_sample_ns)
            if self.within and self.sequence.status is MixedReviewStatus.REVIEWING:
                self.sequence = self.sequence.record_mock_arrival(self.sequence.active_stage)
            # Reject an early request, including one received at initial entry.
            if (next_requested and not just_entered and self.within
                    and self.sequence.next_stage is not None):
                stage = self.sequence.next_stage
                if stage == "TRANSIT":
                    self.transit_z = follower.position_m.z
                self.sequence = self.sequence.confirm(stage)
                position,yaw = self._desired(leader)
                self._check_target(position)
                self.within = False
            if not due:
                # Operator action is consumed once, not delayed or repeated.
                # The next scheduled tick uses the latest leader observation.
                return False
            # Before a task, preserve the existing fixed-position hold.
            # During a task, use measured arrival at the one active point,
            # not the transmitted setpoint or the moving destination.
            point = self.navigation_point
            generated = False
            if self.sequence.reference_mode is None:
                point = position
            elif self._point_reached(follower,follower_sample_ns):
                point = self._next_point(follower.position_m,position)
                generated = point != self.navigation_point
            self._check_target(point)
            # Existing reference slew now approaches B, not distant A.
            # Keep the live heading independent of short position-point arrival.
            ref,ref_yaw = self._slew(point,yaw,now_ns)
            self._check_target(ref)
            local = self.transform.world_to_local_position(ref)
            local_yaw = world_to_local_yaw(self.transform,ref_yaw)
            sent = self.streamer.tick(local,now_ns=now_ns,yaw=local_yaw)
            if self.streamer.failed:
                return self.stop(self.streamer.reason,now_ns=now_ns,fault=True)
            if sent:
                self.target,self.target_yaw = position,yaw
                self.navigation_point = point
                if generated:
                    self.point_generation += 1
                    self.point_sample_ns = follower_sample_ns
                self.reference,self.reference_yaw = ref,ref_yaw
                self.last_reference_ns = now_ns
            return sent
        except (ValueError, RuntimeError, OverflowError) as exc:
            return self.stop(str(exc),now_ns=now_ns,fault=True)
