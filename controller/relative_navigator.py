"""Operator-supervised relative target session.

Uses the existing Offboard FSM, streamer and mixed-coordinate arithmetic.
The caller owns validated measurements, authorization and the transport.
No arming, mode command, automatic next waypoint or collision prediction.
"""
import math
from dataclasses import dataclass

from controller.final_arrival import FinalArrivalGate
from controller.capture_unload import (CaptureRequest, CaptureUnload, UnloadProtection,
                                       LEADER_FRAME, WORLD_FRAME)
from controller.flight_feedback import hover_mode_allowed
from controller.relative_mission import RelativeLimits, RelativeMission, TARGET_UPDATE_HZ
from controller.offboard_state_machine import OffboardInputs, OffboardPhase, OffboardStateMachine
from controller.setpoint_streamer import SetpointStreamer
from controller.relative_visual_yaw import RelativeVisualYawTrial
from formation.relative_preview import IllustrativePose
from formation.relative_sequence import MixedReviewStatus
from formation.relative_task import MixedReviewPlan, SavedRelativeRoute, mixed_route
from formation.relative_tolerance import within_limit
from formation.relative_waypoint_edit import WaypointEditResult, edit_next_waypoint
from state.yaw_state import world_to_local_yaw


@dataclass(frozen=True)
class TargetTrim:
    index: int
    phase: str
    axis: str
    delta: float

    def __post_init__(self):
        if (type(self.index) is not int or self.index < 0
                or self.phase not in ("WAIT_FINAL_ARRIVAL", "WAIT_VISUAL_TARGET", "VISUAL_YAW")
                or self.axis not in ("x", "y", "z", "yaw")
                or type(self.delta) not in (int, float)
                or abs(self.delta) not in ((.1, .5, 1.) if self.axis == "yaw" else (.001, .005, .01))
                or (self.phase == "VISUAL_YAW" and self.axis == "yaw")):
            raise ValueError("微调步长、航点或阶段无效。视觉闭环期间只允许调整 XYZ")

    def adjusted(self, current):
        values = list(current)
        i = ("x", "y", "z", "yaw").index(self.axis)
        values[i] = round(values[i]+self.delta, 6)
        return tuple(values)


class RelativeNavigator:
    """One session; actual feedback supplied by the entry program.

    The reference slew limits position and heading steps, not actual aircraft
    speed or acceleration. It does not certify dynamic feasibility.
    """

    def __init__(self, plan, transform, guard, sender, limits, *, visual_trial=None,
                 final_arrival_limits=None, mode_timeout_s=None, point_arrivals=None, final_yaw_limits=None,
                 allow_takeoff=False, unload_sender=None, unload_frame=None, unload_protection=UnloadProtection(),
                 stream_options=None, prestream_timeout_s=5.):
        if not isinstance(plan, (MixedReviewPlan, SavedRelativeRoute)) or not isinstance(limits, RelativeLimits):
            raise ValueError("Invalid relative navigation configuration")
        if visual_trial is not None and not isinstance(visual_trial, RelativeVisualYawTrial):
            raise ValueError("Invalid relative vision trial")
        self.visual = visual_trial
        if unload_sender is not None and not (
                callable(unload_sender) and point_arrivals
                and ((allow_takeoff is True and unload_frame == WORLD_FRAME)
                     or (allow_takeoff is False and unload_frame == LEADER_FRAME))
                and isinstance(plan, SavedRelativeRoute) and visual_trial):
            raise ValueError("Unload requires a web route and a matching displacement frame")
        self.unload_sender = unload_sender
        self.unload_frame = unload_frame
        self.unload_protection = unload_protection
        self.unload = None
        self.allow_takeoff = allow_takeoff
        self.final_arrival = FinalArrivalGate(final_arrival_limits) if visual_trial else None
        self.trim_count = 0
        if point_arrivals is not None:
            if (not isinstance(plan, SavedRelativeRoute) or not visual_trial
                    or not point_arrivals or not point_arrivals[-1].dwell_s):
                raise ValueError("Expected a qualified final point")
            self.final_arrival = point_arrivals[-1].gate(yaw_limits=final_yaw_limits)
        self.plan = plan
        self.transform = transform
        self.guard = guard
        self.limits = limits
        self.fsm = OffboardStateMachine(prestream_timeout_s=prestream_timeout_s,
                                         mode_timeout_s=5. if mode_timeout_s is None else mode_timeout_s)
        self.streamer = SetpointStreamer(sender, **(stream_options or dict(frequency_hz=TARGET_UPDATE_HZ)))
        if isinstance(plan, SavedRelativeRoute):
            self.mission = RelativeMission(plan.points, limits, final_arrival=self.final_arrival,
                                           point_arrivals=point_arrivals)
        else:
            self.mission = RelativeMission.from_plan(plan, limits, final_arrival=self.final_arrival)
        self.waypoint_revision = 0
        self.last_waypoint_edit_result = None
        self._pending_edit = None
        self.entry = None
        self.takeover_pose = None
        self.reference = None
        self.reference_yaw = None
        # Entry can be observed between TX ticks. Seed the trajectory at once,
        # but do not admit NEXT until its first measured hold has been sent.
        self._entry_hold_pending = False
        self.hover_ready = False
        self.target = None
        self.target_yaw = None
        self.last_follower_sample_ns = None
        self.last_ns = None
        self.last_reference_ns = None
        self.terminated = False
        self.reason = ""
        self.within = False

    @property
    def sequence(self):
        return self.mission.sequence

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
    def _valid_feedback(feedback, *, terminal_thrust_hold=False):
        return (feedback.heartbeat_fresh and feedback.landed_state_fresh
                and feedback.armed is True
                and (feedback.airborne is True or (terminal_thrust_hold and feedback.airborne is False))
                and feedback.offboard in (True, False)
                and feedback.offboard is not None)

    def start(self, leader, follower, feedback, authorization, *,
              now_ns, follower_sample_ns):
        if self.terminated or self.fsm.phase is not OffboardPhase.IDLE:
            raise RuntimeError("Session cannot restart")
        self._poses(leader, follower)
        if (authorization.authorized is not True or not self._valid_feedback(feedback)
                or not hover_mode_allowed(feedback, allow_takeoff=self.allow_takeoff)
                or feedback.offboard is not False):
            raise RuntimeError("Initial hover authorization required")
        if type(now_ns) is not int or now_ns < 0:
            raise ValueError("Invalid clock")
        if type(follower_sample_ns) is not int or not 0 <= follower_sample_ns <= now_ns:
            raise ValueError("Invalid follower position receive timestamp")
        self.last_follower_sample_ns = follower_sample_ns
        self._check_target(follower.position_m)
        self.fsm.start(OffboardInputs(data_ready=True, flight_authorized=True,
            armed=True, airborne=True), now_s=now_ns/1e9)
        self.reference = follower.position_m
        self.reference_yaw = follower.yaw_rad
        self.hover_ready = True
        self.last_ns = now_ns
        self.last_reference_ns = now_ns
        self.streamer.start(now_ns)

    def stop(self, reason="OPERATOR_STOP", *, now_ns=None, fault=False):
        if not self.terminated:
            self._reject_edit(reason)
            self.terminated = True
            self.reason = reason
            self.mission.stop(fault=fault)
            self.streamer.stop()
            self.fsm.abort(reason, now_s=(now_ns/1e9 if now_ns is not None else None))
        return False

    def _desired(self, leader, follower):
        if self.entry is None:
            # Before handover, mirror the latest validated measurement.
            return follower.position_m, follower.yaw_rad
        if self.sequence.active_index < 0:
            return self.entry.position_m, self.entry.yaw_rad
        target = self.mission.target(leader)
        return target.position_m, target.yaw_rad

    def _visual_target(self, leader, position, nominal_yaw):
        """Apply the current offsets exactly once to this poll's nominal goal."""
        if self.visual.position is not None:
            position = self.visual.target_position(leader.yaw_rad, position)
            self._check_target(position)
        return position, self.visual.target_yaw(nominal_yaw)

    def _slew(self, position, yaw, now_ns):
        dt = (now_ns-self.last_reference_ns)/1e9
        return self.limits.step(self.reference, self.reference_yaw, position, yaw, dt)

    def _transmit(self, position, yaw, now_ns):
        # Position prestream and the latched takeover hold use measured poses
        # directly. Slewing from a previous mission reference would command
        # a return toward that reference on the very first fault tick.
        if self.entry is None or self.takeover_pose is not None:
            ref, ref_yaw = position, yaw
        else:
            ref, ref_yaw = self._slew(position, yaw, now_ns)
        self._check_target(ref)
        local = self.transform.world_to_local_position(ref)
        local_yaw = world_to_local_yaw(self.transform, ref_yaw)
        sent = self.streamer.tick(local, now_ns=now_ns, yaw=local_yaw)
        if self.streamer.failed:
            return self.stop(self.streamer.reason, now_ns=now_ns, fault=True)
        if sent:
            if self._entry_hold_pending:
                # NEXT needs a measurement newer than the first HOLD TX sample.
                self.mission.first_hold_sent(self.last_follower_sample_ns)
                self._entry_hold_pending = False
            self.target, self.target_yaw = position, yaw
            self.reference, self.reference_yaw = ref, ref_yaw
            self.last_reference_ns = now_ns
        return sent

    @property
    def waypoint_edit_pending(self):
        return self._pending_edit is not None

    def _reject_edit(self, reason):
        if self.waypoint_edit_pending:
            self.last_waypoint_edit_result = WaypointEditResult(False, self.waypoint_revision, reason)
            self._pending_edit = None

    def _commit_edit(self, plan, points):
        self.mission.update_future(points)
        self.plan = plan
        self.waypoint_revision += 1
        self._pending_edit = None
        if self.visual is not None:
            self.visual.suspend_for_next()
        self.last_waypoint_edit_result = WaypointEditResult(True, self.waypoint_revision)

    def _hold_for_takeover(self, follower, now_ns):
        if self.takeover_pose is None:
            # Both the validated WORLD_FLU pose and its Vector3 are immutable.
            self.takeover_pose = follower
            self.target, self.target_yaw = follower.position_m, follower.yaw_rad
            self.within = False
        fault = self.visual.takeover_fault(now_ns)
        if fault:
            return self.stop(fault, now_ns=now_ns, fault=True)
        sent = False
        if now_ns >= self.streamer.next_send_ns:
            sent = self._transmit(self.takeover_pose.position_m, self.takeover_pose.yaw_rad, now_ns)
        self._reject_edit("VISUAL_TAKEOVER_REQUIRED")
        return sent

    def _interrupt_vision(self, leader, follower, now_ns):
        """Handle the first fault poll, including a loss between scheduled sends."""
        if self.visual.takeover_required:
            return self._hold_for_takeover(follower, now_ns)
        self._reject_edit("VISION_RECOVERY_PENDING")
        self.mission.reset_arrival()
        self.within = False
        position, nominal_yaw = self._desired(leader, follower)
        self._check_target(position)
        self.target, self.target_yaw = self._visual_target(leader, position, nominal_yaw)
        # Keep the last TX as the slew origin. Only a hard fault latches a pose.
        return (now_ns >= self.streamer.next_send_ns
                and self._transmit(self.target, self.target_yaw, now_ns))

    @property
    def takeover_remaining_s(self):
        if self.takeover_pose is None or self.terminated or not self.visual.takeover_required:
            return None
        return self.visual.remaining_ns(self.last_ns) / 1e9

    @property
    def checking_final_arrival(self):
        return (not self.terminated and self.visual is not None
                and self.sequence.at_last
                and self.visual.phase in ("WAIT_FINAL_ARRIVAL", "WAIT_VISUAL_TARGET", "WAIT_VISUAL_RECOVERY"))

    @property
    def capture_ready(self):
        return self.can_capture(board=False)

    def can_capture(self, *, board):
        if (self.unload_sender is None or self.terminated or self.unload is not None
                or self.entry is None or self.fsm.phase is not OffboardPhase.HOLD
                or self.takeover_pose is not None or self.waypoint_edit_pending
                or self.sequence.status is not MixedReviewStatus.FINAL_HOLD
                or not self.sequence.at_last or self.visual.arrived_ns is None
                or self.visual.takeover_required):
            return False
        if self.visual.phase == "WAIT_VISUAL_TARGET":
            return self.within and self.final_arrival.qualified_ns is not None
        if board and self.visual.phase == "WAIT_VISUAL_RECOVERY":
            # The gripper can obscure a previously acquired Tag. The switch
            # is independent of the pose; no pose or reactivation is implied.
            return self.visual.active_ns is not None and self.visual.recovery is not None
        return self.visual.phase == "VISUAL_YAW" and self.visual.active_ns is not None

    def _begin_capture(self, capture, leader, follower, now_ns, *, prior_phase):
        if not isinstance(capture, CaptureRequest) or capture.source not in ("manual", "board"):
            return False
        board = capture.source == "board"
        # An HTTP confirmation belongs to the reviewed phase. A board event
        # belongs to this very tick, which may also lose or reacquire the Tag.
        if (capture.phase != (prior_phase if board else self.visual.phase)
                or not self.can_capture(board=board)
                or capture.index != self.sequence.active_index
                or not 0 <= now_ns-capture.confirmed_ns <= self.unload_protection.unload_request_ns
                or not 0 <= now_ns-capture.sample_ns <= self.unload_protection.thrust_age_ns):
            return False
        self.unload = CaptureUnload(capture, self._unload_position(leader, follower), now_ns,
                                    frame=self.unload_frame,
                                    displacement_limit_m=self.unload_protection.unload_displacement_m)
        self.visual.capture(takeover_timeout_s=self.unload_protection.unload_takeover_s)
        self.within = False
        return True

    def _unload_position(self, leader, follower):
        # Use the same measured forward/left/up and live yaw as route resolution.
        # Never use the planned goal, visual offset, or a frozen leader heading.
        if self.unload_frame == LEADER_FRAME:
            return leader.to_relative(follower.position_m)
        return follower.position_m

    def _unload_tick(self, leader, follower, now_ns):
        ramp = self.unload
        if ramp.displaced(self._unload_position(leader, follower)) and not self.visual.takeover_required:
            reason = ("UNLOAD_RELATIVE_DISPLACEMENT" if ramp.frame == LEADER_FRAME
                      else "POSITION_TRACKING_DEVIATION_TAKEOVER")
            self.visual.request_takeover(now_ns, reason=reason)
        if self.visual.takeover_required:
            # Never reintroduce XYZ/Yaw feedback after mechanical capture.
            ramp.interrupted = True
            if self.visual.takeover_fault(now_ns):
                return self.stop("UNLOAD_TAKEOVER_TIMEOUT", now_ns=now_ns, fault=True)
        sent = ramp.tick(now_ns, self.streamer, self.unload_sender)
        if self.streamer.failed:
            return self.stop(self.streamer.reason, now_ns=now_ns, fault=True)
        return sent

    def update(self, leader, follower, feedback, *, now_ns,
               follower_sample_ns, next_requested=False, waypoint_edit=None, vision_observation=None,
               hover_ready: bool | None = None, leader_sample_ns=None, follower_velocity=None,
               follower_yaw_ns=None, leader_yaw_ns=None, trim=None, capture=None):
        """Refresh the live destination at the scheduled send tick.

        The caller supplies positive hover evidence on each pre-entry poll,
        including the transition sample. Missing evidence blocks handover.
        Slew starts from the captured Offboard pose.
        No intermediate arrival gates; only measured stage arrival permits NEXT.
        Mode exit is checked on every poll. A hard takeover latches the
        measured follower pose. Stream recovery keeps tracking the final leg.
        During active vision, supply the latest snapshot on every poll. A
        repeated fresh snapshot is valid, but a missing one means loss.
        Edits received between sends stay provisional until the next send
        succeeds. They never consume an extra tick or implicitly request NEXT.
        Independently received poses supply both receipt times. A synchronous
        pose pair may share follower_sample_ns. Velocity is in WORLD_FLU.
        """
        if self.terminated:
            return False
        if self.fsm.phase is OffboardPhase.IDLE:
            raise RuntimeError("Session not started")
        # Record the request before the safety checks so every termination
        # path can reject it, including a stop before the next scheduled tick.
        if waypoint_edit is not None and not self.waypoint_edit_pending:
            self._pending_edit = waypoint_edit
            self.last_waypoint_edit_result = None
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
            if self.unload and feedback.heartbeat_fresh and feedback.armed is False:
                return self.stop("UNLOAD_DISARMED", now_ns=now_ns)
            # Mechanical support can toggle PX4's land detector without
            # disarming. Preserve the measured state and all other checks.
            terminal_hold = self.unload is not None and self.unload.terminal_sent
            if not self._valid_feedback(feedback, terminal_thrust_hold=terminal_hold):
                return self.stop("FLIGHT_FEEDBACK_INVALID", now_ns=now_ns, fault=True)
            if self.entry is not None and feedback.offboard is False:
                return self.stop("MODE_EXIT", now_ns=now_ns)
            if not (feedback.main_mode == 6 if feedback.offboard else
                    hover_mode_allowed(feedback, allow_takeoff=self.allow_takeoff)):
                return self.stop("UNEXPECTED_MODE", now_ns=now_ns, fault=True)
            self._check_target(follower.position_m)
            if self.entry is None:
                # Regain full dwell before accepting a mode change.
                # Do not reset the FSM clock or restart the streamer on drift.
                if (self.fsm.phase is OffboardPhase.WAIT_OFFBOARD and feedback.offboard
                        and (not self.hover_ready or hover_ready is not True)):
                    return self.stop("HANDOVER_HOVER_LOST", now_ns=now_ns, fault=True)
                self.hover_ready = hover_ready is True
            phase = self.fsm.update(OffboardInputs(
                data_ready=True, flight_authorized=True, armed=feedback.armed, airborne=feedback.airborne,
                terminal_thrust_hold=terminal_hold,
                offboard=feedback.offboard, prestream_confirmed=self.streamer.prestream_confirmed(now_ns),
                tx_ok=self.streamer.running and not self.streamer.failed), now_s=now_ns/1e9)
            if phase is OffboardPhase.ABORTED:
                return self.stop(self.fsm.reason, now_ns=now_ns, fault=True)
            if phase is OffboardPhase.HOLD and self.entry is None:
                self.entry = follower
                self.reference = self.target = follower.position_m
                self.reference_yaw = self.target_yaw = follower.yaw_rad
                self.last_reference_ns = now_ns
                self._entry_hold_pending = True
            # One clock for the target generator and existing sender. Keep
            # the fast telemetry loop independent, including immediate mode exit.
            due = now_ns >= self.streamer.next_send_ns
            if self.unload is not None:
                self._reject_edit("CAPTURE_LATCHED")
                return self._unload_tick(leader, follower, now_ns)
            if self.takeover_pose is not None:
                return self._hold_for_takeover(follower, now_ns)
            checking = self.checking_final_arrival
            recovering = self.visual is not None and self.visual.recovery is not None
            prior_phase = self.visual.phase if self.visual is not None else None
            if not due or next_requested or trim is not None:
                capture = None
            if self.visual is not None:
                tracking_error = math.dist(follower.position_m.as_tuple(), self.reference.as_tuple())
                if recovering:
                    self._reject_edit("VISION_RECOVERY_PENDING")
                    # The live goal can move farther than the tracking limit.
                    # Compare against the last command, just as in active vision.
                    if not within_limit(tracking_error, self.visual.tracking_limit_m):
                        self.visual.request_takeover(now_ns, reason="POSITION_TRACKING_DEVIATION_TAKEOVER")
                        return self._hold_for_takeover(follower, now_ns)
                elif self.waypoint_edit_pending or not due:
                    # Do not lose a fault just because the edit and observation
                    # arrived on different polls of the same send interval.
                    self.visual.check_takeover(tracking_error_m=tracking_error,
                                               observation=vision_observation, now_ns=now_ns,
                                               edit_on_tick=due)
                if not recovering and self.visual.correction_suspended:
                    return self._interrupt_vision(leader, follower, now_ns)
            if (not due and not next_requested and waypoint_edit is None and not checking
                    and self.mission.intermediate_gate is None):
                return False
            # A trim consumes one ordinary TX tick. A fault or a mode change
            # wins, and only a successful TX commits the new per-leg offset.
            if (isinstance(trim, TargetTrim) and due and self.mission.point_arrivals
                    and not (self.visual.position is not None and self.visual.active_ns is not None)
                    and self.sequence.active_index == trim.index and not self.waypoint_edit_pending
                    and self.visual.phase == trim.phase and self.fsm.phase is OffboardPhase.HOLD):
                adjustment = trim.adjusted(self.mission.trim)
                goal = self.mission.target(leader, trim=adjustment)
                self._check_target(goal.position_m)
                fault = self.visual.step(
                    final_hold=self.sequence.status is MixedReviewStatus.FINAL_HOLD,
                    within=False, qualified_ns=None, tracking_error_m=tracking_error,
                    observation=vision_observation, now_ns=now_ns)
                if fault:
                    return self.stop(fault, now_ns=now_ns, fault=True)
                if self.visual.correction_suspended:
                    return self._interrupt_vision(leader, follower, now_ns)
                if not self._transmit(goal.position_m, self.visual.target_yaw(goal.yaw_rad), now_ns):
                    return False
                self.mission.apply_trim(adjustment, follower_sample_ns)
                self.within = False
                self.trim_count += 1
                return True
            position,nominal_yaw = self._desired(leader, follower)
            self._check_target(position)
            if recovering:
                # Rotate the frozen FLU offset with the live leader. Use the
                # same goal for qualification, the UI and the scheduled TX.
                position, yaw = self._visual_target(leader, position, nominal_yaw)
                self.target, self.target_yaw = position, yaw
            else:
                yaw = (self.visual.target_yaw(nominal_yaw)
                       if self.visual is not None else nominal_yaw)
            self.within = arrived = False
            if self.entry is not None and not self._entry_hold_pending:
                self.within, arrived = self.mission.observe(
                    follower, position, yaw, reference=self.reference, reference_yaw=self.reference_yaw,
                    now_ns=now_ns, follower_ns=follower_sample_ns, leader_ns=leader_sample_ns,
                    follower_yaw_ns=follower_yaw_ns, leader_yaw_ns=leader_yaw_ns,
                    velocity=follower_velocity, due=due, require_stable=checking)
            if recovering:
                # The release frame only primes the filters. Keep sending the
                # corrected goal even on the first tick back in closed loop.
                self.visual.recover(vision_observation, now_ns, qualified_ns=self.final_arrival.qualified_ns,
                                    ready_to_send=due and arrived)
                if self.visual.takeover_required:
                    return self._hold_for_takeover(follower, now_ns)
                if self._begin_capture(capture, leader, follower, now_ns, prior_phase=prior_phase):
                    return self._unload_tick(leader, follower, now_ns)
                return due and self._transmit(position, yaw, now_ns)
            # Edits are processed on the navigation owner thread against the
            # latest measured arrival. An edit never activates the new point;
            # a simultaneous NEXT is consumed and requires a later confirmation.
            if self.waypoint_edit_pending:
                next_requested = False
                try:
                    if waypoint_edit is not None and waypoint_edit != self._pending_edit:
                        raise ValueError("CONFLICTING_WAYPOINT_EDITS")
                    if self.fsm.phase is not OffboardPhase.HOLD:
                        raise ValueError("EDIT_REQUIRES_MEASURED_HOLD")
                    new_plan, _ = edit_next_waypoint(
                        self.plan,self.sequence,self.waypoint_revision,self._pending_edit,
                        within=self.within)
                except ValueError as exc:
                    self._reject_edit(str(exc))
                else:
                    if not due:
                        return False
                    # Send the current goal with the last correction, without
                    # integrating another image. A TX failure cancels the edit.
                    points = mixed_route(new_plan)
                    if self.visual is not None and self.visual.position is not None:
                        position = self.visual.target_position(leader.yaw_rad, position)
                        self._check_target(position)
                    if not self._transmit(position, yaw, now_ns):
                        return False
                    self._commit_edit(new_plan, points)
                    return True
            # Reject an early request, including one received at initial entry.
            if next_requested and arrived and self.sequence.next_stage is not None:
                # Alignment holds the Offboard handover. Every later point
                # captures the latest measurement at its own confirmation.
                anchor = self.entry if self.sequence.active_index < 0 else follower
                self.mission.advance(anchor, follower_sample_ns, leader_yaw=leader.yaw_rad)
                if self.visual is not None:
                    self.visual.reset_for_next()
                position,nominal_yaw = self._desired(leader, follower)
                yaw = nominal_yaw
                self._check_target(position)
                self.within = arrived = False
            if not due:
                # Operator action is consumed once, not delayed or repeated.
                # The next scheduled tick uses the latest leader observation.
                return False
            if self.visual is not None:
                fault = self.visual.step(
                    final_hold=self.sequence.status is MixedReviewStatus.FINAL_HOLD,
                    within=arrived, qualified_ns=self.final_arrival.qualified_ns,
                    tracking_error_m=tracking_error,
                    observation=vision_observation, now_ns=now_ns)
                if fault:
                    return self.stop(fault,now_ns=now_ns,fault=True)
                if not self.visual.correction_suspended:
                    position, yaw = self._visual_target(leader, position, nominal_yaw)
                # All navigation, visual and arrival faults on this TX tick win.
                if self._begin_capture(capture, leader, follower, now_ns, prior_phase=prior_phase):
                    return self._unload_tick(leader, follower, now_ns)
                if self.visual.correction_suspended:
                    return self._interrupt_vision(leader, follower, now_ns)
            return self._transmit(position, yaw, now_ns)
        except (ValueError, RuntimeError, OverflowError) as exc:
            return self.stop(str(exc),now_ns=now_ns,fault=True)
