"""Bounded last-setpoint hold for transient position feedback loss."""

import math

from controller.offboard_state_machine import OffboardPhase
from planner.point_to_point import PointToPointTrajectory
from planner.yaw_trajectory import YawTrajectory

from state.yaw_state import (
    read_yaw_feedback,
    local_to_world_yaw,
    yaw_error,
)


STALE_REASONS = {
    "LOCAL_POSITION_STALE",
    "WORLD_POSITION_STALE",
}

MAX_HOLD_AGE_MS = 3000.0
MAX_RECOVERY_ERROR_M = 0.10
MAX_RECOVERY_YAW_ERROR = math.radians(15)


def resume_trajectory(nav, state, now_ns):

    local_position, local_yaw = nav.last_sent_setpoint

    world_position = (
        nav.transform.local_to_world_position(
            local_position
        )
    )

    world_yaw = local_to_world_yaw(
        nav.transform,
        local_yaw,
    )

    # Validate recovered actual position.
    if not nav.target_guard.check_target(
        state.world.position,
        frame="WORLD_FLU",
    ).accepted:
        raise RuntimeError("RECOVERY_OUT_OF_BOUNDS")

    if not nav.target_guard.check_target(
        world_position,
        frame="WORLD_FLU",
    ).accepted:
        raise RuntimeError("RECOVERY_REFERENCE_UNSAFE")

    error = math.dist(
        state.world.position.as_tuple(),
        world_position.as_tuple(),
    )

    if error > MAX_RECOVERY_ERROR_M:
        raise RuntimeError("RECOVERY_POSITION_ERROR")

    yaw = read_yaw_feedback(
        state,
        nav.transform,
        now_ns=now_ns,
    )

    if abs(yaw_error(
        world_yaw,
        yaw.world_yaw_rad,
    )) > MAX_RECOVERY_YAW_ERROR:
        raise RuntimeError("RECOVERY_YAW_ERROR")

    # Restore the exact last transmitted reference.
    nav.reference_local = local_position
    nav.reference_world = world_position

    nav.yaw_reference_local = local_yaw
    nav.yaw_reference_world = world_yaw

    # Replan the remaining position trajectory.
    if nav.fsm.phase == OffboardPhase.NAVIGATING:

        nav.trajectory = PointToPointTrajectory(
            start=world_position,
            target=nav.target,
            max_velocity=0.3,
            max_acceleration=0.3,
        )

        nav.trajectory_started_ns = now_ns

    # Replan unfinished yaw alignment.
    if not nav.yaw_aligned and nav.yaw_trajectory is not None:

        nav.yaw_trajectory = YawTrajectory(
            world_yaw,
            nav.target_yaw_world,
        )

        nav.yaw_started_ns = now_ns

    # Never count the missing feedback interval as dwell time.
    if nav.arrival is not None:
        nav.arrival.reset()

    nav.yaw_arrival.reset()


def poll_with_feedback_hold(
    poll_once,
    navigator,
    monitor,
    *,
    transmission_enabled,
    max_hold_age_ms=MAX_HOLD_AGE_MS,
):
    """Poll state; replay only within an explicit absolute feedback-age limit.

    The default monitor and default hold limit are both 3000 ms, so
    default stale feedback has no replay window. A shorter monitor
    timeout can exercise the hold path in offline tests. This is not a
    flight-approved timing policy. Never increase the historical cap.
    """
    try:
        if not (
            math.isfinite(max_hold_age_ms)
            and 0 < max_hold_age_ms <= MAX_HOLD_AGE_MS
        ):
            raise ValueError("Invalid feedback hold age limit")

        state, feedback, now_ns = poll_once()
        check = monitor.check_state(state, now_ns)

        if check.ready:
            return state, feedback, now_ns

        if not set(check.reasons).issubset(STALE_REASONS):
            raise RuntimeError(
                "Unsafe state: " + "|".join(check.reasons)
            )

        if not (
            transmission_enabled
            and navigator.streamer.running
            and not navigator.streamer.failed
            and navigator.last_sent_setpoint is not None
            and navigator.fsm.phase in (
                OffboardPhase.HOLD,
                OffboardPhase.NAVIGATING,
            )
            and feedback.offboard is True
        ):
            raise RuntimeError(
                "Unsafe state: " + "|".join(check.reasons)
            )

        timestamps = (
            state.local.timestamp.receive_time_ns,
            state.world.timestamp.receive_time_ns,
        )
        if any(ts is None or ts > now_ns for ts in timestamps):
            raise RuntimeError("INVALID_HOLD_TIMESTAMP")

        # Absolute deadline from the OLDEST initial position sample.
        # Subsequent partial updates must never extend this deadline.
        deadline_ns = min(timestamps) + round(max_hold_age_ms * 1e6)

        while True:
            if not (
                feedback.heartbeat_fresh
                and feedback.landed_state_fresh
                and feedback.armed is True
                and feedback.airborne is True
            ):
                raise RuntimeError("HOLD_FLIGHT_STATE_INVALID")

            if feedback.offboard is False:
                navigator.streamer.stop()
                return state, feedback, now_ns

            if feedback.offboard is not True:
                raise RuntimeError("HOLD_MODE_UNKNOWN")

            if now_ns >= deadline_ns:
                raise RuntimeError("FEEDBACK_HOLD_TIMEOUT")

            if not navigator.streamer.running or navigator.streamer.failed:
                raise RuntimeError("HOLD_STREAMER_UNAVAILABLE")

            if (
                state.reset.odometry_reset_counter
                != navigator.reset_counter
            ):
                raise RuntimeError("ESTIMATOR_RESET")

            if state.estimator.heading_valid is False:
                raise RuntimeError("HEADING_INVALID")

            check = monitor.check_state(state, now_ns)

            if not set(check.reasons).issubset(STALE_REASONS):
                raise RuntimeError(
                    "Unsafe state: " + "|".join(check.reasons)
                )

            # Do not relax the normal yaw freshness requirement.
            read_yaw_feedback(
                state,
                navigator.transform,
                now_ns=now_ns,
            )

            if check.ready:
                resume_trajectory(navigator, state, now_ns)
                print("[PASS] Feedback recovered")
                print("[PASS] Reference trajectory replanned")
                return state, feedback, now_ns

            # Same scheduler; no additional sending thread.
            navigator._replay_last_setpoint(now_ns)
            state, feedback, now_ns = poll_once()

    except Exception:
        navigator.streamer.stop()
        raise
