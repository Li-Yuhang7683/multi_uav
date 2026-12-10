"""Multi-waypoint navigation session for body_4."""

import math
import time

from state.vehicle_state import Vector3
from controller.offboard_state_machine import OffboardPhase


def build_route(start, guard, *, cruise_height=0.60):
    """Build and validate the entire clockwise route."""

    # Require takeoff near the center of the flight area.
    center_error = math.hypot(
        start.x + 0.30,
        start.y + 0.75,
    )

    if center_error > 0.20:
        raise RuntimeError("Initial hover is too far from center")

    if not math.isfinite(cruise_height):
        raise ValueError("Invalid cruise height")

    # Allow automatic altitude changes from any safe hover.
    if not guard.check_target(
        start,
        frame="WORLD_FLU",
    ).accepted:
        raise RuntimeError("Initial hover outside safe bounds")

    route = (
        Vector3(-0.75, -0.30, cruise_height),
        Vector3( 0.15, -0.30, cruise_height),
        Vector3( 0.15, -1.20, cruise_height),
        Vector3(-0.75, -1.20, cruise_height),
        start,
    )

    # Validate all endpoints before transmitting any target.
    for point in (start, *route):
        check = guard.check_target(
            point,
            frame="WORLD_FLU",
        )

        if not check.accepted:
            raise RuntimeError(
                "Invalid route point: "
                + str(point)
                + " | "
                + "|".join(check.reasons)
            )

    return route


def run_waypoint_session(
    navigator,
    state,
    feedback,
    now_ns,
    authorization,
    poll_state,
    *,
    mission_timeout_s=120.0,
    handover_timeout_s=30.0,
    transition_timeout_s=5.0,
    cruise_height=0.60,
):
    """Execute all five legs in one Offboard session."""

    for value in (
        mission_timeout_s,
        handover_timeout_s,
        transition_timeout_s,
    ):
        if not math.isfinite(value) or value <= 0:
            raise ValueError("Invalid timeout")

    if authorization.authorized is not True:
        raise RuntimeError("Flight authorization denied")

    def check_feedback(fb):
        if not (
            fb.heartbeat_fresh
            and fb.landed_state_fresh
            and fb.armed is True
            and fb.airborne is True
            and fb.offboard in (True, False)
            and fb.offboard is not None
        ):
            raise RuntimeError("Flight feedback invalid")

    check_feedback(feedback)

    if (
        feedback.main_mode != 3
        or feedback.offboard is not False
    ):
        raise RuntimeError("Initial Position mode required")

    start = state.world.position

    route = build_route(
        start,
        navigator.target_guard,
        cruise_height=cruise_height,
    )

    print("Cruise height:", cruise_height, "m")

    labels = ("P1", "P2", "P3", "P4", "A")

    print("Initial hover A:", start)
    print("========== CLOCKWISE ROUTE ==========")

    for label, point in zip(labels, route):
        print(label, point)

    print("=====================================")

    index = 0
    entered_offboard = False
    completed_at = None
    leg_arrived_at = None
    previous_phase = None
    next_report = 0.0

    deadline = time.monotonic() + mission_timeout_s

    try:
        result = navigator.start(
            state=state,
            target=route[index],
            flight_authorized=True,
            airborne=True,
            offboard=False,
            now_ns=now_ns,
        )

        print("[PASS] Waypoint session started")

        while time.monotonic() < deadline:

            state, feedback, now_ns = poll_state()

            check_feedback(feedback)

            # Never automatically re-enter Offboard.
            if entered_offboard and feedback.offboard is False:

                if (
                    completed_at is not None
                    and feedback.main_mode == 3
                ):
                    print("[PASS] Position handover observed")
                    return "COMPLETED"

                print("[STOP] Offboard exited")
                return "MODE_EXIT"

            if not entered_offboard:

                if feedback.offboard is True:

                    if result.phase != OffboardPhase.WAIT_OFFBOARD:
                        raise RuntimeError(
                            "Unexpected early Offboard entry"
                        )

                    entered_offboard = True

                elif feedback.main_mode != 3:

                    raise RuntimeError(
                        "Unexpected mode before Offboard"
                    )

            result = navigator.update(
                state,
                flight_authorized=True,
                airborne=True,
                offboard=feedback.offboard is True,
                navigate_requested=(
                    result.phase == OffboardPhase.HOLD
                    and not navigator.completed
                ),
                now_ns=now_ns,
            )

            if result.phase == OffboardPhase.ABORTED:
                raise RuntimeError(
                    "Navigation aborted: " + str(result.reason)
                )

            if result.phase != previous_phase:

                print(
                    f"[PHASE] {result.phase.name} | "
                    f"Leg={index + 1}/{len(route)} | "
                    f"Target={labels[index]}",
                    flush=True,
                )

                if result.phase == OffboardPhase.WAIT_OFFBOARD:
                    print("[ACTION] Switch RC to Offboard")

                previous_phase = result.phase

            now = time.monotonic()

            if now >= next_report:

                position = state.world.position

                error = math.dist(
                    position.as_tuple(),
                    route[index].as_tuple(),
                )

                print(
                    f"Phase={result.phase.name} | "
                    f"Target={labels[index]} | "
                    f"Position={position.as_tuple()} | "
                    f"Error={error:.3f} m | "
                    f"Speed={state.world.velocity.norm():.3f} m/s",
                    flush=True,
                )

                next_report = now + 1.0

            if result.completed:

                if leg_arrived_at is None:

                    leg_arrived_at = now

                    print(
                        f"[PASS] Waypoint {labels[index]} reached",
                        flush=True,
                    )

                if index < len(route) - 1:

                    # Keep streaming the previous hold target
                    # until the next leg can start safely.
                    prepared = navigator.prepare_next_target(
                        state=state,
                        target=route[index + 1],
                        flight_authorized=True,
                        airborne=True,
                        offboard=True,
                        now_ns=now_ns,
                    )

                    if prepared:

                        index += 1
                        leg_arrived_at = None

                        print(
                            f"[NEXT] Waypoint {labels[index]}",
                            flush=True,
                        )

                    elif now - leg_arrived_at > transition_timeout_s:

                        raise RuntimeError(
                            "Waypoint transition timeout"
                        )

                elif completed_at is None:

                    completed_at = now

                    print("[PASS] All waypoints completed")
                    print("[PASS] Returned to initial hover A")
                    print("[ACTION] Switch RC to Position")

            if (
                completed_at is not None
                and now - completed_at > handover_timeout_s
            ):
                raise RuntimeError("Operator handover timeout")

            time.sleep(0.001)

        raise RuntimeError("Mission timeout")

    finally:
        navigator.streamer.stop()
        print("[STOP] Waypoint setpoint stream stopped")
