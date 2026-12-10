"""Single-vehicle navigation session orchestration."""

import math
import time

from controller.offboard_state_machine import OffboardPhase


def run_navigation_session(
    navigator,
    state,
    feedback,
    now_ns,
    target,
    authorization,
    poll_state,
    *,
    mission_timeout_s=120.0,
    handover_timeout_s=30.0,
):
    """
    Run one authorized navigation session.

    The caller owns the communication connection and
    must close it in a finally block.
    """

    if not all(
        math.isfinite(v) and v > 0
        for v in (
            mission_timeout_s,
            handover_timeout_s,
        )
    ):
        raise ValueError("Invalid session timeout")

    if authorization.authorized is not True:
        raise RuntimeError(
            "Flight authorization denied: "
            + "|".join(authorization.reasons)
        )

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

    result = navigator.start(
        state=state,
        target=target,
        flight_authorized=authorization.authorized,
        airborne=True,
        offboard=False,
        now_ns=now_ns,
    )

    deadline = time.monotonic() + mission_timeout_s

    previous_phase = None
    completed_at = None
    entered_offboard = False
    next_report = 0.0

    print("[PASS] Navigation session started")

    while time.monotonic() < deadline:

        state, feedback, now_ns = poll_state()

        check_feedback(feedback)

        # Once Offboard has been entered, any exit
        # ends the session without sending new targets.
        if entered_offboard and feedback.offboard is False:

            if completed_at is not None and feedback.main_mode == 3:
                print("[PASS] Position handover observed")
                return "COMPLETED"

            print("[STOP] Offboard exited")
            print("Exit mode:", feedback.mode_name)

            return "MODE_EXIT"

        # Before Offboard, only Position is accepted.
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
            flight_authorized=authorization.authorized,
            airborne=feedback.airborne is True,
            offboard=feedback.offboard is True,
            navigate_requested=(
                result.phase == OffboardPhase.HOLD
                and not result.completed
            ),
            now_ns=now_ns,
        )

        if result.phase == OffboardPhase.ABORTED:
            raise RuntimeError(
                "Navigation aborted: " + str(result.reason)
            )

        if result.phase != previous_phase:

            print(
                "[PHASE]", result.phase.name,
                "| Reason:", result.reason,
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
                target.as_tuple(),
            )

            print(
                f"Phase={result.phase.name} | "
                f"Position={position.as_tuple()} | "
                f"Error={error:.3f} m | "
                f"Speed={state.world.velocity.norm():.3f} m/s",
                flush=True,
            )

            next_report = now + 1.0

        if result.completed and completed_at is None:

            completed_at = now

            print("[PASS] Target reached")
            print("[ACTION] Switch RC to Position")

        if (
            completed_at is not None
            and now - completed_at > handover_timeout_s
        ):
            raise RuntimeError("Operator handover timeout")

        time.sleep(0.001)

    raise RuntimeError("Mission timeout")
