"""Fixed-position Offboard hold verification."""

import math
import time

from controller.setpoint_streamer import SetpointStreamer


def run_hold_session(
    state,
    feedback,
    now_ns,
    transform,
    guard,
    sender,
    poll_state,
    *,
    loss_test=False,
):

    hold_world = state.world.position
    hold_local = transform.world_to_local_position(hold_world)

    if not hold_local.is_finite():
        raise RuntimeError("Invalid hold target")

    def check_state(state, feedback):

        if not (
            feedback.heartbeat_fresh
            and feedback.landed_state_fresh
            and feedback.armed is True
            and feedback.airborne is True
            and type(feedback.offboard) is bool
        ):
            raise RuntimeError("Invalid flight feedback")

        if not guard.check_target(
            state.world.position,
            frame=state.world.frame,
        ).accepted:
            raise RuntimeError("Vehicle outside flight bounds")

        displacement = math.dist(
            state.world.position.as_tuple(),
            hold_world.as_tuple(),
        )

        if displacement > 0.10:
            raise RuntimeError(
                f"Hold displacement exceeded: {displacement:.3f} m"
            )

        return displacement

    check_state(state, feedback)

    if (
        feedback.main_mode != 3
        or feedback.offboard is not False
    ):
        raise RuntimeError("Initial Position mode required")

    # Only the frozen hold target may be transmitted.
    def send_fixed(x, y, z):

        if (x, y, z) != hold_local.as_tuple():
            raise RuntimeError("Unexpected hold target")

        return sender(x, y, z)

    streamer = SetpointStreamer(
        sender=send_fixed,
        frequency_hz=20.0,
        prestream_duration_s=1.5,
        min_prestream_count=30,
        max_gap_ms=200.0,
    )

    phase = "PRESTREAM"
    phase_started_ns = now_ns
    session_started_ns = now_ns
    next_report_ns = now_ns

    print("\n========== OFFBOARD HOLD TEST ==========")
    print("Hold WORLD_FLU:", hold_world)
    print("Hold PX4:", hold_local)
    print("[PHASE] PRESTREAM")

    streamer.start(now_ns)

    try:

        while True:

            state, feedback, now_ns = poll_state()

            if now_ns - session_started_ns > 35_000_000_000:
                raise RuntimeError("Hold session timeout")

            displacement = check_state(state, feedback)

            elapsed = (now_ns - phase_started_ns) / 1e9

            if phase == "PRESTREAM":

                if (
                    feedback.main_mode != 3
                    or feedback.offboard
                ):
                    raise RuntimeError("Unexpected initial mode")

                if elapsed > 5.0:
                    raise RuntimeError("Prestream timeout")

            elif phase == "WAIT_OFFBOARD":

                if feedback.offboard is True:

                    phase = "OFFBOARD_HOLD"
                    phase_started_ns = now_ns

                    print("[PASS] Offboard entered")
                    print("[PHASE] OFFBOARD_HOLD")

                elif feedback.main_mode != 3:

                    raise RuntimeError("Unexpected flight mode")

                elif elapsed > 15.0:

                    raise RuntimeError("Offboard entry timeout")

            elif phase == "OFFBOARD_HOLD":

                if feedback.offboard is False:

                    print("[STOP] Early Offboard exit")
                    return "MODE_EXIT"

                if elapsed >= 3.0:

                    print("[PASS] Three-second hold completed")

                    phase_started_ns = now_ns

                    if loss_test:

                        streamer.stop()
                        phase = "LOSS_OBSERVE"

                        print("[PHASE] LOSS_OBSERVE")
                        print("[STOP] Position setpoint stream stopped")
                        print("Sent count at cutoff:", streamer.sent_count)

                    else:

                        phase = "WAIT_HANDOVER"
                        print("[ACTION] Switch RC to Position")

            elif phase == "LOSS_OBSERVE":

                if feedback.offboard is False:

                    print(
                        "Observed mode exit delay:",
                        round(elapsed, 3),
                        "s",
                    )

                    print("Exit mode:", feedback.mode_name)

                    if feedback.main_mode == 3:

                        print("[OBSERVED] Position mode")
                        print("[PENDING] Verify failsafe cause in ULog")

                        return "POSITION_OBSERVED_LOG_PENDING"

                    print("[STOP] Other exit mode observed")
                    return "OTHER_MODE_LOG_PENDING"

                if elapsed > 8.0:

                    raise RuntimeError(
                        "Loss observation timeout"
                    )

            elif phase == "WAIT_HANDOVER":

                if feedback.offboard is False:

                    if feedback.main_mode != 3:
                        raise RuntimeError("Unexpected exit mode")

                    print("[PASS] Position mode observed")
                    print("[PASS] Hold test completed")

                    return "COMPLETED"

                if elapsed > 10.0:
                    raise RuntimeError("Handover timeout")

            if phase != "LOSS_OBSERVE":

                streamer.tick(
                    hold_local,
                    now_ns=now_ns,
                )

            if streamer.failed:
                raise RuntimeError(
                    "Setpoint stream failed: " + streamer.reason
                )

            if (
                phase == "PRESTREAM"
                and streamer.prestream_confirmed(now_ns)
            ):

                phase = "WAIT_OFFBOARD"
                phase_started_ns = now_ns

                print("[PASS] Prestream completed")
                print("[ACTION] Switch RC to Offboard")

            if now_ns >= next_report_ns:

                print(
                    f"Phase={phase} | "
                    f"Mode={feedback.mode_name} | "
                    f"Displacement={displacement:.3f} m | "
                    f"Speed={state.world.velocity.norm():.3f} m/s | "
                    f"Sent={streamer.sent_count}",
                    flush=True,
                )

                next_report_ns = now_ns + 1_000_000_000

            time.sleep(0.001)

    finally:

        streamer.stop()

        print("\n========== HOLD STREAM RESULT ==========")

        for key, value in streamer.get_statistics().items():
            print(f"{key}: {value}")

        print("[STOP] Hold setpoint stream stopped")
