"""Full offline integration test. No real UDP transmission."""

import io
import math

from contextlib import redirect_stdout
from types import SimpleNamespace
from unittest.mock import patch

from state.vehicle_state import (
    Vector3,
    VehicleState,
    DataTimestamp,
    LocalKinematicState,
    WorldKinematicState,
    FlightState,
    EstimatorState,
    ResetState,
)

from state.coordinate_transform import CoordinateTransform
from safety.target_guard import FlightBounds, TargetGuard
from controller.offboard_state_machine import OffboardPhase
from controller.waypoint_navigator import WaypointNavigator
from controller.waypoint_session import build_route
import controller.waypoint_session as session

START = Vector3(-0.30, -0.75, 0.60)
ZERO = Vector3(0.0, 0.0, 0.0)

STEP_NS = 50_000_000

transform = CoordinateTransform(
    local_x_yaw_rad=0.0,
    translation=ZERO,
)

guard = TargetGuard(
    FlightBounds(
        minimum=Vector3(-1.03, -1.48, 0.10),
        maximum=Vector3(0.43, -0.03, 1.30),
        margin_m=0.05,
        world_frame="WORLD_FLU",
    )
)


def make_state(now_ns, position, velocity, reset=10):

    timestamp = DataTimestamp(
        receive_time_ns=now_ns,
    )

    state = VehicleState(
        name="body_4",
        sys_id=4,
        comp_id=1,
    )

    state.local = LocalKinematicState(
        position=transform.world_to_local_position(position),
        velocity=Vector3(
            velocity.x,
            -velocity.y,
            -velocity.z,
        ),
        timestamp=timestamp,
    )

    state.world = WorldKinematicState(
        position=position,
        velocity=velocity,
        frame="WORLD_FLU",
        transform_valid=True,
        timestamp=timestamp,
    )

    state.flight = FlightState(
        armed=True,
        heartbeat_timestamp=timestamp,
        landed_timestamp=timestamp,
    )

    state.estimator = EstimatorState(
        horizontal_position_valid=True,
        vertical_position_valid=True,
        horizontal_velocity_valid=True,
        vertical_velocity_valid=True,
        attitude_valid=True,
        timestamp=timestamp,
    )

    state.reset = ResetState(
        odometry_reset_counter=reset,
        timestamp=timestamp,
    )

    return state


def feedback(offboard=False):

    return SimpleNamespace(
        heartbeat_fresh=True,
        landed_state_fresh=True,
        armed=True,
        airborne=True,
        offboard=offboard,
        main_mode=6 if offboard else 3,
        mode_name="OFFBOARD" if offboard else "POSCTL",
    )


def run_case(fault=None):

    now_ns = 1_000_000_000
    position = START
    last_reference = START

    sent = []
    offboard = False
    offboard_entries = 0

    fault_injected = False
    cutoff_count = None

    def sender(x, y, z):

        nonlocal last_reference

        local = Vector3(x, y, z)

        world = transform.local_to_world_position(local)

        assert guard.check_target(
            world,
            frame="WORLD_FLU",
        ).accepted

        last_reference = world

        sent.append((now_ns, world))

        return True

    navigator = WaypointNavigator(
        vehicle_name="body_4",
        transform=transform,
        target_guard=guard,
        sender=sender,
    )

    original_streamer = navigator.streamer

    def poll_state():

        nonlocal now_ns
        nonlocal position
        nonlocal offboard
        nonlocal offboard_entries
        nonlocal fault_injected
        nonlocal cutoff_count

        now_ns += STEP_NS

        previous = position

        # Ideal tracking of the previous reference.
        position = last_reference

        dt = STEP_NS / 1e9

        velocity = Vector3(
            (position.x - previous.x) / dt,
            (position.y - previous.y) / dt,
            (position.z - previous.z) / dt,
        )

        phase = navigator.fsm.phase

        if (
            phase == OffboardPhase.WAIT_OFFBOARD
            and not offboard
        ):
            offboard = True
            offboard_entries += 1

        reset = 10

        # Simulate early manual takeover.
        if (
            fault == "MODE_EXIT"
            and phase == OffboardPhase.NAVIGATING
            and not fault_injected
        ):
            fault_injected = True
            cutoff_count = len(sent)
            offboard = False

        # Simulate an estimator reset during navigation.
        if (
            fault == "RESET"
            and phase == OffboardPhase.NAVIGATING
        ):
            fault_injected = True
            reset = 11

        # Simulate manual takeover only after returning to A.
        if (
            fault is None
            and navigator.completed
            and navigator.target == START
        ):
            cutoff_count = len(sent)
            offboard = False

        state = make_state(
            now_ns,
            position,
            velocity,
            reset=reset,
        )

        return state, feedback(offboard), now_ns

    fake_clock = SimpleNamespace(
        monotonic=lambda: now_ns / 1e9,
        sleep=lambda _: None,
    )

    authorization = SimpleNamespace(
        authorized=True,
        reasons=(),
    )

    output = io.StringIO()

    result = None
    error = None

    try:
        with redirect_stdout(output):
            with patch.object(
                session,
                "time",
                fake_clock,
            ):
                result = session.run_waypoint_session(
                    navigator=navigator,
                    state=make_state(
                        now_ns,
                        START,
                        ZERO,
                    ),
                    feedback=feedback(False),
                    now_ns=now_ns,
                    authorization=authorization,
                    poll_state=poll_state,
                )

    except RuntimeError as exc:
        error = str(exc)

    log = output.getvalue()

    assert navigator.streamer is original_streamer
    assert not navigator.streamer.running
    assert offboard_entries == 1

    if fault is None:

        assert error is None, error
        assert result == "COMPLETED", log

        # Verify every waypoint was reached in order.
        cursor = 0

        for name in ("P1", "P2", "P3", "P4", "A"):

            marker = f"[PASS] Waypoint {name} reached"

            index = log.find(marker, cursor)

            assert index >= 0, marker

            cursor = index + len(marker)

            print(marker)

        assert navigator.completed
        assert navigator.target == START
        assert sent[-1][1] == START
        assert len(sent) == cutoff_count

        gaps = [
            (b[0] - a[0]) / 1e6
            for a, b in zip(sent, sent[1:])
        ]

        assert gaps
        assert max(gaps) <= 50.001

        print("[PASS] All five legs completed")
        print("[PASS] Initial position recovered")
        print("[PASS] Single Offboard session")
        print("[PASS] Original streamer preserved")

        print("Sent targets:", len(sent))
        print(f"Maximum send gap: {max(gaps):.3f} ms")
        print(f"Simulated duration: {(now_ns-1e9)/1e9:.2f} s")

        print("[PASS] Continuous setpoint stream")
        print("[PASS] Final Position handover")

    elif fault == "MODE_EXIT":

        assert fault_injected
        assert error is None, error
        assert result == "MODE_EXIT"
        assert len(sent) == cutoff_count

        print("[PASS] Early manual takeover")
        print("[PASS] No target sent after mode exit")

    elif fault == "RESET":

        assert fault_injected
        assert error is not None
        assert "ESTIMATOR_RESET" in error, error

        print("[PASS] Estimator reset abort")
        print("[PASS] Stream stopped after abort")


print("========== NORMAL ROUTE TEST ==========")
run_case()

print("\n========== MODE EXIT TEST ==========")
run_case("MODE_EXIT")

print("\n========== RESET TEST ==========")
run_case("RESET")

print("\n[PASS] All waypoint integration tests passed")
print("Real UDP packets: 0")
