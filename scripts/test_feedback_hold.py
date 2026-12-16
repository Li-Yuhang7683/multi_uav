"""Offline fault-injection test for bounded feedback hold."""

import math
from types import SimpleNamespace

from state.vehicle_state import (
    Vector3,
    VehicleState,
    DataTimestamp,
    LocalKinematicState,
    WorldKinematicState,
    FlightState,
    EstimatorState,
    ResetState,
    AttitudeState,
    EulerAngles,
)

from state.coordinate_transform import CoordinateTransform
from safety.target_guard import FlightBounds, TargetGuard
from safety.safety_monitor import SafetyConfig, SafetyMonitor

from controller.offboard_state_machine import OffboardPhase
from controller.yaw_waypoint_navigator import YawWaypointNavigator
from controller.feedback_hold import poll_with_feedback_hold


START = Vector3(-0.30, -0.75, 0.60)
TARGET = Vector3(-0.75, -0.30, 0.60)
ZERO = Vector3(0.0, 0.0, 0.0)

STEP = 50_000_000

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

# Synthetic policy only: NOT a production timing recommendation.
monitor = SafetyMonitor(SafetyConfig(position_timeout_ms=100.0))


def make_state(
    now,
    position,
    *,
    position_ns=None,
    reset=10,
):

    ts = DataTimestamp(receive_time_ns=now)

    pts = DataTimestamp(
        receive_time_ns=(
            now if position_ns is None else position_ns
        )
    )

    state = VehicleState(
        name="body_4",
        sys_id=4,
        comp_id=1,
    )

    state.local = LocalKinematicState(
        position=transform.world_to_local_position(position),
        velocity=ZERO,
        timestamp=pts,
    )

    state.world = WorldKinematicState(
        position=position,
        velocity=ZERO,
        frame="WORLD_FLU",
        transform_valid=True,
        timestamp=pts,
    )

    state.flight = FlightState(
        armed=True,
        heartbeat_timestamp=ts,
        landed_timestamp=ts,
    )

    state.estimator = EstimatorState(
        horizontal_position_valid=True,
        vertical_position_valid=True,
        horizontal_velocity_valid=True,
        vertical_velocity_valid=True,
        attitude_valid=True,
        timestamp=ts,
    )

    state.reset = ResetState(
        odometry_reset_counter=reset,
        timestamp=ts,
    )

    state.attitude = AttitudeState(
        euler=EulerAngles(
            roll=0.0,
            pitch=0.0,
            yaw=0.0,
        ),
        angular_velocity=ZERO,
        euler_timestamp=ts,
        angular_velocity_timestamp=ts,
    )

    return state


def feedback(offboard=True):

    return SimpleNamespace(
        heartbeat_fresh=True,
        landed_state_fresh=True,
        armed=True,
        airborne=True,
        offboard=offboard,
    )


def prepare_navigation():

    now = 1_000_000_000
    packets = []

    def sender(x, y, z, *, yaw):

        packets.append(
            (Vector3(x, y, z), yaw)
        )

        return True

    nav = YawWaypointNavigator(
        vehicle_name="body_4",
        transform=transform,
        target_guard=guard,
        sender=sender,
        target_yaw_rad=0.0,
    )

    nav.monitor = monitor

    result = nav.start(
        make_state(now, START),
        TARGET,
        flight_authorized=True,
        airborne=True,
        offboard=False,
        now_ns=now,
    )

    offboard = False
    nav_ticks = 0

    for _ in range(300):

        now += STEP

        if result.phase == OffboardPhase.WAIT_OFFBOARD:
            offboard = True

        position = (
            transform.local_to_world_position(packets[-1][0])
            if packets else START
        )

        result = nav.update(
            make_state(now, position),
            flight_authorized=True,
            airborne=True,
            offboard=offboard,
            navigate_requested=True,
            now_ns=now,
        )

        assert result.phase != OffboardPhase.ABORTED, result.reason

        if result.phase == OffboardPhase.NAVIGATING:

            nav_ticks += 1

            if nav_ticks >= 5:
                break

    else:
        raise AssertionError("Failed to enter navigation")

    assert nav.yaw_aligned
    assert nav.last_sent_setpoint is not None

    return nav, packets, now


def run_case(case):

    print(f"\n========== {case} ==========")

    nav, packets, base = prepare_navigation()

    position = transform.local_to_world_position(
        nav.last_sent_setpoint[0]
    )

    # Simulate the first 100 ms without new position feedback.
    # Normal safety checks still accept the previous sample.
    for offset_ms in (50, 100):

        now = base + offset_ms * 1_000_000

        result = nav.update(
            make_state(
                now,
                position,
                position_ns=base,
            ),
            flight_authorized=True,
            airborne=True,
            offboard=True,
            now_ns=now,
        )

        assert result.phase == OffboardPhase.NAVIGATING

    held_command = nav.last_sent_setpoint
    old_trajectory = nav.trajectory
    before = len(packets)

    offsets = iter((150, 200, 250, 300, 350))

    last_offset = None

    def poll_once():

        nonlocal last_offset

        offset = next(offsets)
        last_offset = offset

        now = base + offset * 1_000_000

        actual_position = position
        position_ns = base
        offboard = True
        reset = 10

        if case in ("RECOVERY", "RECOVERY_ERROR"):

            if offset >= 250:

                position_ns = now

                actual_position = (
                    transform.local_to_world_position(
                        held_command[0]
                    )
                )

                if case == "RECOVERY_ERROR":

                    actual_position = Vector3(
                        actual_position.x + 0.15,
                        actual_position.y,
                        actual_position.z,
                    )

        if case == "MODE_EXIT" and offset >= 200:
            offboard = False

        if case == "RESET" and offset >= 200:
            reset = 11

        return (
            make_state(
                now,
                actual_position,
                position_ns=position_ns,
                reset=reset,
            ),
            feedback(offboard),
            now,
        )

    result = None
    error = None

    try:

        result = poll_with_feedback_hold(
            poll_once,
            nav,
            monitor,
            transmission_enabled=True,
            max_hold_age_ms=300.0,
        )

    except RuntimeError as exc:

        error = str(exc)

    # During the entire stale period, only the exact last
    # transmitted XYZ + Yaw is allowed.
    replayed = packets[before:]

    assert replayed
    assert all(p == held_command for p in replayed)

    assert nav.streamer.max_observed_gap_ns <= STEP

    print("[PASS] Exact previous XYZ + Yaw maintained")
    print("Replayed setpoints:", len(replayed))

    if case == "RECOVERY":

        assert error is None, error
        assert result is not None
        assert last_offset == 250
        assert len(replayed) == 2
        assert nav.streamer.running

        state, fb, now = result

        assert monitor.check_state(state, now).ready

        assert nav.trajectory is not old_trajectory
        assert nav.trajectory_started_ns == now

        expected_start = (
            transform.local_to_world_position(
                held_command[0]
            )
        )

        actual_start = (
            nav.trajectory.sample(0.0).position
        )

        assert math.dist(
            actual_start.as_tuple(),
            expected_start.as_tuple(),
        ) < 1e-8

        print("[PASS] Feedback recovered at 250 ms")
        print("[PASS] Trajectory starts from last sent reference")

        # Resume the actual navigation controller.
        result = nav.update(
            state,
            flight_authorized=True,
            airborne=True,
            offboard=True,
            navigate_requested=True,
            now_ns=now,
        )

        assert result.phase == OffboardPhase.NAVIGATING
        assert packets[-1] == held_command

        print("[PASS] Navigation resumed without target jump")

    elif case == "MODE_EXIT":

        assert error is None, error
        assert result[1].offboard is False
        assert last_offset == 200
        assert len(replayed) == 1
        assert not nav.streamer.running

        print("[PASS] Manual takeover has priority")
        print("[PASS] No replay after observed mode exit")

    else:

        expected = {
            "TIMEOUT": "FEEDBACK_HOLD_TIMEOUT",
            "RESET": "ESTIMATOR_RESET",
            "RECOVERY_ERROR": "RECOVERY_POSITION_ERROR",
        }[case]

        assert error is not None
        assert expected in error, error
        assert not nav.streamer.running

        if case == "TIMEOUT":
            assert last_offset == 300
            assert len(replayed) == 3

        print("[PASS]", expected)

        count = len(packets)

        nav.streamer.tick(
            held_command[0],
            now_ns=base + 400_000_000,
            yaw=held_command[1],
        )

        assert len(packets) == count

        print("[PASS] No transmission after abort")

    nav.streamer.stop()


def run_policy_boundary_cases():
    # Preserve the actual production default: stale -> abort with zero replay.
    nav, packets, base = prepare_navigation()
    position = transform.local_to_world_position(nav.last_sent_setpoint[0])
    count = len(packets)
    default_monitor = SafetyMonitor()
    for age in (2999, 3000):
        now = base + age * 1_000_000
        state = make_state(now, position, position_ns=base)
        assert default_monitor.check_state(state, now).ready

    now = base + 3_001_000_000
    state = make_state(now, position, position_ns=base)
    assert not default_monitor.check_state(state, now).ready
    try:
        poll_with_feedback_hold(
            lambda: (state, feedback(), now), nav, default_monitor,
            transmission_enabled=True,
        )
    except RuntimeError as exc:
        assert str(exc) == "FEEDBACK_HOLD_TIMEOUT", str(exc)
    else:
        raise AssertionError("Expired default window accepted")
    assert len(packets) == count
    assert not nav.streamer.running
    print("[PASS] Default freshness boundary and zero replay on expiry")

    # Reject invalid limits without attempting to poll or replay.
    for limit in (0.0, float("nan"), float("inf"), 3001.0):
        nav, packets, base = prepare_navigation()
        count = len(packets)
        def unexpected_poll():
            raise AssertionError("Invalid limit reached poll")
        try:
            poll_with_feedback_hold(
                unexpected_poll, nav, monitor,
                transmission_enabled=True, max_hold_age_ms=limit,
            )
        except ValueError:
            pass
        else:
            raise AssertionError("Invalid hold limit accepted")
        assert len(packets) == count
        assert not nav.streamer.running
    print("[PASS] Invalid hold limits fail closed")


run_policy_boundary_cases()

for case in (
    "RECOVERY",
    "TIMEOUT",
    "MODE_EXIT",
    "RESET",
    "RECOVERY_ERROR",
):
    run_case(case)

print("\n[PASS] All feedback hold tests passed")
print("Real UDP packets: 0")
