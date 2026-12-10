"""Ground-only cooperative formation mission preview."""

import argparse
import math
import select
import sys
import time
from copy import copy
from concurrent.futures import ThreadPoolExecutor

from pymavlink.dialects.v20 import common as mav

from communication.fleet_manager import FleetManager
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.vehicle_state import Vector3
from state.yaw_state import read_yaw_feedback, wrap_angle

from safety.safety_monitor import SafetyMonitor
from safety.target_guard import TargetGuard

from controller.flight_feedback import read_flight_feedback

from formation.leader_follower import FormationOffset

from formation.combined_motion import (
    MotionState,
    CombinedMotion,
    MotionLimits,
    norm,
)

from formation.separation_monitor import (
    SeparationSample,
    check_separation,
)

from formation.mission_state_machine import FormationMission

from scripts.run_uav_waypoints import (
    load_transform,
    load_flight_bounds,
)

from scripts.run_formation_transition import (
    ENDPOINTS,
    update_with_diagnostics,
)


NAMES = ("body_4", "body_5")
ZERO = Vector3(0.0, 0.0, 0.0)


def parse_args():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--preview-height",
        type=float,
        default=0.60,
    )

    parser.add_argument(
        "--test-clearance",
        type=float,
        default=0.40,
    )

    return parser.parse_args()


def fmt(v):

    return f"({v.x:+.3f}, {v.y:+.3f}, {v.z:+.3f})"


def check_endpoints(fleet):

    if set(fleet.vehicle_names) != set(NAMES):
        raise RuntimeError("UNEXPECTED_FLEET_MEMBERS")

    for name in NAMES:

        client = fleet.get_client(name)

        ip, port, sys_id = ENDPOINTS[name]

        if not (
            client.local_address == ("192.168.31.23", port)
            and client.remote_address == (ip, 14550)
            and client.target_system_id == sys_id
            and client.target_component_id == 1
        ):

            raise RuntimeError(
                name + ":ENDPOINT_MISMATCH"
            )


def ground_ready(fb):

    return (
        fb.armed is False
        and fb.airborne is False
        and fb.offboard is False
        and fb.heartbeat_fresh
        and fb.landed_state_fresh
    )


def initialize(fleet, world, monitor, transforms):

    requested = set()
    acknowledged = set()
    activated = set()

    deadline = time.monotonic() + 15.0

    while time.monotonic() < deadline:

        messages = fleet.poll(timeout=0.005)

        update_with_diagnostics(world, messages)

        now_ns = time.monotonic_ns()

        for received in messages:

            name = received.vehicle_name
            msg = received.message

            if (
                name in requested
                and msg.get_type() == "COMMAND_ACK"
                and msg.command
                == mav.MAV_CMD_SET_MESSAGE_INTERVAL
            ):

                client = fleet.get_client(name)

                if (
                    getattr(msg, "target_system", 0)
                    in (0, client.source_system_id)
                    and getattr(msg, "target_component", 0)
                    in (0, client.source_component_id)
                ):

                    if msg.result != mav.MAV_RESULT_ACCEPTED:
                        raise RuntimeError(
                            name + ":INTERVAL_REQUEST_REJECTED"
                        )

                    acknowledged.add(name)

        ready = set()

        for name in NAMES:

            state = world.get_state(name)

            fb = read_flight_feedback(state, now_ns)

            if fb.armed is True:

                raise RuntimeError(
                    name + ":VEHICLE_ARMED"
                )

            if not ground_ready(fb):
                continue

            if name not in requested:

                client = fleet.get_client(name)

                if not client.set_message_interval(
                    mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,
                    5.0,
                ):

                    raise RuntimeError(
                        name + ":INTERVAL_REQUEST_FAILED"
                    )

                requested.add(name)

                print(
                    f"[TX] {name}: ESTIMATOR_STATUS 5 Hz"
                )

            if name not in acknowledged:
                continue

            if name not in activated:

                try:

                    world.activate(
                        name,
                        now_ns=now_ns,
                    )

                except RuntimeError:
                    continue

                activated.add(name)

                print(
                    f"[PASS] {name}: transform activated"
                )

            if not world.is_active(name):

                raise RuntimeError(
                    name + ":TRANSFORM_LOST"
                )

            if not monitor.check_state(
                state, now_ns
            ).ready:
                continue

            try:

                read_yaw_feedback(
                    state,
                    transforms[name],
                    now_ns=now_ns,
                )

            except (RuntimeError, ValueError):
                continue

            ready.add(name)

        if ready == set(NAMES):

            print("[PASS] Both vehicles ready")
            return

    raise RuntimeError("FLEET_INITIALIZATION_TIMEOUT")


def read_ground_feedback(
    world,
    monitor,
    transforms,
    now_ns,
    clearance,
):

    states = {}
    yaws = {}
    samples = {}

    for name in NAMES:

        state = world.get_state(name)

        fb = read_flight_feedback(
            state, now_ns
        )

        if not ground_ready(fb):

            raise RuntimeError(
                name + ":INVALID_GROUND_STATE"
            )

        if not world.is_active(name):

            raise RuntimeError(
                name + ":TRANSFORM_INVALID"
            )

        result = monitor.check_state(
            state, now_ns
        )

        if not result.ready:

            raise RuntimeError(
                name + ":" + "|".join(result.reasons)
            )

        yaw = read_yaw_feedback(
            state,
            transforms[name],
            now_ns=now_ns,
        )

        w = state.world

        if (
            w.position is None
            or w.velocity is None
            or not w.position.is_finite()
            or not w.velocity.is_finite()
        ):

            raise RuntimeError(
                name + ":INVALID_KINEMATICS"
            )

        if (
            w.timestamp.receive_time_ns
            != state.local.timestamp.receive_time_ns
        ):

            raise RuntimeError(
                name + ":WORLD_LOCAL_SAMPLE_MISMATCH"
            )

        states[name] = state
        yaws[name] = yaw.world_yaw_rad

        samples[name] = SeparationSample(
            position=w.position,
            velocity=w.velocity,
            receive_time_ns=w.timestamp.receive_time_ns,
        )

    separation = check_separation(
        samples["body_4"],
        samples["body_5"],
        now_ns=now_ns,
        min_distance_m=clearance,
        prediction_horizon_s=1.5,
        timeout_ms=100.0,
        max_skew_ms=60.0,
    )

    if not separation.accepted:

        raise RuntimeError(
            "|".join(separation.reasons)
        )

    return states, yaws, separation


def make_initial_reference(
    states,
    yaws,
    preview_height,
):

    leader_position = states["body_4"].world.position

    # Shift both heights by the same amount.
    # Preserve the actual relative vertical offset.
    dz = preview_height - leader_position.z

    references = {}

    for name in NAMES:

        state = states[name]

        if norm(state.world.velocity) > 0.05:

            raise ValueError(
                name + ":GROUND_MOTION_NOT_STATIONARY"
            )

        p = state.world.position

        references[name] = MotionState(
            position=Vector3(
                p.x,
                p.y,
                p.z + dz,
            ),
            velocity=ZERO,
            acceleration=ZERO,
            yaw_rad=yaws[name],
            yaw_rate_rad_s=0.0,
            yaw_acceleration_rad_s2=0.0,
        )

    leader = references["body_4"]
    follower = references["body_5"]

    distance = math.hypot(
        follower.position.x-leader.position.x,
        follower.position.y-leader.position.y,
    )

    return CombinedMotion(
        leader=leader,
        follower=follower,
        horizontal_distance_m=distance,
    )


def check_initial_anchor(reference, current):

    for name, a, b in (
        ("body_4", reference.leader, current.leader),
        ("body_5", reference.follower, current.follower),
    ):

        if math.dist(
            a.position.as_tuple(),
            b.position.as_tuple(),
        ) > 0.05:

            raise ValueError(
                name + ":INITIAL_POSITION_CHANGED"
            )

        if abs(
            wrap_angle(a.yaw_rad-b.yaw_rad)
        ) > math.radians(5.0):

            raise ValueError(
                name + ":INITIAL_YAW_CHANGED"
            )


def parse_goal(parts):

    if len(parts) != 9:

        raise ValueError(
            "Expected X Y Z YAW DX DY DZ DYAW"
        )

    x, y, z, yaw, dx, dy, dz, dyaw = map(
        float, parts[1:]
    )

    if not all(math.isfinite(v) for v in (
        x, y, z, yaw, dx, dy, dz, dyaw
    )):

        raise ValueError("NONFINITE_GOAL")

    return (
        Vector3(x, y, z),
        math.radians(yaw),
        FormationOffset(
            dx,
            dy,
            dz,
            math.radians(dyaw),
        ),
    )


def log_fault(world, now_ns, reason):

    print("\n========== MISSION FAULT ==========")

    print("Reason:", reason)
    print("Unix time:", time.time())

    arrivals = {}

    for name in NAMES:

        state = world.get_state(name)

        print("\nVehicle:", name)

        for label, timestamp in (
            ("WORLD", state.world.timestamp),
            ("LOCAL", state.local.timestamp),
            ("ATTITUDE", state.attitude.euler_timestamp),
            ("ODOMETRY", state.reset.timestamp),
            ("ESTIMATOR", state.estimator.timestamp),
            ("HEARTBEAT", state.flight.heartbeat_timestamp),
        ):

            print(
                label,
                "age(ms):",
                timestamp.age_ms(now_ns),
            )

        arrivals[name] = (
            state.world.timestamp.receive_time_ns
        )

        print(
            "Position source ms:",
            state.local.timestamp.time_boot_ms,
        )

        print(
            "Reset counter:",
            state.reset.odometry_reset_counter,
        )

        print(
            "Transform active:",
            world.is_active(name),
        )

    t4 = arrivals["body_4"]
    t5 = arrivals["body_5"]

    if t4 is not None and t5 is not None:

        skew = abs(t4-t5)/1e6

        print(
            f"\nPosition receive skew: {skew:.3f} ms"
        )

        if t4 != t5:

            older = (
                "body_4" if t4 < t5
                else "body_5"
            )

            print("OLDER FEEDBACK:", older)

    print("==================================", flush=True)


def report(mission, states, separation):

    print("\n========== FORMATION MISSION ==========")

    print("Phase:", mission.phase)

    if mission.plan is not None:

        print(
            f"Plan duration: "
            f"{mission.plan.duration:.3f} s"
        )

        if mission.phase == "RUNNING":

            progress = (
                100.0 * mission.elapsed_s
                / mission.plan.duration
            )

            print(f"Progress: {progress:.2f}%")

    for name in NAMES:

        print(
            f"{name} actual:",
            fmt(states[name].world.position),
        )

    if mission.reference is not None:

        for name, ref in (
            ("body_4", mission.reference.leader),
            ("body_5", mission.reference.follower),
        ):

            print(f"\n{name} virtual reference:")

            print("  Position:", fmt(ref.position))

            print(
                f"  Yaw: "
                f"{math.degrees(ref.yaw_rad):+.2f} deg"
            )

            print(
                f"  Speed: {norm(ref.velocity):.5f} m/s"
            )

            print(
                "  Acceleration: "
                f"{norm(ref.acceleration):.5f} m/s^2"
            )

        print(
            "\nReference separation: "
            f"{mission.reference.horizontal_distance_m:.4f} m"
        )

    print(
        "Actual separation: "
        f"{separation.horizontal_distance_m:.4f} m"
    )

    print(
        "Predicted actual separation: "
        f"{separation.predicted_min_distance_m:.4f} m"
    )

    print(
        "Receive skew: "
        f"{separation.receive_skew_ms:.3f} ms"
    )

    print("Actual safety check: PASS")

    print("Position transmission: DISABLED")

    print("======================================", flush=True)


def compute_plan_async(candidate, command, initial, goal):

    t0 = time.monotonic()

    if command == "plan":
        candidate.prepare(initial, *goal)
    else:
        candidate.replan(*goal)

    return candidate, time.monotonic() - t0


def main():

    args = parse_args()

    if not (
        math.isfinite(args.preview_height)
        and args.preview_height > 0
    ):

        raise ValueError("INVALID_PREVIEW_HEIGHT")

    limits = MotionLimits(
        min_horizontal_distance_m=args.test_clearance
    )

    fleet = FleetManager("config/vehicles.json")

    check_endpoints(fleet)

    transforms = {
        name: load_transform(name)
        for name in NAMES
    }

    world = WorldStateManager(
        StateManager(fleet),
        "config/transforms.json",
    )

    monitor = SafetyMonitor()

    bounds, verified = load_flight_bounds()

    guard = TargetGuard(bounds)

    mission = FormationMission(
        guard, limits
    )

    first_start_pending = True

    executor = ThreadPoolExecutor(max_workers=1)

    pending = None
    pending_max_gap_ms = 0.0
    last_poll_ns = None

    next_report = 0.0

    last_phase = "IDLE"
    last_feedback_error = None

    print("========== FORMATION MISSION PREVIEW ==========")
    print("Ground-only operation")
    print("Bounds verified:", verified)
    print("Position transmission: DISABLED")
    print("Flight execution: NOT AVAILABLE")

    try:

        fleet.open()

        initialize(
            fleet,
            world,
            monitor,
            transforms,
        )

        print("\nCommands:")
        print("  plan X Y Z YAW DX DY DZ DYAW")
        print("  start")
        print("  stop")
        print("  replan X Y Z YAW DX DY DZ DYAW")
        print("  status")
        print("  quit\n")

        print("mission> ", end="", flush=True)

        while True:

            poll_ns = time.monotonic_ns()

            if pending is not None and last_poll_ns is not None:

                pending_max_gap_ms = max(
                    pending_max_gap_ms,
                    (poll_ns-last_poll_ns)/1e6,
                )

            last_poll_ns = poll_ns

            messages = fleet.poll(timeout=0.005)

            update_with_diagnostics(
                world, messages
            )

            now_ns = time.monotonic_ns()
            now_s = now_ns / 1e9

            # Permanent transform loss or detected
            # arming terminates this ground session.
            for name in NAMES:

                if not world.is_active(name):

                    raise RuntimeError(
                        name + ":TRANSFORM_INVALIDATED"
                    )

                state = world.get_state(name)

                if state.flight.armed is True:

                    raise RuntimeError(
                        name + ":VEHICLE_ARMED"
                    )

            feedback_ok = False

            try:

                states, yaws, separation = (
                    read_ground_feedback(
                        world,
                        monitor,
                        transforms,
                        now_ns,
                        args.test_clearance,
                    )
                )

                feedback_ok = True
                last_feedback_error = None

            except (RuntimeError, ValueError) as exc:

                reason = str(exc)

                if (
                    mission.phase != "IDLE"
                    or reason != last_feedback_error
                ):

                    log_fault(
                        world, now_ns, reason
                    )

                last_feedback_error = reason

                if mission.phase != "IDLE" or pending is not None:

                    mission.abort(reason)

            if feedback_ok:

                if mission.phase != "IDLE":

                    mission.tick(
                        now_s,
                        safety_ok=True,
                    )

            if mission.phase == "ABORTED":

                print("[ABORTED]", mission.reason)
                break

            if pending is not None and pending[0].done():

                future, command, original_phase = pending

                pending = None

                try:

                    candidate, planning_time = future.result()

                    if not feedback_ok:
                        raise ValueError("FEEDBACK_NOT_READY")

                    if mission.phase != original_phase:
                        raise ValueError("MISSION_PHASE_CHANGED")

                    if command == "plan":

                        current = make_initial_reference(
                            states,
                            yaws,
                            args.preview_height,
                        )

                        check_initial_anchor(
                            candidate.reference,
                            current,
                        )

                    candidate.last_time_s = now_s

                    # Commit only after successful validation.
                    mission = candidate

                    print(
                        "[ACK] Async plan ready:",
                        mission.plan.direction,
                        f"{mission.plan.duration:.3f} s",
                    )

                    print(
                        f"Planning time: {planning_time:.3f} s"
                    )

                except (RuntimeError, ValueError) as exc:

                    print("[REJECTED] Async planning:", exc)

                print(
                    "Max main-loop gap during planning:",
                    f"{pending_max_gap_ms:.3f} ms",
                    flush=True,
                )

                next_report = 0.0

            if mission.phase != last_phase:

                print(
                    f"[STATE] {last_phase} -> "
                    f"{mission.phase}"
                )

                last_phase = mission.phase
                next_report = 0.0

            if select.select(
                [sys.stdin], [], [], 0
            )[0]:

                line = sys.stdin.readline()

                if not line:
                    break

                parts = line.strip().split()

                if not parts:
                    continue

                command = parts[0].lower()

                if command == "quit":
                    break

                try:

                    if command == "status":

                        next_report = 0.0

                    else:

                        if not feedback_ok:

                            raise ValueError(
                                "FEEDBACK_NOT_READY"
                            )

                        if pending is not None:
                            raise ValueError("PLANNING_IN_PROGRESS")

                        if command == "plan":

                            if mission.phase != "IDLE":
                                raise ValueError("MISSION_NOT_IDLE")

                            goal = parse_goal(parts)

                            initial = make_initial_reference(
                                states,
                                yaws,
                                args.preview_height,
                            )

                            future = executor.submit(
                                compute_plan_async,
                                copy(mission),
                                "plan",
                                initial,
                                goal,
                            )

                            pending = (
                                future,
                                "plan",
                                mission.phase,
                            )

                            pending_max_gap_ms = 0.0

                            print("[PLANNING] Async planning started")

                        elif (
                            command == "start"
                            and len(parts) == 1
                        ):

                            if first_start_pending:

                                if mission.phase != "READY":

                                    raise ValueError(
                                        "MISSION_NOT_READY"
                                    )

                                current = make_initial_reference(
                                    states,
                                    yaws,
                                    args.preview_height,
                                )

                                check_initial_anchor(
                                    mission.reference,
                                    current,
                                )

                            if mission.start(
                                now_s,
                                approved=True,
                                safety_ok=True,
                            ):

                                first_start_pending = False

                                print(
                                    "[ACK] Virtual mission started"
                                )

                        elif (
                            command == "stop"
                            and len(parts) == 1
                        ):

                            t0 = time.monotonic()

                            if mission.request_stop(
                                now_s,
                                safety_ok=True,
                            ):

                                print(
                                    "[ACK] Smooth stop:",
                                    f"{mission.stop_plan.stop_duration_s:.3f} s",
                                )

                                print(
                                    "Stop planning time:",
                                    f"{time.monotonic()-t0:.3f} s",
                                )

                        elif command == "replan":

                            if mission.phase not in (
                                "STOPPED", "COMPLETED"
                            ):
                                raise ValueError("MISSION_NOT_STOPPED")

                            goal = parse_goal(parts)

                            future = executor.submit(
                                compute_plan_async,
                                copy(mission),
                                "replan",
                                None,
                                goal,
                            )

                            pending = (
                                future,
                                "replan",
                                mission.phase,
                            )

                            pending_max_gap_ms = 0.0

                            print("[PLANNING] Async replanning started")

                        else:

                            raise ValueError(
                                "UNKNOWN_OR_INVALID_COMMAND"
                            )

                        next_report = 0.0

                except (RuntimeError, ValueError) as exc:

                    print("[REJECTED]", exc)

                # Return to polling before reporting
                # or processing another command.
                continue

            if (
                feedback_ok
                and now_s >= next_report
            ):

                report(
                    mission,
                    states,
                    separation,
                )

                next_report = now_s + 2.0

    except KeyboardInterrupt:

        mission.abort("USER_INTERRUPTED")

        print("\n[STOP] User interrupted")

    except (RuntimeError, ValueError) as exc:

        mission.abort(str(exc))

        log_fault(
            world,
            time.monotonic_ns(),
            str(exc),
        )

        print("[ABORTED]", mission.reason)

    finally:

        for name in NAMES:

            client = fleet.get_client(name)

            print(
                name,
                "Position targets sent:",
                client.stats["TX_LOCAL_POSITION_TARGET"],
            )

        fleet.close()

        if pending is not None:
            pending[0].cancel()

        executor.shutdown(
            wait=True,
            cancel_futures=True,
        )

        print("Final mission phase:", mission.phase)
        print("[STOP] Formation mission preview exited")


if __name__ == "__main__":

    main()
