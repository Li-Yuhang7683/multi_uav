import argparse
import math
import time

from communication.fleet_manager import FleetManager
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.yaw_state import read_yaw_feedback, yaw_error

from controller.flight_feedback import read_flight_feedback
from controller.hover_readiness import HoverReadiness
from controller.setpoint_streamer import SetpointStreamer

from formation.mission_console import MissionConsole

from formation.stopped_readiness import (
    StoppedReadiness,
)

from formation.mission_state_machine import (
    FormationMission,
)

from formation.mission_reference import (
    locked_to_motion,
    motion_to_targets,
)

from formation.combined_motion import MotionLimits

from scripts.run_formation_mission import parse_goal

from formation.translation_reference import (
    TranslationReference,
)

from formation.separation_monitor import (
    SeparationSample,
    check_separation,
)

from safety.safety_monitor import SafetyMonitor
from safety.target_guard import TargetGuard

from scripts.run_body_4 import (
    load_flight_bounds,
    evaluate_flight_authorization,
)

from scripts.run_uav_waypoints import (
    HANDOVER_VERIFIED,
    RESET_INTERLOCK_TESTED,
)

from scripts.run_formation_mission import (
    NAMES,
    check_endpoints,
    initialize,
)

from scripts.run_formation_transition import (
    update_with_diagnostics,
)


MIN_SEPARATION = 0.40
MAX_HOLD_DRIFT = 0.10
MAX_YAW_DRIFT = math.radians(15.0)

POSITION_TIMEOUT_MS = 3000.0
MAX_RECEIVE_SKEW_MS = 500.0
COMM_OBSERVE_S = 5.0
RECOVERY_STABLE_S = 1.0

HOLD_DURATION_S = 3.0


def main():

    parser = argparse.ArgumentParser(
        description="Dual UAV live formation hold"
    )

    parser.add_argument(
        "--execute",
        action="store_true",
    )

    parser.add_argument(
        "--heading-confirmed",
        action="store_true",
    )

    parser.add_argument(
        "--ground-check",
        action="store_true",
    )

    parser.add_argument(
        "--lock-only",
        action="store_true",
        help="Validate hover and lock targets without sending setpoints",
    )

    parser.add_argument(
        "--translate-x",
        type=float,
        default=0.0,
    )

    parser.add_argument(
        "--translate-y",
        type=float,
        default=0.0,
    )

    parser.add_argument(
        "--translate-z",
        type=float,
        default=0.0,
    )

    parser.add_argument(
        "--mission-goal",
        nargs=8,
        type=float,
        metavar=(
            "X", "Y", "Z", "YAW",
            "DX", "DY", "DZ", "DYAW",
        ),
        default=None,
    )

    parser.add_argument(
        "--interactive",
        action="store_true",
        help="Initialize command-driven formation mission",
    )

    args = parser.parse_args()

    mission_requested = args.mission_goal is not None

    if mission_requested:

        if not all(
            math.isfinite(v)
            for v in args.mission_goal
        ):
            parser.error("NONFINITE_MISSION_GOAL")

        if not args.lock_only:
            parser.error(
                "Unified mission execution not yet verified; "
                "use --lock-only"
            )

        if any(v != 0.0 for v in (
            args.translate_x,
            args.translate_y,
            args.translate_z,
        )):
            parser.error(
                "Mission and translation are mutually exclusive"
            )

    if not all(math.isfinite(v) for v in (
        args.translate_x,
        args.translate_y,
        args.translate_z,
    )):
        parser.error("Invalid translation input")

    translation_requested = (
        math.hypot(
            args.translate_x,
            args.translate_y,
            args.translate_z,
        ) > 0.0
    )

    if args.interactive:

        if mission_requested or translation_requested:
            parser.error(
                "Interactive mode cannot use preset goals"
            )

        if args.ground_check:
            parser.error(
                "Interactive mode cannot use ground-check"
            )

        if not args.lock_only and not (
            args.execute and args.heading_confirmed
        ):
            parser.error(
                "Interactive flight requires explicit authorization"
            )

    # Live translation remains disabled during integration.
    if translation_requested and not args.lock_only:
        parser.error(
            "Live translation not yet verified; "
            "translation planning requires --lock-only"
        )

    if args.lock_only and (args.execute or args.ground_check):
        parser.error("Lock-only must run independently")

    if args.ground_check and args.execute:
        parser.error("Ground check cannot execute flight")

    if not args.ground_check and not args.lock_only and not (
        args.execute
        and args.heading_confirmed
    ):
        parser.error(
            "Explicit execution authorization required"
        )

    bounds, verified = load_flight_bounds()

    if not verified:
        raise RuntimeError("FLIGHT_BOUNDS_UNVERIFIED")

    fleet = FleetManager("config/vehicles.json")
    check_endpoints(fleet)

    world = WorldStateManager(
        StateManager(fleet),
        "config/transforms.json",
    )

    transforms = world.transforms
    monitor = SafetyMonitor()
    guard = TargetGuard(bounds)

    hover = {
        name: HoverReadiness(max_speed_mps=0.10)
        for name in NAMES
    }

    targets = {}
    streamers = {}

    source_floor = {}
    source_diag = {}
    last_source = {}

    phase = "INITIALIZE"
    result = "ABORTED"

    transmission_started = False

    mission = None
    mission_console = None

    mission_limits = MotionLimits(
        max_velocity=0.15,
        max_acceleration=0.15,
        max_yaw_rate_deg=20.0,
        max_yaw_acceleration_deg=40.0,
        min_horizontal_distance_m=0.60,
    )

    def poll():

        messages = fleet.poll(timeout=0.005)

        update_with_diagnostics(
            world,
            messages,
        )

        return time.monotonic_ns()

    def stop_streams():

        for streamer in streamers.values():
            streamer.stop()

    def read_states(now_ns):

        data = {}
        samples = {}

        for name in NAMES:

            state = world.get_state(name)

            if not world.is_active(name):
                raise RuntimeError(
                    name + ":TRANSFORM_INVALIDATED"
                )

            feedback = read_flight_feedback(
                state,
                now_ns,
            )

            safety = monitor.check_state(
                state,
                now_ns,
            )

            if not safety.ready:
                raise RuntimeError(
                    name + ":" + "|".join(safety.reasons)
                )

            stamp = state.local.timestamp

            if (
                stamp.time_boot_ms is None
                or stamp.receive_time_ns is None
            ):
                raise RuntimeError(
                    name + ":SOURCE_TIME_MISSING"
                )

            if (
                state.world.timestamp.receive_time_ns
                != stamp.receive_time_ns
            ):
                raise RuntimeError(
                    name + ":WORLD_LOCAL_SAMPLE_MISMATCH"
                )

            pair = (
                stamp.time_boot_ms,
                stamp.receive_time_ns,
            )

            offset_ms = (
                stamp.receive_time_ns / 1e6
                - stamp.time_boot_ms
            )

            if last_source.get(name) != pair:

                source_floor[name] = min(
                    source_floor.get(name, offset_ms),
                    offset_ms,
                )

                last_source[name] = pair

            lag_ms = offset_ms - source_floor[name]
            bad = lag_ms > POSITION_TIMEOUT_MS

            previous = source_diag.get(name)

            if (
                previous is None
                or bad != previous[3]
                or now_ns - previous[0] >= 1_000_000_000
            ):

                source_delta = (
                    stamp.time_boot_ms - previous[1]
                    if previous is not None
                    else 0.0
                )

                receive_delta = (
                    (stamp.receive_time_ns - previous[2]) / 1e6
                    if previous is not None
                    else 0.0
                )

                age_ms = (
                    now_ns - stamp.receive_time_ns
                ) / 1e6

                print(
                    f"[SOURCE DIAG] {name} "
                    f"boot_ms={stamp.time_boot_ms} "
                    f"offset_ms={offset_ms:.3f} "
                    f"floor_ms={source_floor[name]:.3f} "
                    f"lag_ms={lag_ms:.3f} "
                    f"age_ms={age_ms:.3f} "
                    f"source_delta_ms={source_delta:.3f} "
                    f"receive_delta_ms={receive_delta:.3f} "
                    f"excess={bad}",
                    flush=True,
                )

                source_diag[name] = (
                    now_ns,
                    stamp.time_boot_ms,
                    stamp.receive_time_ns,
                    bad,
                )

            if (
                offset_ms - source_floor[name]
                > POSITION_TIMEOUT_MS
            ):
                raise RuntimeError(
                    name + ":SOURCE_LAG_EXCESS"
                )

            yaw = read_yaw_feedback(
                state,
                transforms[name],
                now_ns=now_ns,
            )

            position_check = guard.check_target(
                state.world.position,
                frame=state.world.frame,
            )

            samples[name] = SeparationSample(
                state.world.position,
                state.world.velocity,
                state.world.timestamp.receive_time_ns,
            )

            data[name] = (
                state,
                feedback,
                safety,
                position_check,
                yaw,
            )

        separation = check_separation(
            samples[NAMES[0]],
            samples[NAMES[1]],
            now_ns=now_ns,
            min_distance_m=MIN_SEPARATION,
            timeout_ms=POSITION_TIMEOUT_MS,
            max_skew_ms=MAX_RECEIVE_SKEW_MS,
        )

        if not separation.accepted:
            raise RuntimeError(
                "|".join(separation.reasons)
            )

        return data, separation

    try:

        fleet.open()

        for name in NAMES:

            client = fleet.get_client(name)

            print(
                name,
                client.local_address,
                "->",
                client.remote_address,
                flush=True,
            )

        initialize(
            fleet,
            world,
            monitor,
            transforms,
        )

        if args.ground_check:
            now_ns = poll()
            data, separation = read_states(now_ns)

            for name, values in data.items():
                state, fb, safety, pos, yaw = values

                if fb.armed is not False:
                    raise RuntimeError(name + ":NOT_DISARMED")

                print(
                    "[PASS]", name,
                    "WORLD:", state.world.position.as_tuple(),
                    "YAW:", math.degrees(yaw.world_yaw_rad),
                    flush=True,
                )

            print(
                "Initial separation:",
                separation.horizontal_distance_m,
                "m",
            )

            print("[PASS] LIVE INITIALIZATION")
            result = "GROUND_CHECK_PASS"
            return 0

        initial_resets = {
            name: world.get_state(name).reset.odometry_reset_counter
            for name in NAMES
        }

        initial_reset_events = world.state_manager.stats["ESTIMATOR_RESET"]
        initial_backward_events = world.state_manager.stats["BACKWARD_TIMESTAMP"]

        recovery_deadline = None
        recovery_good_since = None

        phase = "WAIT_HOVER"

        print(
            "[PHASE] WAIT_HOVER",
            flush=True,
        )

        print(
            "[ACTION] Manual Position-mode hover",
            flush=True,
        )

        ground_reset_recovery_ns = None
        reset_budget = {}

        deadline = time.monotonic() + 90.0
        report_time = 0.0

        while time.monotonic() < deadline:

            if recovery_deadline is None:
                reset_budget.clear()

            now_ns = poll()

            if (
                args.lock_only
                and recovery_deadline is not None
                and time.monotonic() >= recovery_deadline
            ):
                raise RuntimeError("COMM_RECOVERY_TIMEOUT")

            inactive = [
                name for name in NAMES
                if not world.is_active(name)
            ]

            if not args.lock_only and (
                inactive
                or ground_reset_recovery_ns is not None
            ):

                manager = world.state_manager

                if transmission_started:
                    raise RuntimeError(
                        "ACTIVE_CONTROL_RECOVERY_FORBIDDEN"
                    )

                if (
                    manager.stats["BACKWARD_TIMESTAMP"]
                    != initial_backward_events
                ):
                    raise RuntimeError(
                        "BACKWARD_TIMESTAMP_FAULT"
                    )

                if ground_reset_recovery_ns is None:

                    if (
                        manager.stats["ESTIMATOR_RESET"]
                        == initial_reset_events
                    ):
                        raise RuntimeError(
                            "TRANSFORM_INVALIDATED:"
                            + ",".join(inactive)
                        )

                    ground_reset_recovery_ns = now_ns
                    recovery_deadline = (
                        time.monotonic() + 3.0
                    )

                    print(
                        "[GROUND RESET RECOVERY]",
                        inactive,
                        flush=True,
                    )

                if time.monotonic() >= recovery_deadline:
                    raise RuntimeError(
                        "COMM_RECOVERY_TIMEOUT"
                    )

                ground_confirmed = True

                for name in NAMES:

                    state = world.get_state(name)
                    fb = read_flight_feedback(
                        state, now_ns
                    )

                    if (
                        fb.armed is True
                        or fb.airborne is True
                        or fb.offboard is True
                    ):
                        raise RuntimeError(
                            name
                            + ":GROUND_RECOVERY_NOT_ALLOWED"
                        )

                    heartbeat_rx = (
                        state.flight.heartbeat_timestamp
                        .receive_time_ns
                    )

                    landed_rx = (
                        state.flight.landed_timestamp
                        .receive_time_ns
                    )

                    if not (
                        fb.armed is False
                        and fb.airborne is False
                        and fb.offboard is False
                        and fb.heartbeat_fresh
                        and fb.landed_state_fresh
                        and heartbeat_rx is not None
                        and landed_rx is not None
                        and heartbeat_rx
                        > ground_reset_recovery_ns
                        and landed_rx
                        > ground_reset_recovery_ns
                    ):
                        ground_confirmed = False

                if not ground_confirmed:
                    continue

                if not inactive:

                    if not all(
                        world.get_state(name)
                        .world.transform_valid
                        and world.get_state(name)
                        .world.timestamp.is_fresh(
                            100.0, now_ns
                        )
                        for name in NAMES
                    ):
                        continue

                    ground_reset_recovery_ns = None
                    recovery_deadline = None
                    recovery_good_since = None

                    print(
                        "[PASS] GROUND RESET RECOVERED",
                        flush=True,
                    )

            if inactive:

                recovery_good_since = None

                if (
                    not args.lock_only
                    and ground_reset_recovery_ns is None
                ):
                    raise RuntimeError(
                        "TRANSFORM_INVALIDATED:" + ",".join(inactive)
                    )

                for detector in hover.values():
                    detector.reset()

                if recovery_deadline is None:

                    recovery_deadline = time.monotonic() + COMM_OBSERVE_S

                    print(
                        "[RECOVERY] Waiting up to 5s:",
                        inactive,
                        flush=True,
                    )

                if time.monotonic() >= recovery_deadline:
                    raise RuntimeError("COMM_RECOVERY_TIMEOUT")

                if (
                    world.state_manager.stats["ESTIMATOR_RESET"]
                    != initial_reset_events
                    or world.state_manager.stats["BACKWARD_TIMESTAMP"]
                    != initial_backward_events
                ):
                    if (
                        args.lock_only
                        or ground_reset_recovery_ns is not None
                    ):

                        manager = world.state_manager

                        print(
                            "[RESET DIAGNOSTIC] Collecting feedback for up to 2s",
                            flush=True,
                        )

                        diagnostic_deadline = min(
                            time.monotonic() + 2.0,
                            recovery_deadline,
                        )

                        while time.monotonic() < diagnostic_deadline:

                            if not (
                                manager._pending_reset_checks
                                or manager._pending_reset_yaw_checks
                            ):
                                break

                            poll()

                        for name in NAMES:

                            diagnostic = manager.reset_diagnostics.get(name)

                            if diagnostic is not None:

                                print(
                                    "[RESET POSITION SUMMARY]",
                                    name,
                                    "Counter:",
                                    diagnostic["counter_before"],
                                    "->",
                                    diagnostic["counter_after"],
                                    "Jump(m):",
                                    diagnostic["jump_m"],
                                    "Result:",
                                    diagnostic["result"],
                                    flush=True,
                                )

                        if manager._pending_reset_checks:
                            print(
                                "[RESET DIAGNOSTIC] Position data incomplete",
                                flush=True,
                            )

                    manager = world.state_manager

                    if (
                        not args.lock_only
                        and ground_reset_recovery_ns is None
                    ):
                        raise RuntimeError("RESET_OR_TIMESTAMP_FAULT")

                    if (
                        manager.stats["BACKWARD_TIMESTAMP"]
                        != initial_backward_events
                    ):
                        raise RuntimeError("BACKWARD_TIMESTAMP_FAULT")

                    from state.state_manager import (
                        validate_reset_history,
                    )

                    current_counters = {
                        name: (
                            world.get_state(name)
                            .reset.odometry_reset_counter
                        )
                        for name in NAMES
                    }

                    changed, reset_budget = (
                        validate_reset_history(
                            manager,
                            initial_reset_events,
                            initial_resets,
                            current_counters,
                            reset_budget,
                        )
                    )

                    for name in changed:
                        total_p, total_y, _, _ = (
                            reset_budget[name]
                        )

                        print(
                            "[RESET CUMULATIVE]",
                            name,
                            "Position(cm):",
                            round(total_p * 100, 4),
                            "Yaw(deg):",
                            round(total_y, 5),
                            flush=True,
                        )

                    now_ns = time.monotonic_ns()

                    for name in NAMES:

                        fb = read_flight_feedback(
                            world.get_state(name),
                            now_ns,
                        )

                        if not (
                            fb.armed is False
                            and fb.airborne is False
                            and fb.offboard is False
                            and fb.heartbeat_fresh
                            and fb.landed_state_fresh
                        ):
                            raise RuntimeError(
                                name + ":GROUND_RECOVERY_NOT_ALLOWED"
                            )

                    if time.monotonic() >= recovery_deadline:
                        raise RuntimeError("COMM_RECOVERY_TIMEOUT")

                    for name in changed:

                        initial_resets[name] = (
                            world.get_state(name)
                            .reset.odometry_reset_counter
                        )

                        print(
                            "[RESET ACCEPTED - GROUND ONLY]",
                            name,
                            "Position jump(cm):",
                            round(
                                manager.reset_diagnostics[name]["jump_m"]
                                * 100, 3
                            ),
                            "Yaw jump(deg):",
                            round(
                                manager.reset_yaw_diagnostics[name]
                                ["yaw_difference_deg"], 4
                            ),
                            flush=True,
                        )

                    initial_reset_events = (
                        manager.stats["ESTIMATOR_RESET"]
                    )

                    continue

                feedbacks = {
                    name: read_flight_feedback(
                        world.get_state(name), now_ns
                    )
                    for name in NAMES
                }

                # Recovery here is read-only.
                # Never resume actual Offboard control.
                if transmission_started or (
                    not args.lock_only
                    and ground_reset_recovery_ns is None
                ):
                    raise RuntimeError(
                        "ACTIVE_CONTROL_RECOVERY_FORBIDDEN"
                    )

                if any(
                    fb.offboard is True
                    for fb in feedbacks.values()
                ):
                    raise RuntimeError(
                        "OFFBOARD_RECOVERY_FORBIDDEN"
                    )

                if not all(
                    fb.heartbeat_fresh
                    and fb.landed_state_fresh
                    and fb.offboard is False
                    and fb.armed is not None
                    and fb.airborne is not None
                    for fb in feedbacks.values()
                ):
                    continue

                in_flight = any(
                    fb.armed is True or fb.airborne is True
                    for fb in feedbacks.values()
                )

                if in_flight:

                    if not all(
                        fb.main_mode == 3
                        for fb in feedbacks.values()
                    ):
                        raise RuntimeError(
                            "RECOVERY_REQUIRES_POSITION_MODE"
                        )

                    if not all(
                        world.get_state(name)
                        .reset.odometry_reset_counter
                        == initial_resets[name]
                        for name in NAMES
                    ):
                        raise RuntimeError(
                            "IN_FLIGHT_RESET_NOT_RECOVERABLE"
                        )

                    print(
                        "[READ-ONLY RECOVERY]",
                        "Position mode, reset counters unchanged",
                        flush=True,
                    )

                for name in inactive:

                    state = world.get_state(name)

                    if (
                        state.reset.odometry_reset_counter
                        != initial_resets[name]
                    ):
                        raise RuntimeError(
                            name + ":RESET_COUNTER_CHANGED"
                        )

                    if ground_reset_recovery_ns is not None:

                        if not (
                            state.position_fresh(
                                timeout_ms=100.0,
                                now_ns=now_ns,
                            )
                            and state.reset.timestamp.is_fresh(
                                100.0, now_ns
                            )
                        ):
                            continue

                    try:
                        world.activate(name, now_ns=now_ns)
                    except RuntimeError:
                        continue

                    print(
                        "[RECOVERED]",
                        name,
                        "transform activated",
                        flush=True,
                    )

                continue

            try:

                data, separation = read_states(now_ns)

            except RuntimeError as exc:

                recovery_good_since = None

                if args.lock_only and recovery_deadline is None:

                    recovery_deadline = (
                        time.monotonic() + COMM_OBSERVE_S
                    )

                    print(
                        "[RECOVERY START]",
                        str(exc),
                        "timeout=5s",
                        flush=True,
                    )

                for detector in hover.values():
                    detector.reset()

                if time.monotonic() >= report_time:

                    print(
                        "[WAIT]",
                        exc,
                        flush=True,
                    )

                    report_time = time.monotonic() + 1.0

                continue

            if args.lock_only and recovery_deadline is not None:

                now = time.monotonic()

                if recovery_good_since is None:
                    recovery_good_since = now

                stable_duration = now - recovery_good_since

                if stable_duration < RECOVERY_STABLE_S:

                    for detector in hover.values():
                        detector.reset()

                    continue

                print(
                    "[RECOVERY COMPLETE]",
                    "Fresh feedback stable for 1s",
                    flush=True,
                )

                recovery_deadline = None
                recovery_good_since = None

            stable = {}

            for name, values in data.items():

                state, fb, safety, pos, yaw = values

                if fb.offboard is True:
                    raise RuntimeError(
                        name + ":EARLY_OFFBOARD"
                    )

                stable[name] = hover[name].update(
                    state,
                    fb,
                    safety,
                    pos,
                    now_ns=now_ns,
                )

            if time.monotonic() >= report_time:

                for name in NAMES:

                    st, fb, sf, pc, yw = data[name]

                    print(
                        "[HOVER DIAG]",
                        name,
                        "Mode:", fb.mode_name,
                        "Armed:", fb.armed,
                        "Airborne:", fb.airborne,
                        "Height:", round(st.world.position.z, 3),
                        "Speed:", round(st.world.velocity.norm(), 4),
                        "Stable:", hover[name].stable,
                        "Last rejection:", hover[name].last_rejection,
                        flush=True,
                    )

                print(
                    "[HOVER]",
                    {
                        name: round(
                            hover[name].stable_time_s,
                            2,
                        )
                        for name in NAMES
                    },
                    "separation:",
                    round(
                        separation.horizontal_distance_m,
                        3,
                    ),
                    flush=True,
                )

                report_time = time.monotonic() + 1.0

            if not all(stable.values()):
                continue

            if separation.horizontal_distance_m < (
                MIN_SEPARATION + 2 * MAX_HOLD_DRIFT
            ):
                raise RuntimeError(
                    "INITIAL_SEPARATION_INSUFFICIENT"
                )

            for name, values in data.items():

                state, fb, safety, pos, yaw = values

                authorization = (
                    evaluate_flight_authorization(
                        state,
                        fb,
                        safety,
                        pos,
                        verified,
                        heading_confirmed=(
                            args.heading_confirmed
                        ),
                        manual_authorized=args.execute,
                        reset_monitor_verified=(
                            RESET_INTERLOCK_TESTED
                        ),
                        handover_verified=(
                            HANDOVER_VERIFIED[name]
                        ),
                        stable_hover=stable[name],
                    )
                )

                if not args.lock_only and not authorization.authorized:
                    raise RuntimeError(
                        name + ":" + "|".join(
                            authorization.reasons
                        )
                    )

                position = state.world.position

                if not 0.45 <= position.z <= 2.00:
                    raise RuntimeError(
                        name + ":INVALID_TEST_HEIGHT"
                    )

                local_target = (
                    transforms[name]
                    .world_to_local_position(position)
                )

                if not local_target.is_finite():
                    raise RuntimeError(
                        name + ":INVALID_TARGET"
                    )

                targets[name] = (
                    position,
                    local_target,
                    yaw.local_yaw_rad,
                )

            break

        else:

            raise RuntimeError(
                "STABLE_HOVER_TIMEOUT"
            )

        translation = None

        if args.interactive:

            initial_motion = locked_to_motion(
                NAMES,
                targets,
                transforms,
            )

            mission = FormationMission(
                guard,
                mission_limits,
            )

            mission.initialize_hold(
                initial_motion
            )

            motion_to_targets(
                mission.reference,
                NAMES,
                transforms,
                guard,
                mission_limits,
            )

            print(
                "[INTERACTIVE READY]",
                "Phase:", mission.phase,
                "Waiting for formation goal",
                flush=True,
            )

        elif mission_requested:

            initial_motion = locked_to_motion(
                NAMES,
                targets,
                transforms,
            )

            goal = parse_goal(
                ["plan"] + [
                    str(v)
                    for v in args.mission_goal
                ]
            )

            mission = FormationMission(
                guard,
                mission_limits,
            )

            plan = mission.prepare(
                initial_motion,
                *goal,
            )

            # Validate sampled XYZ and yaw references,
            # including the test height limits.
            count = math.ceil(
                plan.duration / 0.02
            )

            for i in range(count + 1):

                t = min(
                    i * 0.02,
                    plan.duration,
                )

                motion_to_targets(
                    plan.sample(t),
                    NAMES,
                    transforms,
                    guard,
                    mission_limits,
                )

            print(
                "[MISSION READY]",
                "Duration(s):", plan.duration,
                flush=True,
            )

            final = motion_to_targets(
                plan.sample(plan.duration),
                NAMES,
                transforms,
                guard,
                mission_limits,
            )

            for name in NAMES:

                wp, lp, yaw = final[name]

                print(
                    "[MISSION FINAL TARGET]",
                    name,
                    "WORLD:", wp.as_tuple(),
                    "LOCAL:", lp.as_tuple(),
                    "LOCAL YAW:", math.degrees(yaw),
                    flush=True,
                )

        if translation_requested:

            translation = TranslationReference(
                names=NAMES,
                targets=targets,
                transforms=transforms,
                guard=guard,
                dx=args.translate_x,
                dy=args.translate_y,
                dz=args.translate_z,
            )

            print(
                "[TRANSLATION PLAN]",
                "Duration(s):", translation.duration,
                flush=True,
            )

            for name, values in translation.sample(
                translation.duration
            ).items():

                print(
                    "[FINAL TARGET]",
                    name,
                    "WORLD:", values[0].as_tuple(),
                    "LOCAL:", values[1].as_tuple(),
                    flush=True,
                )

        if args.lock_only:

            print("\n========== LOCKED FORMATION ==========")

            for name in NAMES:

                position, local, yaw = targets[name]

                print(
                    name,
                    "WORLD:", position.as_tuple(),
                    "LOCAL:", local.as_tuple(),
                    "LOCAL YAW:", math.degrees(yaw),
                )

            leader = targets[NAMES[0]][0]
            follower = targets[NAMES[1]][0]

            dx = follower.x - leader.x
            dy = follower.y - leader.y
            dz = follower.z - leader.z

            print("Relative WORLD XYZ:", (dx, dy, dz))
            print("Horizontal separation:", math.hypot(dx, dy))
            print("[PASS] FORMATION TARGET LOCKED")
            print("[ACTION] Remain in Position mode")
            print("Position transmission: DISABLED")
            print("======================================")

            result = "LOCK_ONLY_PASS"
            return 0

        for name in NAMES:

            position, local, yaw = targets[name]

            print(
                "[FIXED]",
                name,
                "WORLD:",
                position.as_tuple(),
                "LOCAL:",
                local.as_tuple(),
                "YAW:",
                math.degrees(yaw),
                flush=True,
            )

            streamers[name] = SetpointStreamer(
                fleet.get_client(name)
                .send_local_position_target
            )

        now_ns = time.monotonic_ns()

        for streamer in streamers.values():
            streamer.start(now_ns)

        transmission_started = True

        phase = "PRESTREAM"
        phase_start = now_ns

        entered = set()
        returned = set()

        reference_targets = dict(targets)
        last_sent_targets = dict(targets)

        stopped_readiness = StoppedReadiness()
        stop_report_time = 0.0

        report_time = 0.0

        print("[PHASE] PRESTREAM", flush=True)

        while True:

            now_ns = poll()

            manager = world.state_manager

            if (
                manager.stats["ESTIMATOR_RESET"]
                != initial_reset_events
            ):
                raise RuntimeError(
                    "EXECUTION_ESTIMATOR_RESET"
                )

            if (
                manager.stats["BACKWARD_TIMESTAMP"]
                != initial_backward_events
            ):
                raise RuntimeError(
                    "EXECUTION_BACKWARD_TIMESTAMP"
                )

            for name in NAMES:

                if not world.is_active(name):
                    raise RuntimeError(
                        name + ":EXECUTION_TRANSFORM_INVALID"
                    )

                state = world.get_state(name)

                if (
                    state.reset.odometry_reset_counter
                    != initial_resets[name]
                ):
                    raise RuntimeError(
                        name + ":EXECUTION_RESET_COUNTER_CHANGED"
                    )

            data, separation = read_states(now_ns)

            elapsed = (
                now_ns - phase_start
            ) / 1e9

            for name, values in data.items():

                state, fb, safety, pos, yaw = values

                if not (
                    fb.heartbeat_fresh
                    and fb.landed_state_fresh
                    and fb.armed is True
                    and fb.airborne is True
                    and fb.main_mode in (3, 6)
                    and pos.accepted
                ):
                    raise RuntimeError(
                        name + ":INVALID_FLIGHT_STATE"
                    )

                if fb.offboard is not (fb.main_mode == 6):
                    raise RuntimeError(
                        name + ":MODE_FEEDBACK_INCONSISTENT"
                    )

                if name not in returned:

                    drift = math.dist(
                        state.world.position.as_tuple(),
                        last_sent_targets[name][0].as_tuple(),
                    )

                    if not math.isfinite(drift):
                        raise RuntimeError(
                            name + ":INVALID_HOLD_DRIFT"
                        )

                    if drift > MAX_HOLD_DRIFT:
                        raise RuntimeError(
                            name + ":HOLD_DRIFT_EXCEEDED"
                        )

                    yaw_drift = abs(
                        yaw_error(
                            last_sent_targets[name][2],
                            yaw.local_yaw_rad,
                        )
                    )

                    if not math.isfinite(yaw_drift):
                        raise RuntimeError(
                            name + ":INVALID_YAW_DRIFT"
                        )

                    if yaw_drift > MAX_YAW_DRIFT:

                        print(
                            "[YAW DRIFT DIAG]",
                            name,
                            "Phase:", phase,
                            "Target(deg):",
                            math.degrees(last_sent_targets[name][2]),
                            "Actual(deg):",
                            math.degrees(yaw.local_yaw_rad),
                            "Error(deg):",
                            math.degrees(yaw_drift),
                            "Limit(deg):",
                            math.degrees(MAX_YAW_DRIFT),
                            flush=True,
                        )

                        raise RuntimeError(
                            name + ":YAW_DRIFT_EXCEEDED"
                        )

                if phase == "PRESTREAM":

                    if fb.offboard:
                        raise RuntimeError(
                            name + ":EARLY_OFFBOARD"
                        )

                elif phase == "WAIT_OFFBOARD":

                    if fb.offboard:
                        entered.add(name)

                    elif name in entered:
                        raise RuntimeError(
                            name + ":EARLY_MODE_EXIT"
                        )

                elif phase in (
                    "HOLD",
                    "TRANSLATE",
                    "MISSION_RUN",
                    "FINAL_HOLD",
                ):

                    if not fb.offboard:
                        raise RuntimeError(
                            name + ":EARLY_MODE_EXIT"
                        )

                elif phase == "WAIT_HANDOVER":

                    if fb.main_mode == 3:

                        returned.add(name)
                        streamers[name].stop()

                    elif name in returned:

                        raise RuntimeError(
                            name + ":OFFBOARD_REENTRY"
                        )

            if phase == "PRESTREAM":

                if elapsed > 5.0:
                    raise RuntimeError(
                        "PRESTREAM_TIMEOUT"
                    )

                if all(
                    streamer.prestream_confirmed(now_ns)
                    for streamer in streamers.values()
                ):

                    phase = "WAIT_OFFBOARD"
                    phase_start = now_ns

                    print(
                        "[ACTION] Switch both to Offboard",
                        flush=True,
                    )

            elif phase == "WAIT_OFFBOARD":

                if elapsed > 15.0:
                    raise RuntimeError(
                        "OFFBOARD_ENTRY_TIMEOUT"
                    )

                if entered == set(NAMES):

                    phase = "HOLD"
                    phase_start = now_ns

                    print(
                        "[PHASE] BOTH_OFFBOARD_HOLD",
                        flush=True,
                    )

            elif phase == "HOLD":

                if elapsed >= HOLD_DURATION_S:

                    phase_start = now_ns

                    if mission is not None:

                        mission_console = MissionConsole(
                            mission,
                            NAMES,
                            transforms,
                            guard,
                            mission_limits,
                            stopped_readiness,
                        )

                        phase = "MISSION_RUN"

                        print(
                            "[PHASE] INTERACTIVE_MISSION",
                            flush=True,
                        )

                    elif translation is not None:

                        phase = "TRANSLATE"

                        print(
                            "[PHASE] TRANSLATE",
                            flush=True,
                        )

                    else:

                        phase = "WAIT_HANDOVER"

                        print(
                            "[ACTION] Switch both to Position",
                            flush=True,
                        )

            elif phase == "TRANSLATE":

                if elapsed >= translation.duration:

                    phase = "FINAL_HOLD"
                    phase_start = now_ns

                    print(
                        "[PHASE] FINAL_HOLD",
                        flush=True,
                    )

            elif phase == "MISSION_RUN":

                if mission_console is None:
                    raise RuntimeError(
                        "MISSION_CONSOLE_NOT_AVAILABLE"
                    )

                reference_targets, handover = (
                    mission_console.update(
                        data,
                        separation,
                        now_ns,
                    )
                )

                mission = mission_console.mission

                if handover:

                    phase = "WAIT_HANDOVER"
                    phase_start = now_ns

                    print(
                        "[ACTION] Switch both to Position",
                        flush=True,
                    )

            elif phase == "FINAL_HOLD":

                actual_stopped = True

                if mission is not None:

                    actual_stopped = (
                        stopped_readiness.update(
                            data,
                            reference_targets,
                            separation,
                            now_ns,
                        )
                    )

                    if (
                        time.monotonic()
                        >= stop_report_time
                    ):

                        print(
                            "[STOPPED CHECK]",
                            "Ready:", actual_stopped,
                            "Stable(s):",
                            round(
                                stopped_readiness.stable_time_s,
                                3,
                            ),
                            "Reason:",
                            stopped_readiness.reason,
                            flush=True,
                        )

                        stop_report_time = (
                            time.monotonic() + 1.0
                        )

                    if (
                        elapsed > 10.0
                        and not actual_stopped
                    ):
                        raise RuntimeError(
                            "ACTUAL_STOP_TIMEOUT:"
                            + stopped_readiness.reason
                        )

                if (
                    elapsed >= HOLD_DURATION_S
                    and actual_stopped
                ):

                    phase = "WAIT_HANDOVER"
                    phase_start = now_ns

                    print(
                        "[ACTION] Switch both to Position",
                        flush=True,
                    )

            elif phase == "WAIT_HANDOVER":

                if elapsed > 10.0:
                    raise RuntimeError(
                        "HANDOVER_TIMEOUT"
                    )

                if returned == set(NAMES):

                    result = "COMPLETED"
                    break

            if translation is not None:

                if phase == "TRANSLATE":

                    motion_time = (
                        now_ns - phase_start
                    ) / 1e9

                    reference_targets = (
                        translation.sample(motion_time)
                    )

                elif phase in (
                    "FINAL_HOLD",
                    "WAIT_HANDOVER",
                ):

                    reference_targets = translation.sample(
                        translation.duration
                    )

            for name in NAMES:

                if name in returned:
                    continue

                _, local_target, yaw_target = (
                    reference_targets[name]
                )

                sent = streamers[name].tick(
                    local_target,
                    now_ns=now_ns,
                    yaw=yaw_target,
                )

                if sent:

                    last_sent_targets[name] = (
                        reference_targets[name]
                    )

                if streamers[name].failed:
                    raise RuntimeError(
                        name + ":" + streamers[name].reason
                    )

            if time.monotonic() >= report_time:

                print(
                    "========== FORMATION LIVE ==========",
                    flush=True,
                )

                print("Phase:", phase)

                for name in NAMES:

                    state = data[name][0]
                    feedback = data[name][1]

                    print(
                        name,
                        "WORLD:",
                        state.world.position.as_tuple(),
                        "MODE:",
                        feedback.mode_name,
                        "TX:",
                        streamers[name].sent_count,
                    )

                print(
                    "Separation:",
                    round(
                        separation.horizontal_distance_m,
                        4,
                    ),
                    "m",
                )

                print(
                    "====================================",
                    flush=True,
                )

                report_time = time.monotonic() + 1.0

    except (Exception, KeyboardInterrupt) as exc:

        stop_streams()

        stopped_at_ns = time.monotonic_ns()

        if mission is not None:
            mission.abort(str(exc))

        print(
            "[ABORTED]",
            phase,
            type(exc).__name__,
            exc,
            flush=True,
        )

        print(
            "[ACTION] Both pilots take manual control",
            flush=True,
        )

        if transmission_started and fleet.is_open:

            print(
                "[OBSERVE] 5s, no position transmission",
                flush=True,
            )

            deadline = time.monotonic() + COMM_OBSERVE_S
            next_report = 0.0
            observation_interrupted = False

            def handover_status(name, fb):

                flight = world.get_state(name).flight

                heartbeat_rx = getattr(
                    flight.heartbeat_timestamp,
                    "receive_time_ns",
                    None,
                )

                landed_rx = getattr(
                    flight.landed_timestamp,
                    "receive_time_ns",
                    None,
                )

                if not fb.heartbeat_fresh:
                    return "FEEDBACK_STALE"

                if (
                    heartbeat_rx is None
                    or heartbeat_rx <= stopped_at_ns
                ):
                    return "WAIT_NEW_HEARTBEAT"

                if fb.armed is None or fb.offboard is None:
                    return "STATE_UNKNOWN"

                if (
                    fb.armed is False
                    and fb.airborne is False
                    and fb.landed_state_fresh
                    and landed_rx is not None
                    and landed_rx > stopped_at_ns
                ):
                    return "DISARMED_ON_GROUND"

                if fb.offboard is True:
                    return "OFFBOARD_STILL_ACTIVE"

                if fb.main_mode == 3 and fb.offboard is False:
                    return "POSITION_CONFIRMED"

                if (
                    fb.main_mode is not None
                    and fb.main_mode != 6
                    and fb.offboard is False
                ):
                    return "OTHER_MODE_CONFIRMED"

                return "STATE_UNKNOWN"

            while time.monotonic() < deadline:

                try:
                    now_ns = poll()

                    if time.monotonic() >= next_report:

                        for name in NAMES:

                            fb = read_flight_feedback(
                                world.get_state(name),
                                now_ns,
                            )

                            print(
                                "[HANDOVER OBSERVE]",
                                name,
                                "Mode:", fb.mode_name,
                                "Heartbeat fresh:",
                                fb.heartbeat_fresh,
                                "Result:",
                                handover_status(name, fb),
                                flush=True,
                            )

                        next_report = (
                            time.monotonic() + 0.5
                        )

                except (Exception, KeyboardInterrupt) as exc:

                    observation_interrupted = True

                    print(
                        "[OBSERVE INTERRUPTED]",
                        type(exc).__name__,
                        str(exc),
                        flush=True,
                    )

                    break

            print(
                "\\n========== FINAL HANDOVER ==========",
                flush=True,
            )

            final_status = {}
            now_ns = time.monotonic_ns()

            for name in NAMES:

                try:

                    fb = read_flight_feedback(
                        world.get_state(name),
                        now_ns,
                    )

                    status = handover_status(name, fb)

                    if observation_interrupted:
                        status = "STATE_UNKNOWN"

                    final_status[name] = status

                    print(
                        name,
                        "Mode:",
                        fb.mode_name
                        if fb.heartbeat_fresh else "UNKNOWN",
                        "Armed:",
                        fb.armed
                        if fb.heartbeat_fresh else "UNKNOWN",
                        "Airborne:",
                        fb.airborne
                        if fb.landed_state_fresh else "UNKNOWN",
                        "Result:", status,
                        flush=True,
                    )

                except Exception as exc:

                    final_status[name] = "STATE_UNKNOWN"

                    print(
                        name,
                        "Result: STATE_UNKNOWN",
                        str(exc),
                        flush=True,
                    )

            confirmed = {
                "POSITION_CONFIRMED",
                "DISARMED_ON_GROUND",
            }

            if all(
                status in confirmed
                for status in final_status.values()
            ):

                print(
                    "[HANDOVER] BOTH VEHICLE STATES CONFIRMED",
                    flush=True,
                )

            else:

                print(
                    "[WARNING] HANDOVER NOT FULLY CONFIRMED",
                    flush=True,
                )

            print(
                "Position transmission: DISABLED",
                flush=True,
            )

            print(
                "====================================",
                flush=True,
            )

    finally:

        stop_streams()

        if mission_console is not None:
            mission_console.close()

        for name in NAMES:

            count = (
                streamers[name].sent_count
                if name in streamers
                else 0
            )

            print(
                name,
                "Position targets sent:",
                count,
            )

        fleet.close()

        print(
            "Final formation phase:",
            result,
            flush=True,
        )

    return 0 if result == "COMPLETED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
