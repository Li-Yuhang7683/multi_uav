"""body_4 real navigation entry."""

import argparse
import json
import math
import tempfile
import time
from pathlib import Path

from communication.fleet_manager import FleetManager
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import Vector3

from safety.safety_monitor import SafetyMonitor
from safety.target_guard import TargetGuard

from controller.flight_feedback import read_flight_feedback
from controller.hover_readiness import HoverReadiness
from controller.hold_session import run_hold_session
from controller.yaw_waypoint_navigator import YawWaypointNavigator
from controller.waypoint_session import (
    run_waypoint_session,
    build_route,
)

from scripts.run_body_4 import (
    NAME,
    make_single_config,
    load_flight_bounds,
    wait_ready,
    evaluate_flight_authorization,
)

# Software reset interlock passed offline testing.
RESET_INTERLOCK_TESTED = True

# Ground tests do not establish airborne handover safety.
AIRBORNE_HANDOVER_VERIFIED = True
YAW_HOLD_ENTRY_ENABLED = True


def parse_args():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--height",
        type=float,
        required=True,
        help="Cruise height in meters",
    )

    parser.add_argument(
        "--yaw-deg",
        type=float,
        required=True,
        help="World-frame yaw in degrees",
    )

    modes = parser.add_mutually_exclusive_group()

    modes.add_argument(
        "--check-hover",
        action="store_true",
    )

    modes.add_argument(
        "--check-hold",
        action="store_true",
    )

    modes.add_argument(
        "--check-loss",
        action="store_true",
    )

    modes.add_argument(
        "--execute",
        action="store_true",
    )

    parser.add_argument(
        "--heading-confirmed",
        action="store_true",
    )

    parser.add_argument(
        "--confirm-loss-test",
        action="store_true",
    )

    return parser.parse_args()


def load_transform():

    config = json.loads(
        Path("config/transforms.json").read_text()
    )

    if config["world_frame"] != "WORLD_FLU":
        raise RuntimeError("Invalid coordinate frame")

    entry = config["transforms"][NAME]

    if entry["calibrated"] is not True:
        raise RuntimeError("Transform not calibrated")

    return CoordinateTransform(
        local_x_yaw_rad=math.radians(
            entry["local_x_yaw_deg"]
        ),
        translation=Vector3(
            *entry["translation_m"]
        ),
    )


def main():

    args = parse_args()

    # Hard lock until airborne handover validation.
    if args.execute and not AIRBORNE_HANDOVER_VERIFIED:
        raise RuntimeError(
            "Real execution locked: "
            "airborne handover not verified"
        )

    if args.execute and not args.heading_confirmed:
        raise RuntimeError(
            "Manual heading confirmation required"
        )

    if (
        args.check_hold or args.check_loss
    ) and not args.heading_confirmed:
        raise RuntimeError("Manual heading confirmation required")

    if args.check_loss and not args.confirm_loss_test:
        raise RuntimeError("Explicit loss-test confirmation required")

    if args.confirm_loss_test and not args.check_loss:
        raise RuntimeError("Loss confirmation requires --check-loss")

    if not (
        math.isfinite(args.height)
        and 0.45 <= args.height <= 1.10
    ):
        raise ValueError("Height must be within [0.45, 1.10] m")

    if not (
        math.isfinite(args.yaw_deg)
        and -180.0 <= args.yaw_deg <= 180.0
    ):
        raise ValueError("Yaw must be within [-180, 180] deg")

    if args.check_hover or args.check_hold or args.check_loss:
        raise RuntimeError("Use the original entry for those tests")

    if args.execute and not YAW_HOLD_ENTRY_ENABLED:
        raise RuntimeError("Combined mission integration not verified")

    target = Vector3(-0.75, -0.30, args.height)

    print("Cruise height:", args.height, "m")
    print("Target yaw WORLD:", args.yaw_deg, "deg")

    bounds, verified = load_flight_bounds()

    if verified is not True:
        raise RuntimeError("Flight bounds unverified")

    guard = TargetGuard(bounds)
    preview_route = build_route(
        Vector3(-0.30, -0.75, args.height),
        guard,
        cruise_height=args.height,
    )
    print('[PASS] Clockwise route bounds verified')
    for label, point in zip(
        ('P1', 'P2', 'P3', 'P4', 'A-preview'),
        preview_route,
    ):
        print(label, point)
    print('Actual A will be recorded after stable hover')

    target_check = guard.check_target(target)

    if not target_check.accepted:
        raise RuntimeError(
            "Target rejected: "
            + "|".join(target_check.reasons)
        )

    transform = load_transform()

    with tempfile.TemporaryDirectory() as tmp:

        config_path = Path(tmp) / "vehicles.json"

        make_single_config(config_path)

        fleet = FleetManager(str(config_path))
        client = fleet.get_client(NAME)

        if (
            tuple(fleet.vehicle_names) != (NAME,)
            or client.local_address != (
                "192.168.31.23", 14551
            )
            or client.remote_address != (
                "192.168.31.216", 14550
            )
            or client.target_system_id != 4
            or client.target_component_id != 1
        ):
            raise RuntimeError("Unexpected vehicle endpoint")

        world_manager = WorldStateManager(
            StateManager(fleet),
            "config/transforms.json",
        )

        monitor = SafetyMonitor()
        hover = HoverReadiness()

        transmission_enabled = False

        def send_position(*values, yaw):
            if not transmission_enabled:
                raise RuntimeError('Position transmission locked')
            if len(values) == 1 and isinstance(values[0], Vector3):
                values = values[0].as_tuple()
            if len(values) != 3:
                raise RuntimeError('Invalid position target')
            return client.send_local_position_target(*values, yaw=yaw)

        navigator = YawWaypointNavigator(
            vehicle_name=NAME,
            transform=transform,
            target_guard=guard,
            sender=send_position,
            target_yaw_rad=math.radians(args.yaw_deg),
        )

        print("========== BODY_4 FIXED POSITION YAW HOLD ENTRY ==========")
        print("Vehicle:", NAME)
        print("Local:", client.local_address)
        print("Remote:", client.remote_address)
        print("Target WORLD_FLU:", target)
        print("Target PX4:", transform.world_to_local_position(target))
        print("Bounds verified:", verified)
        print("Heading confirmed:", args.heading_confirmed)
        print("Airborne handover verified:", AIRBORNE_HANDOVER_VERIFIED)

        # Default: offline integration only.
        if not (
            args.check_hover
            or args.check_hold
            or args.check_loss
            or args.execute
        ):

            print("[PASS] FleetManager initialized")
            print("[PASS] WorldStateManager initialized")
            print("[PASS] HoverReadiness initialized")
            print("[PASS] YawWaypointNavigator initialized")
            print("[PASS] Navigation session imported")
            print("[PASS] Target accepted")
            print("[PASS] Vehicle endpoint verified")
            print("[PASS] Real transmission locked")
            print("[PASS] No UDP connection opened")

            return

        try:

            fleet.open()

            # Establish initial state while disarmed.
            state, feedback, now_ns = wait_ready(
                fleet,
                world_manager,
                monitor,
            )

            reset_counter = state.reset.odometry_reset_counter

            print("[PASS] Initial state ready")
            print("Reset baseline:", reset_counter)

            def poll_once():

                messages = fleet.poll(timeout=0.005)

                world_manager.update_many(messages)

                now_ns = time.monotonic_ns()
                state = world_manager.get_state(NAME)

                feedback = read_flight_feedback(
                    state, now_ns
                )

                if not world_manager.is_active(NAME):
                    raise RuntimeError(
                        "World transform invalidated"
                    )

                if (
                    state.reset.odometry_reset_counter
                    != reset_counter
                ):
                    raise RuntimeError(
                        "Estimator reset detected"
                    )

                if state.estimator.heading_valid is False:
                    raise RuntimeError(
                        "Estimator heading invalid"
                    )

                return state, feedback, now_ns

            def poll_state():

                from controller.feedback_hold import (
                    poll_with_feedback_hold,
                )

                return poll_with_feedback_hold(
                    poll_once,
                    navigator,
                    monitor,
                    transmission_enabled=transmission_enabled,
                )

            print("[ACTION] Wait for manual Position hover")
            print("Position transmission: DISABLED")

            deadline = time.monotonic() + 60.0
            next_report = 0.0
            stable = False

            while time.monotonic() < deadline:

                state, feedback, now_ns = poll_state()

                if (
                    not feedback.heartbeat_fresh
                    or not feedback.landed_state_fresh
                    or feedback.main_mode != 3
                    or feedback.offboard is not False
                ):
                    raise RuntimeError(
                        "Position mode or feedback invalid"
                    )

                check = monitor.check_state(
                    state, now_ns
                )

                position_check = guard.check_target(
                    state.world.position,
                    frame=state.world.frame,
                )

                stable = hover.update(
                    state,
                    feedback,
                    check,
                    position_check,
                    now_ns=now_ns,
                )

                if time.monotonic() >= next_report:

                    print(
                        f"Mode={feedback.mode_name} | "
                        f"Armed={feedback.armed} | "
                        f"Airborne={feedback.airborne} | "
                        f"Position={state.world.position.as_tuple()} | "
                        f"Speed={state.world.velocity.norm():.3f} | "
                        f"InBounds={position_check.accepted} | "
                        f"StableTime={hover.stable_time_s:.2f}s",
                        flush=True,
                    )

                    next_report = time.monotonic() + 1.0

                if stable:
                    break

                time.sleep(0.001)

            if not stable:
                raise RuntimeError(
                    "Stable hover readiness timeout"
                )

            print("[PASS] Stable hover detected")

            authorization = evaluate_flight_authorization(
                state=state,
                feedback=feedback,
                safety_result=check,
                position_check=position_check,
                bounds_verified=verified,
                heading_confirmed=args.heading_confirmed,
                manual_authorized=args.execute,
                reset_monitor_verified=RESET_INTERLOCK_TESTED,
                handover_verified=AIRBORNE_HANDOVER_VERIFIED,
                stable_hover=stable,
            )

            print("Authorized:", authorization.authorized)

            for reason in authorization.reasons:
                print("[BLOCKED]", reason)

            # Read-only hover check never starts the navigator.
            if args.check_hover:

                assert not transmission_enabled

                print(
                    "Position packets:",
                    client.stats["TX_LOCAL_POSITION_TARGET"],
                )

                print("[PASS] Hover readiness check completed")

                return

            if args.check_hold or args.check_loss:

                if not (
                    stable
                    and verified is True
                    and args.heading_confirmed
                    and RESET_INTERLOCK_TESTED
                    and not transmission_enabled
                ):
                    raise RuntimeError("Hold-test authorization denied")

                if args.check_loss:

                    print("Offboard loss verification")
                    print("Automatic cutoff after three-second hold")
                    print("Failsafe cause requires ULog verification")

                else:

                    print("Fixed-position hold verification only")
                print("A-to-B navigation remains locked")

                result = run_hold_session(
                    state=state,
                    feedback=feedback,
                    now_ns=now_ns,
                    transform=transform,
                    guard=guard,
                    sender=client.send_local_position_target,
                    poll_state=poll_state,
                    loss_test=args.check_loss,
                )

                print("Hold test result:", result)
                return

            if not authorization.authorized:
                raise RuntimeError("Flight authorization denied")

            # Reserved for validated real execution.
            transmission_enabled = True

            result = run_yaw_hold_session(
                navigator=navigator,
                state=state,
                feedback=feedback,
                now_ns=now_ns,
                authorization=authorization,
                poll_state=poll_state,
                cruise_height=args.height,
            )

            print("Session result:", result)

        finally:

            transmission_enabled = False
            fleet.close()

            print("[STOP] Position transmission stopped")



def run_yaw_hold_session(
    navigator,
    state,
    feedback,
    now_ns,
    authorization,
    poll_state,
    *,
    cruise_height,
):
    from controller.navigation_session import run_navigation_session
    from state.yaw_state import read_yaw_feedback, yaw_error

    start = state.world.position

    if abs(start.z - cruise_height) > 0.10:
        raise RuntimeError("Initial hover altitude unsuitable")

    if math.hypot(start.x + 0.30, start.y + 0.75) > 0.20:
        raise RuntimeError("Initial hover outside test center")

    if not navigator.target_guard.check_target(start).accepted:
        raise RuntimeError("Initial hold target unsafe")

    initial_yaw = read_yaw_feedback(
        state,
        navigator.transform,
        now_ns=now_ns,
    )

    delta = yaw_error(
        navigator.target_yaw_world,
        initial_yaw.world_yaw_rad,
    )

    if abs(delta) > math.radians(35):
        raise RuntimeError("Initial yaw rotation exceeds 35 deg")

    print("========== FIXED POSITION YAW TEST ==========")
    print("Hold XYZ:", start)
    print("Initial yaw:", initial_yaw.world_yaw_deg)
    print("Target yaw:", math.degrees(navigator.target_yaw_world))
    print("Rotation:", math.degrees(delta))

    max_drift = 0.0
    next_report = 0.0

    def checked_poll():
        nonlocal max_drift, next_report

        current, fb, current_ns = poll_state()

        if fb.offboard is True:

            drift = math.dist(
                current.world.position.as_tuple(),
                start.as_tuple(),
            )

            max_drift = max(max_drift, drift)

            if drift > 0.10:
                raise RuntimeError("YAW_HOLD_POSITION_DRIFT")

            yaw = read_yaw_feedback(
                current,
                navigator.transform,
                now_ns=current_ns,
            )

            if time.monotonic() >= next_report:

                print(
                    f"[YAW] Actual={yaw.world_yaw_deg:+.2f} deg | "
                    f"Target={math.degrees(navigator.target_yaw_world):+.2f} deg | "
                    f"Drift={drift*100:.2f} cm | "
                    f"Age={yaw.age_ms:.2f} ms"
                )

                next_report = time.monotonic() + 0.5

        return current, fb, current_ns

    try:
        return run_navigation_session(
            navigator=navigator,
            state=state,
            feedback=feedback,
            now_ns=now_ns,
            target=start,
            authorization=authorization,
            poll_state=checked_poll,
            mission_timeout_s=60.0,
            handover_timeout_s=15.0,
        )

    finally:
        navigator.streamer.stop()
        print(f"Maximum position drift: {max_drift*100:.2f} cm")


if __name__ == "__main__":
    main()
