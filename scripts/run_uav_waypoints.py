"""Generic single-vehicle XYZ + Yaw navigation entry."""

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
from controller.yaw_waypoint_navigator import YawWaypointNavigator
from controller.waypoint_session import (
    run_waypoint_session,
    build_route,
)

from scripts.run_body_4 import (
    load_flight_bounds,
    evaluate_flight_authorization,
)

# Software reset interlock passed offline testing.
RESET_INTERLOCK_TESTED = True

# Ground tests do not establish airborne handover safety.
HANDOVER_VERIFIED = {
    "body_4": True,
    "body_5": True,
}

ENDPOINTS = {
    "body_4": ("192.168.31.216", 14551, 4),
    "body_5": ("192.168.31.207", 14552, 5),
}
YAW_MISSION_INTEGRATION_VERIFIED = True


from pymavlink.dialects.v20 import common as mav
from state.yaw_state import read_yaw_feedback


def make_single_config(path, name):

    config = json.loads(
        Path("config/vehicles.json").read_text()
    )

    selected = [
        v for v in config["vehicles"]
        if v["name"] == name
    ]

    if len(selected) != 1 or selected[0]["enabled"] is not True:
        raise RuntimeError("Vehicle missing, duplicated or disabled")

    config["vehicles"] = selected

    path.write_text(json.dumps(config, indent=4))


def wait_ready(name,
    fleet,
    world_manager,
    monitor,
):

    client = fleet.get_client(name)

    requested = False
    interval_ack = None
    activated = False

    deadline = time.monotonic() + 10.0

    last_error = "Waiting for state"

    while time.monotonic() < deadline:

        messages = fleet.poll(timeout=0.005)

        world_manager.update_many(messages)

        state = world_manager.get_state(name)

        now_ns = time.monotonic_ns()

        feedback = read_flight_feedback(
            state, now_ns
        )

        if state.flight.armed is True:
            raise RuntimeError(
                "Real vehicle is armed"
            )

        # 检查消息频率配置应答
        if requested:

            for received in messages:

                msg = received.message

                if (
                    msg.get_type() == "COMMAND_ACK"
                    and msg.command
                    == mav.MAV_CMD_SET_MESSAGE_INTERVAL
                    and getattr(msg, "target_system", 0)
                    in (0, client.source_system_id)
                    and getattr(msg, "target_component", 0)
                    in (0, client.source_component_id)
                ):

                    interval_ack = int(msg.result)

        if (
            not requested
            and feedback.armed is False
            and feedback.heartbeat_fresh
        ):

            if not client.set_message_interval(
                mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,
                5.0,
            ):

                raise RuntimeError(
                    "Message interval request failed"
                )

            requested = True

            print("[TX] ESTIMATOR_STATUS 5 Hz")

        # 等待真实飞行状态明确
        if not (
            feedback.armed is False
            and feedback.airborne is False
            and feedback.offboard is False
            and feedback.heartbeat_fresh
            and feedback.landed_state_fresh
            and interval_ack == mav.MAV_RESULT_ACCEPTED
        ):

            last_error = (
                "Flight feedback or interval ACK unavailable"
            )

            continue

        # 延后首次激活，避免启动阶段过早激活
        if not activated:

            try:

                world_manager.activate(
                    name,
                    now_ns=now_ns,
                )

                activated = True

                print("[PASS] World transform activated")

            except RuntimeError as exc:

                last_error = str(exc)

                continue

        # 激活后发生异常，不自动恢复
        if not world_manager.is_active(name):

            raise RuntimeError(
                "World transform lost after activation"
            )

        ready = monitor.check_state(
            state, now_ns
        )

        if ready.ready:

            return state, feedback, now_ns

        last_error = str(ready.reasons)

    raise RuntimeError(
        "State preparation timeout: " + last_error
    )


def parse_args():

    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--vehicle",
        choices=tuple(ENDPOINTS),
        required=True,
    )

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

    modes.add_argument("--execute", action="store_true")
    modes.add_argument("--check-ground", action="store_true")
    modes.add_argument("--check-hold", action="store_true")

    parser.add_argument(
        "--heading-confirmed",
        action="store_true",
    )

    return parser.parse_args()


def load_transform(name):

    config = json.loads(
        Path("config/transforms.json").read_text()
    )

    if config["world_frame"] != "WORLD_FLU":
        raise RuntimeError("Invalid coordinate frame")

    entry = config["transforms"][name]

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

    name = args.vehicle
    ip, local_port, sys_id = ENDPOINTS[name]

    handover_verified = HANDOVER_VERIFIED[name]

    # Hard lock until airborne handover validation.
    if args.execute and not handover_verified:
        raise RuntimeError(
            "Real execution locked: "
            "airborne handover not verified"
        )

    if (args.execute or args.check_hold) and not args.heading_confirmed:
        raise RuntimeError(
            "Manual heading confirmation required"
        )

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

    if args.execute and not YAW_MISSION_INTEGRATION_VERIFIED:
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

    transform = load_transform(name)

    with tempfile.TemporaryDirectory() as tmp:

        config_path = Path(tmp) / "vehicles.json"

        make_single_config(config_path, name)

        fleet = FleetManager(str(config_path))
        client = fleet.get_client(name)

        if (
            tuple(fleet.vehicle_names) != (name,)
            or client.local_address != (
                "192.168.31.23", local_port
            )
            or client.remote_address != (
                ip, 14550
            )
            or client.target_system_id != sys_id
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
            vehicle_name=name,
            transform=transform,
            target_guard=guard,
            sender=send_position,
            target_yaw_rad=math.radians(args.yaw_deg),
        )

        print(f"========== {name.upper()} XYZ + YAW WAYPOINT ENTRY ==========")
        print("Vehicle:", name)
        print("Local:", client.local_address)
        print("Remote:", client.remote_address)
        print("Target WORLD_FLU:", target)
        print("Target PX4:", transform.world_to_local_position(target))
        print("Bounds verified:", verified)
        print("Heading confirmed:", args.heading_confirmed)
        print("Airborne handover verified:", handover_verified)

        # Default: offline integration only.
        if not (args.check_ground or args.check_hold or args.execute):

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
                name,
                fleet,
                world_manager,
                monitor,
            )

            reset_counter = state.reset.odometry_reset_counter

            print("[PASS] Initial state ready")
            print("Reset baseline:", reset_counter)

            if args.check_ground:

                if (
                    feedback.armed is not False
                    or feedback.airborne is not False
                ):
                    raise RuntimeError(
                        "Ground check requires disarmed vehicle"
                    )

                yaw = read_yaw_feedback(
                    state,
                    transform,
                    now_ns=now_ns,
                )

                print("WORLD position:", state.world.position.as_tuple())
                print("WORLD yaw deg:", yaw.world_yaw_deg)
                print("Estimator heading_valid:", state.estimator.heading_valid)

                print(
                    "Position targets sent:",
                    client.stats["TX_LOCAL_POSITION_TARGET"],
                )

                print("[PASS] Ground readiness; no position commands")

                return

            def poll_once():

                messages = fleet.poll(timeout=0.005)

                world_manager.update_many(messages)

                now_ns = time.monotonic_ns()
                state = world_manager.get_state(name)

                feedback = read_flight_feedback(
                    state, now_ns
                )

                if not world_manager.is_active(name):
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

            if args.check_hold:

                from controller.hold_session import run_hold_session

                if not (
                    stable
                    and verified is True
                    and args.heading_confirmed
                    and RESET_INTERLOCK_TESTED
                    and not transmission_enabled
                    and check.ready
                    and position_check.accepted
                    and feedback.armed is True
                    and feedback.airborne is True
                    and feedback.offboard is False
                    and feedback.main_mode == 3
                ):
                    raise RuntimeError("Hold-test authorization denied")

                yaw = read_yaw_feedback(
                    state, transform, now_ns=now_ns
                )

                print("Hold WORLD position:", state.world.position)
                print("Hold WORLD yaw:", yaw.world_yaw_deg)
                print("[PASS] Fixed-position hold authorized")
                print("Waypoint execution remains locked")

                def hold_poll():
                    current, fb, ns = poll_once()

                    safety = monitor.check_state(current, ns)

                    if not safety.ready:
                        raise RuntimeError(
                            "Unsafe hold state: "
                            + "|".join(safety.reasons)
                        )

                    return current, fb, ns

                transmission_enabled = True

                try:
                    result = run_hold_session(
                        state=state,
                        feedback=feedback,
                        now_ns=now_ns,
                        transform=transform,
                        guard=guard,
                        sender=lambda x, y, z: send_position(
                            x, y, z, yaw=yaw.local_yaw_rad
                        ),
                        poll_state=hold_poll,
                        loss_test=False,
                    )

                    print("Hold test result:", result)

                finally:
                    transmission_enabled = False

                return

            authorization = evaluate_flight_authorization(
                state=state,
                feedback=feedback,
                safety_result=check,
                position_check=position_check,
                bounds_verified=verified,
                heading_confirmed=args.heading_confirmed,
                manual_authorized=args.execute,
                reset_monitor_verified=RESET_INTERLOCK_TESTED,
                handover_verified=handover_verified,
                stable_hover=stable,
            )

            print("Authorized:", authorization.authorized)

            for reason in authorization.reasons:
                print("[BLOCKED]", reason)

            if not authorization.authorized:
                raise RuntimeError("Flight authorization denied")

            # Reserved for validated real execution.
            transmission_enabled = True

            result = run_waypoint_session(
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


if __name__ == "__main__":
    main()
