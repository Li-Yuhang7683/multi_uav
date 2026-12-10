"""独立的 PX4 SITL 指定点导航程序。"""

import argparse
import json
import math
from pathlib import Path

from communication.fleet_manager import FleetManager
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import Vector3

from safety.target_guard import FlightBounds, TargetGuard
from controller.point_navigator import PointNavigator


ROOT = Path(__file__).resolve().parents[1]
CONFIG_DIR = ROOT / "config" / "sitl"
VEHICLE_NAME = "sim_1"


def load_json(filename):
    path = CONFIG_DIR / filename
    return json.loads(path.read_text())


def load_fleet():

    fleet = FleetManager(
        str(CONFIG_DIR / "vehicles.json")
    )

    if tuple(fleet.vehicle_names) != (VEHICLE_NAME,):
        raise RuntimeError("Invalid SITL vehicle list")

    client = fleet.get_client(VEHICLE_NAME)

    # 强制限制为已经验证的本机仿真链路
    if client.local_address != ("127.0.0.1", 14540):
        raise RuntimeError("Invalid SITL local address")

    if client.remote_address != ("127.0.0.1", 14580):
        raise RuntimeError("Invalid SITL remote address")

    if client.target_system_id != 1:
        raise RuntimeError("Invalid SITL system ID")

    if client.target_component_id != 1:
        raise RuntimeError("Invalid SITL component ID")

    return fleet, client


def load_transform():

    config = load_json("transforms.json")

    if config["world_frame"] != "WORLD_FLU":
        raise RuntimeError("Invalid world frame")

    entry = config["transforms"][VEHICLE_NAME]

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


def load_bounds():

    config = load_json("flight_bounds.json")

    if config.get("simulation_only") is not True:
        raise RuntimeError("Not a simulation config")

    if config.get("verified_for_flight") is not False:
        raise RuntimeError("Unexpected flight permission")

    if config["world_frame"] != "WORLD_FLU":
        raise RuntimeError("Invalid bounds frame")

    if config["unit"] != "m":
        raise RuntimeError("Invalid bounds unit")

    b = config["bounds"]

    return FlightBounds(
        minimum=Vector3(
            b["x_min"],
            b["y_min"],
            b["z_min"],
        ),
        maximum=Vector3(
            b["x_max"],
            b["y_max"],
            b["z_max"],
        ),
        margin_m=config["margin_m"],
        world_frame=config["world_frame"],
    )


def blocked_sender(*args, **kwargs):
    raise RuntimeError(
        "Position transmission disabled during integration check"
    )



def run_live(fleet, client, transform, guard, target):
    import time

    from pymavlink.dialects.v20 import common as mav

    from safety.safety_monitor import SafetyMonitor
    from controller.arrival_detector import ArrivalConfig
    from controller.flight_feedback import read_flight_feedback
    from controller.offboard_state_machine import OffboardPhase

    state_manager = StateManager(fleet)

    world_manager = WorldStateManager(
        state_manager,
        str(CONFIG_DIR / "transforms.json"),
    )

    monitor = SafetyMonitor()

    # Only the previously verified SITL endpoint is allowed.
    if (
        client.local_address != ("127.0.0.1", 14540)
        or client.remote_address != ("127.0.0.1", 14580)
        or client.target_system_id != 1
        or client.target_component_id != 1
    ):
        raise RuntimeError("Unsafe SITL endpoint")

    def send_position(*args):
        if len(args) == 1 and isinstance(args[0], Vector3):
            args = args[0].as_tuple()

        if len(args) != 3:
            raise RuntimeError("Invalid sender arguments")

        return client.send_local_position_target(*args)

    navigator = PointNavigator(
        vehicle_name=VEHICLE_NAME,
        transform=transform,
        target_guard=guard,
        sender=send_position,

        # Simulation-only tolerances
        start_speed_limit_m_s=0.50,
        hold_error_limit_m=1.00,
        arrival_timeout_s=20.0,

        arrival_config=ArrivalConfig(
            horizontal_tolerance_m=0.60,
            vertical_tolerance_m=0.30,
            velocity_tolerance_mps=0.50,
            dwell_time_s=1.0,
        ),
    )

    requested = False
    activated = False
    ready = False

    def poll_state():
        messages = fleet.poll(0.005)
        world_manager.update_many(messages)

        now_ns = time.monotonic_ns()
        state = world_manager.get_state(VEHICLE_NAME)

        feedback = read_flight_feedback(
            state,
            now_ns=now_ns,
        )

        return state, feedback, now_ns

    try:
        fleet.open()

        print("========== SITL LIVE NAVIGATION ==========")
        print("Vehicle:", VEHICLE_NAME)
        print("Target:", target)
        print("Waiting for armed airborne SITL in Hold...")

        deadline = time.monotonic() + 15.0
        next_report = 0.0

        # 1. Wait for real state feedback
        while time.monotonic() < deadline:

            state, feedback, now_ns = poll_state()

            if feedback.heartbeat_fresh and not requested:

                intervals = (
                    (mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS, 5.0),
                    (mav.MAVLINK_MSG_ID_ODOMETRY, 20.0),
                    (mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 5.0),
                    (mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 30.0),
                )

                for message_id, hz in intervals:
                    if not client.set_message_interval(
                        message_id, hz
                    ):
                        raise RuntimeError(
                            f"Interval request failed: {message_id}"
                        )

                requested = True

                print("[PASS] Message intervals requested")

            if not activated:

                if (
                    state.position_fresh(
                        timeout_ms=100.0,
                        now_ns=now_ns,
                    )
                    and state.reset.odometry_reset_counter is not None
                    and state.reset.timestamp.is_fresh(
                        1000.0, now_ns
                    )
                ):
                    world_manager.activate(
                        VEHICLE_NAME,
                        now_ns=now_ns,
                    )

                    activated = world_manager.is_active(
                        VEHICLE_NAME
                    )

                    if activated:
                        print("[PASS] World transform activated")

            elif not world_manager.is_active(VEHICLE_NAME):
                raise RuntimeError("World transform invalidated")

            check = monitor.check_state(
                state,
                now_ns=now_ns,
            )

            correct_mode = (
                feedback.main_mode == 4
                and feedback.sub_mode == 3
            )

            flight_ready = (
                feedback.armed is True
                and feedback.airborne is True
                and feedback.offboard is False
                and feedback.heartbeat_fresh
                and feedback.landed_state_fresh
                and correct_mode
            )

            if time.monotonic() >= next_report:

                print(
                    "Ready:", check.ready,
                    "| Mode:", feedback.mode_name,
                    "| Armed:", feedback.armed,
                    "| Airborne:", feedback.airborne,
                    "| Reasons:", check.reasons,
                    flush=True,
                )

                next_report = time.monotonic() + 1.0

            if activated and check.ready and flight_ready:

                if not guard.check_target(
                    state.world.position
                ).accepted:
                    raise RuntimeError(
                        "Current position outside SITL bounds"
                    )

                if state.world.velocity.norm() <= 0.50:
                    ready = True
                    break

        if not ready:
            raise RuntimeError("SITL readiness timeout")

        print("[PASS] Navigation state ready")
        print("Start position:", state.world.position)
        print("Start speed:", state.world.velocity.norm())

        # 2. Start the navigator.
        # Authorization is limited to explicit SITL execution.
        result = navigator.start(
            state,
            target,
            flight_authorized=True,
            airborne=True,
            offboard=False,
            now_ns=now_ns,
        )

        previous_phase = None
        completed_at = None
        next_report = 0.0

        mission_deadline = time.monotonic() + 120.0

        # 3. Real-time navigation loop
        while time.monotonic() < mission_deadline:

            state, feedback, now_ns = poll_state()

            if (
                completed_at is not None
                and feedback.heartbeat_fresh
                and feedback.main_mode == 3
                and feedback.offboard is False
            ):
                print("[PASS] Position handover confirmed")
                return

            result = navigator.update(
                state,
                flight_authorized=(
                    feedback.heartbeat_fresh
                    and feedback.landed_state_fresh
                ),
                airborne=feedback.airborne is True,
                offboard=feedback.offboard is True,
                navigate_requested=(
                    result.phase == OffboardPhase.HOLD
                    and not result.completed
                ),
                now_ns=now_ns,
            )

            if result.phase != previous_phase:

                print(
                    "[PHASE]", result.phase.name,
                    "| Reason:", result.reason,
                    flush=True,
                )

                if result.phase == OffboardPhase.WAIT_OFFBOARD:
                    print(
                        "[READY] Run commander mode offboard NOW",
                        flush=True,
                    )

                previous_phase = result.phase

            if result.phase == OffboardPhase.ABORTED:
                raise RuntimeError(
                    f"Navigation aborted: {result.reason}"
                )

            if time.monotonic() >= next_report:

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

                next_report = time.monotonic() + 1.0

            if result.completed and completed_at is None:

                completed_at = time.monotonic()

                print("[PASS] Target reached")
                print("[PASS] Navigation completed")
                print("Final position:", state.world.position)
                print("Target:", target)
                print(
                    "Holding target. "
                    "Switch SITL to Position mode.",
                    flush=True,
                )

            if (
                completed_at is not None
                and time.monotonic() - completed_at > 30.0
            ):
                raise RuntimeError(
                    "Operator handover timeout"
                )

            time.sleep(0.001)

        raise RuntimeError("Mission timeout")

    except KeyboardInterrupt:
        print("Operator stopped navigation")

    finally:
        fleet.close()
        print("SITL position transmission stopped")



def main():

    parser = argparse.ArgumentParser(
        description="PX4 SITL PointNavigator"
    )

    parser.add_argument(
        "--target",
        type=float,
        nargs=3,
        required=True,
        metavar=("X", "Y", "Z"),
        help="Target position in WORLD_FLU, meters",
    )

    parser.add_argument(
        "--execute-sitl",
        action="store_true",
        help="Enable live control of the local SITL only",
    )

    args = parser.parse_args()
    target = Vector3(*args.target)

    fleet, client = load_fleet()
    transform = load_transform()
    bounds = load_bounds()

    guard = TargetGuard(bounds)

    result = guard.check_target(target)

    if not result.accepted:
        raise RuntimeError(
            f"Target rejected: {result.reasons}"
        )

    if args.execute_sitl:
        run_live(
            fleet, client, transform, guard, target
        )
        return

    state_manager = StateManager(fleet)

    world_manager = WorldStateManager(
        state_manager,
        str(CONFIG_DIR / "transforms.json"),
    )

    if not world_manager.has_calibration(VEHICLE_NAME):
        raise RuntimeError("Missing SITL calibration")

    navigator = PointNavigator(
        vehicle_name=VEHICLE_NAME,
        transform=transform,
        target_guard=guard,
        sender=blocked_sender,
    )

    local_target = transform.world_to_local_position(
        target
    )

    print("========== SITL NAVIGATOR ==========")
    print("Execution mode: INTEGRATION_CHECK")
    print("Vehicle:", VEHICLE_NAME)
    print("Local:", client.local_address)
    print("Remote:", client.remote_address)
    print("Frame:", world_manager.world_frame)

    print("\nWorld target:", target)
    print("PX4 target:", local_target)

    print("\nSafe minimum:", bounds.safe_minimum)
    print("Safe maximum:", bounds.safe_maximum)

    print("\n[PASS] FleetManager initialized")
    print("[PASS] StateManager initialized")
    print("[PASS] WorldStateManager initialized")
    print("[PASS] TargetGuard initialized")
    print("[PASS] PointNavigator initialized")
    print("[PASS] Target position accepted")
    print("[PASS] SITL-only endpoint verified")
    print("[PASS] No UDP connection opened")
    print("[PASS] Navigator integration check complete")


if __name__ == "__main__":
    main()
