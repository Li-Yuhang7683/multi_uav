"""
body_4 单机导航程序入口。

当前版本仅支持 PREVIEW_ONLY 和 RUNTIME_CHECK。
使用真实飞机状态，但禁止发送飞行控制指令。
"""

import argparse
import json
import time
import tempfile

from pathlib import Path

from pymavlink.dialects.v20 import common as mav

from communication.fleet_manager import FleetManager

from state.vehicle_state import Vector3
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.coordinate_transform import CoordinateTransform

from safety.safety_monitor import SafetyMonitor
from safety.flight_authorization import (
    AuthorizationInputs,
    FlightAuthorization,
)
from safety.target_guard import FlightBounds, TargetGuard

from controller.flight_feedback import read_flight_feedback
from controller.point_navigator import PointNavigator

from planner.point_to_point import PointToPointTrajectory


NAME = "body_4"


def parse_args():

    parser = argparse.ArgumentParser(
        description="body_4 navigation preview"
    )

    parser.add_argument(
        "--target",
        type=float,
        nargs=3,
        required=True,
        metavar=("X", "Y", "Z"),
    )

    parser.add_argument(
        "--check-runtime",
        action="store_true",
        help="Run ground-only real-time integration check",
    )

    parser.add_argument(
        "--heading-confirmed",
        action="store_true",
        help="Operator confirms indoor heading; ground check only",
    )

    args = parser.parse_args()

    if args.heading_confirmed and not args.check_runtime:
        parser.error("--heading-confirmed requires --check-runtime")

    return args


def load_flight_bounds():

    config = json.loads(
        Path("config/flight_bounds.json").read_text(
            encoding="utf-8"
        )
    )

    if config["world_frame"] != "WORLD_FLU":
        raise ValueError("Invalid world frame")

    if config["unit"] != "m":
        raise ValueError("Invalid coordinate unit")

    if type(config["verified_for_flight"]) is not bool:
        raise ValueError("Invalid flight verification flag")

    b = config["bounds"]

    bounds = FlightBounds(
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

    return bounds, config["verified_for_flight"]


def make_single_config(path):

    config = json.loads(
        Path("config/vehicles.json").read_text()
    )

    vehicles = config["vehicles"]

    if isinstance(vehicles, list):

        config["vehicles"] = [
            v for v in vehicles
            if v["name"] == NAME
        ]

    elif isinstance(vehicles, dict):

        config["vehicles"] = {
            NAME: vehicles[NAME]
        }

    else:
        raise RuntimeError("Unsupported vehicle config")

    if len(config["vehicles"]) != 1:
        raise RuntimeError("Invalid single vehicle config")

    path.write_text(
        json.dumps(config, indent=4)
    )


def wait_ready(
    fleet,
    world_manager,
    monitor,
):

    client = fleet.get_client(NAME)

    requested = False
    interval_ack = None
    activated = False

    deadline = time.monotonic() + 10.0

    last_error = "Waiting for state"

    while time.monotonic() < deadline:

        messages = fleet.poll(timeout=0.005)

        world_manager.update_many(messages)

        state = world_manager.get_state(NAME)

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
                    NAME,
                    now_ns=now_ns,
                )

                activated = True

                print("[PASS] World transform activated")

            except RuntimeError as exc:

                last_error = str(exc)

                continue

        # 激活后发生异常，不自动恢复
        if not world_manager.is_active(NAME):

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


def blocked_sender(x, y, z):
    """硬性禁止本版本发送飞行目标。"""

    raise RuntimeError(
        "Real control transmission disabled"
    )




def evaluate_flight_authorization(
    state,
    feedback,
    safety_result,
    position_check,
    bounds_verified,
    *,
    heading_confirmed=False,
    manual_authorized=False,
    reset_monitor_verified=False,
    handover_verified=False,
    stable_hover=False,
):
    """Evaluate navigation startup authorization."""

    inputs = AuthorizationInputs(
        manual_authorized=manual_authorized,
        bounds_verified=bounds_verified,

        data_ready=safety_result.ready,
        position_in_bounds=position_check.accepted,

        armed=feedback.armed,
        airborne=feedback.airborne,
        offboard=feedback.offboard,

        heading_valid=(
            heading_confirmed is True
            and state.estimator.heading_valid is not False
        ),

        reset_monitor_verified=reset_monitor_verified,
        handover_verified=handover_verified,
        stable_hover=stable_hover,
    )

    return FlightAuthorization().check_start(inputs)


def run_runtime_check(
    fleet,
    client,
    world_manager,
    monitor,
    guard,
    target,
    verified,
    initial_state,
    *,
    heading_confirmed=False,
):
    """Ground-only real-time integration check."""

    reset_counter = (
        initial_state.reset.odometry_reset_counter
    )

    deadline = time.monotonic() + 300.0
    next_report = 0.0
    reports = 0
    cycles = 0

    print("\n========== RUNTIME CHECK ==========")
    print("Vehicle:", NAME)
    print("Flight authorization: DISABLED")
    print("Position transmission: DISABLED")
    print("Initial reset counter:", reset_counter)
    print("Verified flight bounds:", verified)
    print("Target:", target)

    while time.monotonic() < deadline:

        messages = fleet.poll(timeout=0.005)
        world_manager.update_many(messages)

        now_ns = time.monotonic_ns()
        state = world_manager.get_state(NAME)

        feedback = read_flight_feedback(
            state, now_ns
        )

        # Ground test only.
        if (
            feedback.armed is not False
            or feedback.airborne is not False
            or feedback.offboard is not False
            or not feedback.heartbeat_fresh
            or not feedback.landed_state_fresh
        ):
            raise RuntimeError(
                "Ground-test flight state invalid"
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

        check = monitor.check_state(
            state, now_ns
        )

        if not check.ready:

            fault_reason = "|".join(check.reasons)

            stale_reasons = {
                "LOCAL_POSITION_STALE",
                "WORLD_POSITION_STALE",
            }

            if (
                check.reasons
                and set(check.reasons).issubset(stale_reasons)
            ):

                print("\\n========== FAULT LATCHED ==========")
                print("Fault:", fault_reason)
                print("Fault wall time:", time.time())
                print("UDP socket remains open")
                print("Position transmission: DISABLED")
                print("Observation duration: 10 seconds")

                observe_start_ns = time.monotonic_ns()
                observe_deadline_ns = (
                    observe_start_ns + 10_000_000_000
                )

                heartbeat_start = client.stats["TX_HEARTBEAT"]

                rx_total = 0
                rx_position = 0
                first_rx_ms = None
                first_position_ms = None
                last_position_ns = state.local.timestamp.receive_time_ns

                max_position_gap_ms = 0.0
                next_observe_report = 0.0

                while time.monotonic_ns() < observe_deadline_ns:

                    observed = fleet.poll(timeout=0.005)

                    for item in observed:

                        rx_total += 1

                        elapsed_ms = (
                            item.receive_time_ns - observe_start_ns
                        ) / 1e6

                        if first_rx_ms is None:
                            first_rx_ms = elapsed_ms
                            print(
                                "[RX RECOVERED]",
                                round(elapsed_ms, 3),
                                "ms after fault"
                            )

                        if item.message.get_type() == "LOCAL_POSITION_NED":

                            rx_position += 1

                            if first_position_ms is None:
                                first_position_ms = elapsed_ms

                                print(
                                    "[POSITION RECOVERED]",
                                    round(elapsed_ms, 3),
                                    "ms after fault"
                                )

                            if last_position_ns is not None:

                                gap_ms = (
                                    item.receive_time_ns
                                    - last_position_ns
                                ) / 1e6

                                max_position_gap_ms = max(
                                    max_position_gap_ms,
                                    gap_ms,
                                )

                            last_position_ns = item.receive_time_ns

                    world_manager.update_many(observed)

                    observe_now_ns = time.monotonic_ns()

                    observe_state = world_manager.get_state(NAME)

                    observe_feedback = read_flight_feedback(
                        observe_state,
                        observe_now_ns,
                    )

                    # Stop if actual flight activity is detected.
                    if (
                        observe_feedback.armed is True
                        or observe_feedback.airborne is True
                        or observe_feedback.offboard is True
                    ):
                        print("[STOP] Ground condition violated")
                        break

                    if client.stats["TX_LOCAL_POSITION_TARGET"] != 0:
                        raise RuntimeError(
                            "Unexpected position transmission"
                        )

                    elapsed_s = (
                        observe_now_ns - observe_start_ns
                    ) / 1e9

                    if elapsed_s >= next_observe_report:

                        position_age_ms = (
                            (observe_now_ns - last_position_ns) / 1e6
                            if last_position_ns is not None
                            else float("inf")
                        )

                        print(
                            f"[OBSERVE] T={elapsed_s:.2f}s | "
                            f"Wall={time.time():.6f} | "
                            f"Heartbeat={client.stats['TX_HEARTBEAT']} | "
                            f"RX={rx_total} | "
                            f"PositionRX={rx_position} | "
                            f"PositionAge={position_age_ms:.2f}ms",
                            flush=True,
                        )

                        next_observe_report = elapsed_s + 0.5

                    time.sleep(0.001)

                print("\\n========== FAULT OBSERVATION RESULT ==========")
                print("First RX recovery ms:", first_rx_ms)
                print("First position recovery ms:", first_position_ms)
                print("Max position gap ms:", max_position_gap_ms)
                print("Received messages:", rx_total)
                print("Received position messages:", rx_position)
                print(
                    "Heartbeats sent during observation:",
                    client.stats["TX_HEARTBEAT"] - heartbeat_start,
                )
                print("Client statistics:", dict(client.stats))
                print("Position packets:", client.stats["TX_LOCAL_POSITION_TARGET"])
                print("Observation end wall time:", time.time())
                print("[STOP] Observation completed; test remains failed")

            raise RuntimeError(
                "Runtime safety check failed: "
                + fault_reason
            )

        # Ground position may intentionally be outside
        # the verified flight-height range.
        position_check = guard.check_target(
            state.world.position,
            frame=state.world.frame,
        )

        heading_valid = state.estimator.heading_valid

        authorization = evaluate_flight_authorization(
            state=state,
            feedback=feedback,
            safety_result=check,
            position_check=position_check,
            bounds_verified=verified,
            heading_confirmed=heading_confirmed,
        )

        # Ground integration must always reject flight.
        if authorization.authorized:
            raise RuntimeError(
                "Unexpected flight authorization"
            )

        if client.stats[
            "TX_LOCAL_POSITION_TARGET"
        ] != 0:
            raise RuntimeError(
                "Unexpected position transmission"
            )

        cycles += 1

        if time.monotonic() >= next_report:

            print(
                f"Ready={check.ready} | "
                f"Mode={feedback.mode_name} | "
                f"Armed={feedback.armed} | "
                f"Position={state.world.position.as_tuple()} | "
                f"Speed={state.world.velocity.norm():.3f} | "
                f"InFlightBounds={position_check.accepted} | "
                f"HeadingValid={heading_valid} | "
                f"HeadingConfirmed={heading_confirmed} | "
                f"Reset={state.reset.odometry_reset_counter}",
                flush=True,
            )

            if reports == 0:
                print("\\n========== FLIGHT AUTHORIZATION ==========")
                print("Authorized:", authorization.authorized)

                for reason in authorization.reasons:
                    print("[BLOCKED]", reason)

                print("==========================================\\n")

            reports += 1
            next_report = time.monotonic() + 1.0

        time.sleep(0.001)

    if reports == 0:
        raise RuntimeError("No runtime reports")

    print("\n========== RUNTIME RESULT ==========")
    print("Loop cycles:", cycles)
    print("Reports:", reports)
    print("Reset counter:", reset_counter)
    print(
        "Position packets:",
        client.stats["TX_LOCAL_POSITION_TARGET"],
    )
    print("[PASS] Real-time state loop completed")
    print("[PASS] Runtime safety checks maintained")
    print("[PASS] World transform remained active")
    print("[PASS] No observed estimator reset")
    print("[PASS] FlightAuthorization evaluated")
    print("[PASS] Flight authorization remained denied")
    print("[PASS] No real position targets transmitted")
    print("Flight authorization: DISABLED")



def main():

    args = parse_args()

    target = Vector3(*args.target)

    bounds, verified = load_flight_bounds()

    guard = TargetGuard(bounds)

    target_check = guard.check_target(target)

    if not target_check.accepted:

        raise ValueError(
            "Invalid target: "
            + "|".join(target_check.reasons)
        )

    print("========== BODY_4 NAVIGATION ==========")
    print("Mode:", "RUNTIME_CHECK" if args.check_runtime else "PREVIEW_ONLY")
    print("Flight authorization: DISABLED")
    print("Real control transmission: DISABLED")
    print("Bounds config: config/flight_bounds.json")
    print("Verified for flight:", verified)
    print("Safe minimum:", bounds.safe_minimum)
    print("Safe maximum:", bounds.safe_maximum)
    print("Target WORLD_FLU:", target)

    with tempfile.TemporaryDirectory() as tmp:

        config_path = Path(tmp) / "vehicles.json"

        make_single_config(config_path)

        fleet = FleetManager(str(config_path))

        state_manager = StateManager(fleet)

        world_manager = WorldStateManager(
            state_manager,
            "config/transforms.json",
        )

        monitor = SafetyMonitor()

        try:

            fleet.open()

            client = fleet.get_client(NAME)

            if (
                client.target_system_id != 4
                or client.target_component_id != 1
            ):

                raise RuntimeError(
                    "Unexpected vehicle identity"
                )

            state, feedback, now_ns = wait_ready(
                fleet,
                world_manager,
                monitor,
            )

            print("[PASS] Live state ready")

            if args.check_runtime:
                run_runtime_check(
                    fleet=fleet,
                    client=client,
                    world_manager=world_manager,
                    monitor=monitor,
                    guard=guard,
                    target=target,
                    verified=verified,
                    initial_state=state,
                    heading_confirmed=args.heading_confirmed,
                )
                return


            print("Flight feedback:", feedback)

            start = state.world.position

            print("Current WORLD_FLU:", start)

            current_check = guard.check_target(
                start,
                frame=state.world.frame,
            )

            if not current_check.accepted:

                raise RuntimeError(
                    "Current position outside preview bounds: "
                    + "|".join(current_check.reasons)
                )

            # 使用已标定的 body_4 坐标变换
            transform = CoordinateTransform(
                local_x_yaw_rad=0.0,
                translation=Vector3(0.0, 0.0, 0.0),
            )

            reconstructed = (
                transform.local_to_world_position(
                    state.local.position
                )
            )

            if any(
                abs(a - b) > 1e-6
                for a, b in zip(
                    reconstructed.as_tuple(),
                    start.as_tuple(),
                )
            ):

                raise RuntimeError(
                    "Coordinate transform mismatch"
                )

            navigator = PointNavigator(
                vehicle_name=NAME,
                transform=transform,
                target_guard=guard,
                sender=blocked_sender,
            )

            # 使用真实状态验证飞行启动联锁
            try:

                navigator.start(
                    state=state,
                    target=target,
                    flight_authorized=False,
                    airborne=feedback.airborne is True,
                    offboard=feedback.offboard is True,
                    now_ns=now_ns,
                )

            except RuntimeError as exc:

                print("[PASS] Flight start blocked:", exc)

            else:

                raise RuntimeError(
                    "Unexpected navigation start"
                )

            # 仅生成数学参考轨迹
            trajectory = PointToPointTrajectory(
                start=start,
                target=target,
                max_velocity=0.3,
                max_acceleration=0.3,
            )

            print("\n========== TRAJECTORY PREVIEW ==========")

            print("Start:", start)
            print("Target:", target)
            print("Distance:", trajectory.distance, "m")
            print("Duration:", trajectory.duration, "s")

            print(
                "Target local:",
                transform.world_to_local_position(target),
            )

            print("\nReference samples:")

            for i in range(21):

                elapsed = trajectory.duration * i / 20

                sample = trajectory.sample(elapsed)

                if not guard.check_target(
                    sample.position
                ).accepted:

                    raise RuntimeError(
                        "Reference outside preview bounds"
                    )

                print(
                    f"t={elapsed:6.3f}s "
                    f"position={sample.position} "
                    f"speed={sample.velocity.norm():.3f}"
                )

            if client.stats[
                "TX_LOCAL_POSITION_TARGET"
            ] != 0:

                raise RuntimeError(
                    "Unexpected position transmission"
                )

            print("\n========== RESULT ==========")

            print("Vehicle armed:", feedback.armed)
            print("Flight mode:", feedback.mode_name)
            print("Airborne:", feedback.airborne)

            print(
                "Position packets:",
                client.stats["TX_LOCAL_POSITION_TARGET"],
            )

            print("[PASS] Navigation preview completed")
            print("[PASS] No real position targets transmitted")

        finally:

            fleet.close()


if __name__ == "__main__":
    main()
