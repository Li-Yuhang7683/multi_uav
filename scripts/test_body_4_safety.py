"""
body_4 实时基础安全状态验证。

不发送位置目标、解锁或模式切换指令。
"""

import json
import time
import tempfile

from pathlib import Path
from collections import Counter
from pymavlink.dialects.v20 import common as mav

from communication.fleet_manager import FleetManager
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from safety.safety_monitor import SafetyMonitor


NAME = "body_4"
TEST_DURATION = 10.0

config = json.loads(
    Path("config/vehicles.json").read_text(
        encoding="utf-8"
    )
)

vehicles = config["vehicles"]

# 临时单机配置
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
    raise RuntimeError("Unsupported vehicles config")

assert len(config["vehicles"]) == 1

with tempfile.TemporaryDirectory() as tmp:

    config_path = Path(tmp) / "vehicles.json"

    config_path.write_text(
        json.dumps(config, indent=4),
        encoding="utf-8",
    )

    fleet = FleetManager(str(config_path))

    assert tuple(fleet.vehicle_names) == (NAME,)

    state_manager = StateManager(fleet)

    world_manager = WorldStateManager(
        state_manager,
        "config/transforms.json",
    )

    monitor = SafetyMonitor()

    activated = False
    interval_requested = False
    interval_ack = None
    estimator_arrivals = []
    ready_count = 0
    not_ready_count = 0
    reason_counts = Counter()
    last_activation_error = ""

    try:
        fleet.open()

        print("Vehicle:", NAME)
        print("World frame:", world_manager.world_frame)
        print("Waiting for live state...")

        start = time.monotonic()
        next_print = start

        while time.monotonic() - start < TEST_DURATION:

            messages = fleet.poll(timeout=0.02)
            world_manager.update_many(messages)

            state = world_manager.get_state(NAME)

            now_ns = time.monotonic_ns()

            # 检查频率配置命令的应答
            if interval_requested:
                for received in messages:
                    msg = received.message

                    if msg.get_type() == "ESTIMATOR_STATUS":
                        estimator_arrivals.append(
                            received.receive_time_ns
                        )

                    if (
                        msg.get_type() == "COMMAND_ACK"
                        and msg.command
                        == mav.MAV_CMD_SET_MESSAGE_INTERVAL
                    ):
                        client = fleet.get_client(NAME)

                        if (
                            getattr(msg, "target_system", 0)
                            in (0, client.source_system_id)
                            and getattr(msg, "target_component", 0)
                            in (0, client.source_component_id)
                        ):
                            interval_ack = int(msg.result)

                            print(
                                "[ACK] SET_MESSAGE_INTERVAL:",
                                interval_ack,
                            )

            # 只在启动阶段请求一次
            if (
                not interval_requested
                and state.is_online(now_ns=now_ns)
                and state.flight.armed is False
            ):
                client = fleet.get_client(NAME)

                sent = client.set_message_interval(
                    message_id=mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,
                    frequency_hz=5.0,
                )

                if not sent:
                    raise RuntimeError(
                        "Message interval request failed"
                    )

                interval_requested = True

                print(
                    "[TX] ESTIMATOR_STATUS requested at 5 Hz"
                )


            # 仅允许首次激活，不自动重新激活
            if not activated:
                try:
                    world_manager.activate(
                        NAME,
                        now_ns=now_ns,
                    )

                    activated = True

                    print("[PASS] World transform activated")

                except RuntimeError as exc:
                    last_activation_error = str(exc)

            result = monitor.check_state(
                state,
                now_ns,
            )

            now = time.monotonic()

            if now < next_print:
                continue

            next_print = now + 1.0

            est = state.estimator

            print(
                f"\n[{now - start:.1f}s]"
                f" ready={result.ready}"
            )

            print("Armed:", state.flight.armed)
            print("Online:", state.is_online(now_ns=now_ns))

            print(
                "Position age:",
                round(state.position_age_ms(now_ns), 2),
                "ms",
            )

            print("World position:", state.world.position)
            print("World velocity:", state.world.velocity)
            print("World frame:", state.world.frame)
            print("Transform valid:", state.world.transform_valid)

            print("Estimator flags:", est.raw_flags)

            if est.raw_flags is not None:
                print("Flags binary:", bin(est.raw_flags))

            print("Horizontal position:", est.horizontal_position_valid)
            print("Vertical position:", est.vertical_position_valid)
            print("Horizontal velocity:", est.horizontal_velocity_valid)
            print("Vertical velocity:", est.vertical_velocity_valid)
            print("Attitude valid:", est.attitude_valid)
            print("Heading valid:", est.heading_valid)

            print(
                "Reset counter:",
                state.reset.odometry_reset_counter,
            )

            print("Reasons:", result.reasons)

            if activated:
                if result.ready:
                    ready_count += 1
                else:
                    not_ready_count += 1
                    reason_counts.update(result.reasons)
            else:
                print("Activation:", last_activation_error)

        final_result = monitor.check_state(
            world_manager.get_state(NAME)
        )

        print("\n========== RESULT ==========")


        measured_hz = 0.0

        if len(estimator_arrivals) >= 2:
            elapsed = (
                estimator_arrivals[-1]
                - estimator_arrivals[0]
            ) / 1e9

            if elapsed > 0:
                measured_hz = (
                    len(estimator_arrivals) - 1
                ) / elapsed

        interval_ok = (
            interval_requested
            and interval_ack == mav.MAV_RESULT_ACCEPTED
            and 4.0 <= measured_hz <= 6.0
        )

        print("Interval requested:", interval_requested)
        print("Interval ACK:", interval_ack)
        print("ESTIMATOR_STATUS Hz:", round(measured_hz, 2))
        print("Interval verified:", interval_ok)

        print("Activated:", activated)
        print("Ready snapshots:", ready_count)
        print("Not ready snapshots:", not_ready_count)
        print("Failure reasons:", dict(reason_counts))
        print("Final ready:", final_result.ready)
        print("Final reasons:", final_result.reasons)

        print(
            "State statistics:",
            state_manager.get_statistics(),
        )

        print(
            "World statistics:",
            world_manager.get_statistics(),
        )

        if (
            activated
            and ready_count > 0
            and interval_ok
            and not_ready_count == 0
            and final_result.ready
            and world_manager.is_active(NAME)
        ):
            print("[PASS] Live SafetyMonitor verification")
        else:
            print("[FAIL] Live SafetyMonitor verification")

    finally:
        fleet.close()
