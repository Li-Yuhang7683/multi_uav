"""
body_4 实机影子导航测试。

真实状态接收，虚拟导航任务。

不发送位置目标、解锁、起飞或模式切换指令。
仅保留正常 GCS 心跳和消息频率配置请求。
"""

import json
import time
import tempfile

from pathlib import Path
from dataclasses import replace

from pymavlink.dialects.v20 import common as mav

from communication.fleet_manager import FleetManager

from state.vehicle_state import Vector3
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.coordinate_transform import CoordinateTransform

from safety.safety_monitor import SafetyMonitor
from safety.target_guard import FlightBounds, TargetGuard

from controller.point_navigator import PointNavigator
from controller.offboard_state_machine import OffboardPhase


NAME = "body_4"
P = OffboardPhase


class ShadowSender:
    """没有 Socket，仅在内存中保存目标。"""

    def __init__(self):

        self.targets = []

    def __call__(self, x, y, z):

        self.targets.append(
            Vector3(x, y, z)
        )

        return True


def shadow_state(real_state):
    """仅复制状态用于模拟，不修改真实飞机状态。"""

    assert real_state.flight.armed is False

    return replace(
        real_state,
        flight=replace(
            real_state.flight,
            armed=True,
        ),
    )


def main():

    config = json.loads(
        Path("config/vehicles.json").read_text(
            encoding="utf-8"
        )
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
        raise RuntimeError("Unsupported config")

    assert len(config["vehicles"]) == 1

    with tempfile.TemporaryDirectory() as tmp:

        path = Path(tmp) / "vehicles.json"

        path.write_text(
            json.dumps(config),
            encoding="utf-8",
        )

        fleet = FleetManager(str(path))

        state_manager = StateManager(fleet)

        world_manager = WorldStateManager(
            state_manager,
            "config/transforms.json",
        )

        monitor = SafetyMonitor()

        sender = ShadowSender()

        navigator = None

        activated = False
        requested = False
        interval_ack = None
        last_activation_error = ""

        try:

            fleet.open()

            client = fleet.get_client(NAME)

            assert client.target_system_id == 4
            assert client.target_component_id == 1

            print("========== SHADOW MODE ==========")
            print("Vehicle:", NAME)
            print("Real control transmission: DISABLED")

            # 1. 等待真实状态有效
            deadline = time.monotonic() + 10.0

            while time.monotonic() < deadline:

                messages = fleet.poll(timeout=0.005)

                world_manager.update_many(messages)

                state = world_manager.get_state(NAME)

                now_ns = time.monotonic_ns()

                if state.flight.armed is True:
                    raise RuntimeError(
                        "Real vehicle is armed"
                    )

                if (
                    not requested
                    and state.is_online(now_ns=now_ns)
                    and state.flight.armed is False
                ):

                    assert client.set_message_interval(
                        mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,
                        5.0,
                    )

                    requested = True

                    print("[TX] ESTIMATOR_STATUS 5 Hz")

                for received in messages:

                    msg = received.message

                    if (
                        requested
                        and msg.get_type() == "COMMAND_ACK"
                        and msg.command
                        == mav.MAV_CMD_SET_MESSAGE_INTERVAL
                        and getattr(msg, "target_system", 0)
                        in (0, client.source_system_id)
                        and getattr(msg, "target_component", 0)
                        in (0, client.source_component_id)
                    ):

                        interval_ack = int(msg.result)

                if not activated:

                    try:

                        world_manager.activate(
                            NAME,
                            now_ns=now_ns,
                        )

                        activated = True

                        print("[PASS] World transform activated")
                        print("Activation reset counter:",
                              state.reset.odometry_reset_counter)

                    except RuntimeError as exc:
                        last_activation_error = str(exc)

                ready = monitor.check_state(
                    state,
                    now_ns,
                )

                if (
                    activated
                    and ready.ready
                    and state.flight.armed is False
                    and interval_ack == mav.MAV_RESULT_ACCEPTED
                    and state.world.velocity.norm() <= 0.05
                ):

                    break

            else:

                print("\n========== DIAGNOSTICS ==========")
                print("Activated flag:", activated)
                print("World manager active:",
                      world_manager.is_active(NAME))
                print("Last activation error:",
                      last_activation_error)
                print("Interval ACK:", interval_ack)
                print("Reset counter:",
                      state.reset.odometry_reset_counter)
                print("Local position:", state.local.position)
                print("World position:", state.world.position)
                print("World transform valid:",
                      state.world.transform_valid)
                print("State statistics:",
                      state_manager.get_statistics())
                print("World statistics:",
                      world_manager.get_statistics())

                raise RuntimeError(
                    "Live state unavailable: "
                    + str(ready.reasons)
                )

            print("[PASS] Real vehicle disarmed")
            print("[PASS] Live world state ready")

            start = state.world.position

            # 2. 使用已经确认的 body_4 坐标变换
            transform = CoordinateTransform(
                local_x_yaw_rad=0.0,
                translation=Vector3(0.0, 0.0, 0.0),
            )

            reconstructed = (
                transform.local_to_world_position(
                    state.local.position
                )
            )

            assert all(
                abs(a - b) < 1e-6
                for a, b in zip(
                    reconstructed.as_tuple(),
                    start.as_tuple(),
                )
            )

            # 3. 虚拟边界，仅用于影子运行
            # 包含地面位置，不代表真实飞行场地
            bounds = FlightBounds(
                minimum=Vector3(
                    start.x - 0.5,
                    start.y - 0.5,
                    start.z - 0.5,
                ),
                maximum=Vector3(
                    start.x + 0.5,
                    start.y + 0.5,
                    start.z + 0.5,
                ),
                margin_m=0.05,
            )

            guard = TargetGuard(bounds)

            # 虚拟目标：沿 WORLD_FLU X 正方向移动20cm
            target = Vector3(
                start.x + 0.2,
                start.y,
                start.z,
            )

            print("Real start:", start)
            print("Virtual target:", target)
            print("Reset counter:",
                  state.reset.odometry_reset_counter)

            navigator = PointNavigator(
                vehicle_name=NAME,
                transform=transform,
                target_guard=guard,
                sender=sender,
            )

            # 4. 验证真实未解锁状态不能启动导航
            try:

                navigator.start(
                    state=state,
                    target=target,
                    flight_authorized=False,
                    airborne=False,
                    offboard=False,
                    now_ns=now_ns,
                )

            except RuntimeError:

                print("[PASS] Real flight start rejected")

            else:

                raise AssertionError(
                    "Real flight start accepted"
                )

            assert not sender.targets

            # 5. 在隔离的影子状态中启动模拟导航
            navigator.start(
                state=shadow_state(state),
                target=target,
                flight_authorized=True,
                airborne=True,
                offboard=False,
                now_ns=now_ns,
            )

            print("[SHADOW] PRESTREAM")

            last_phase = P.PRESTREAM

            test_start_ns = now_ns
            next_print_ns = now_ns

            reached_reference_end = False

            while (
                time.monotonic_ns() - test_start_ns
                < 15_000_000_000
            ):

                messages = fleet.poll(timeout=0.005)

                world_manager.update_many(messages)

                state = world_manager.get_state(NAME)

                now_ns = time.monotonic_ns()

                # 真实飞机必须持续保持未解锁
                if state.flight.armed is not False:

                    raise RuntimeError(
                        "Real disarmed interlock lost"
                    )

                # 必须使用真实位置、速度、时间戳、
                # EKF 状态和重置计数
                simulated_state = shadow_state(state)

                phase = navigator.fsm.phase

                simulated_offboard = phase in (
                    P.WAIT_OFFBOARD,
                    P.HOLD,
                    P.NAVIGATING,
                )

                result = navigator.update(
                    state=simulated_state,
                    flight_authorized=True,
                    airborne=True,
                    offboard=simulated_offboard,
                    navigate_requested=(phase == P.HOLD),
                    now_ns=now_ns,
                )

                if result.phase != last_phase:

                    print("[SHADOW]", result.phase.value)

                    last_phase = result.phase

                if result.phase == P.ABORTED:

                    raise RuntimeError(
                        "Shadow aborted: "
                        + result.reason
                    )

                if now_ns >= next_print_ns:

                    print("\nReal position:",
                          state.world.position)

                    print("Reference world:",
                          result.reference_world)

                    print("Reference local:",
                          result.reference_local)

                    print("Completed:", result.completed)

                    print("Shadow packets:",
                          len(sender.targets))

                    next_print_ns = (
                        now_ns + 500_000_000
                    )

                if navigator.trajectory is not None:

                    elapsed = (
                        now_ns
                        - navigator.trajectory_started_ns
                    ) / 1e9

                    if (
                        elapsed
                        >= navigator.trajectory.duration + 1.2
                    ):

                        reached_reference_end = True

                        break

            # 6. 验证参考轨迹完成，但真实飞机未到达
            assert reached_reference_end

            assert result.reference_world == target

            assert not result.completed

            assert result.phase == P.NAVIGATING

            assert len(sender.targets) >= 30

            # 所有影子目标必须在虚拟边界内
            for local_target in sender.targets:

                world_target = (
                    transform.local_to_world_position(
                        local_target
                    )
                )

                assert guard.check_target(
                    world_target
                ).accepted

            assert client.stats[
                "TX_LOCAL_POSITION_TARGET"
            ] == 0

            print("\n========== RESULT ==========")

            print("Real armed:", state.flight.armed)

            print("Reference finished:", reached_reference_end)

            print("Navigation completed:", result.completed)

            print("Final real position:", state.world.position)

            print("Final reference:", result.reference_world)

            print("Shadow packets:", len(sender.targets))

            print(
                "Real position packets:",
                client.stats["TX_LOCAL_POSITION_TARGET"],
            )

            print("[PASS] Real state integrated")

            print("[PASS] Reference trajectory completed")

            print("[PASS] False arrival prevented")

            print("[PASS] No real position targets transmitted")

            print("[PASS] Body_4 shadow verification")

        finally:

            if navigator is not None:

                navigator.streamer.stop()

            fleet.close()


if __name__ == "__main__":

    main()
