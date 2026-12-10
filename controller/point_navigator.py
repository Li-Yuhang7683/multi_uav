"""
单机指定位置点导航控制器。

集成安全检查、目标检查、Offboard 状态机、
轨迹生成、到达判定及目标发送调度。

不自动解锁、起飞或切换飞行模式。
"""

import time

from dataclasses import dataclass

from state.vehicle_state import Vector3, VehicleState
from state.coordinate_transform import CoordinateTransform

from safety.safety_monitor import SafetyMonitor
from safety.target_guard import TargetGuard

from planner.point_to_point import PointToPointTrajectory

from math import isfinite
from controller.arrival_detector import ArrivalConfig, ArrivalDetector
from controller.setpoint_streamer import SetpointStreamer

from controller.offboard_state_machine import (
    OffboardPhase,
    OffboardInputs,
    OffboardStateMachine,
)


@dataclass(frozen=True)
class NavigationResult:

    phase: OffboardPhase

    completed: bool

    reference_world: Vector3 | None

    reference_local: Vector3 | None

    reason: str


class PointNavigator:

    def __init__(
        self,
        vehicle_name: str,
        transform: CoordinateTransform,
        target_guard: TargetGuard,
        sender,
        *,
        start_speed_limit_m_s: float = 0.05,
        hold_error_limit_m: float = 0.05,
        arrival_timeout_s: float = 10.0,
        arrival_config: ArrivalConfig | None = None,
    ):


        # Navigation constraints; defaults preserve real-flight behavior.
        for name, value in (
            ("start_speed_limit_m_s", start_speed_limit_m_s),
            ("hold_error_limit_m", hold_error_limit_m),
            ("arrival_timeout_s", arrival_timeout_s),
        ):
            if not isfinite(value) or value <= 0:
                raise ValueError(f"Invalid navigation limit: {name}")

        self.start_speed_limit_m_s = float(start_speed_limit_m_s)
        self.hold_error_limit_m = float(hold_error_limit_m)
        self.arrival_timeout_s = float(arrival_timeout_s)

        self.arrival_config = (
            arrival_config
            if arrival_config is not None
            else ArrivalConfig()
        )

        self.vehicle_name = vehicle_name

        self.transform = transform
        self.target_guard = target_guard

        self.monitor = SafetyMonitor()

        self.fsm = OffboardStateMachine()

        self.streamer = SetpointStreamer(
            sender=sender,
            frequency_hz=20.0,
        )

        self.target = None
        self.hold_position = None

        self.trajectory = None
        self.trajectory_started_ns = None

        self.arrival = None

        self.reset_counter = None

        self.reference_world = None
        self.reference_local = None

        self.completed = False

    def _result(self):

        return NavigationResult(
            phase=self.fsm.phase,
            completed=self.completed,
            reference_world=self.reference_world,
            reference_local=self.reference_local,
            reason=self.fsm.reason,
        )

    def _abort(self, reason, now_ns):

        self.fsm.abort(
            reason,
            now_s=now_ns / 1e9,
        )

        self.streamer.stop()

        self.reference_world = None
        self.reference_local = None

        return self._result()

    def _check_state(self, state, now_ns):

        if state.name != self.vehicle_name:
            return "VEHICLE_IDENTITY_MISMATCH"

        result = self.monitor.check_state(
            state,
            now_ns,
        )

        if not result.ready:

            return "|".join(result.reasons)

        position_check = self.target_guard.check_target(
            state.world.position,
            frame=state.world.frame,
        )

        if not position_check.accepted:

            return (
                "CURRENT_POSITION_OUT_OF_BOUNDS:"
                + "|".join(position_check.reasons)
            )

        return ""

    def start(
        self,
        state: VehicleState,
        target: Vector3,
        *,
        flight_authorized: bool = False,
        airborne: bool = False,
        offboard: bool = False,
        now_ns: int | None = None,
    ):

        if now_ns is None:
            now_ns = time.monotonic_ns()

        if self.fsm.phase != OffboardPhase.IDLE:
            raise RuntimeError("Navigator is not idle")

        reason = self._check_state(state, now_ns)

        if reason:
            raise RuntimeError(reason)

        check = self.target_guard.check_target(
            target,
            frame="WORLD_FLU",
        )

        if not check.accepted:
            raise ValueError(
                "|".join(check.reasons)
            )

        # 第一版仅允许从稳定悬停状态开始
        if state.world.velocity.norm() > self.start_speed_limit_m_s:
            raise RuntimeError("Vehicle is not stationary")

        self.fsm.start(
            OffboardInputs(
                data_ready=True,
                flight_authorized=flight_authorized,
                armed=state.flight.armed is True,
                airborne=airborne,
                offboard=offboard,
            ),
            now_s=now_ns / 1e9,
        )

        self.target = target

        self.hold_position = state.world.position

        self.reset_counter = (
            state.reset.odometry_reset_counter
        )

        self.arrival = ArrivalDetector(target, config=self.arrival_config)

        self.streamer.start(now_ns)

        return self._result()

    def update(
        self,
        state: VehicleState,
        *,
        flight_authorized: bool = False,
        airborne: bool = False,
        offboard: bool = False,
        navigate_requested: bool = False,
        stop_requested: bool = False,
        now_ns: int | None = None,
    ):

        if now_ns is None:
            now_ns = time.monotonic_ns()

        phase = self.fsm.phase

        if phase in (
            OffboardPhase.IDLE,
            OffboardPhase.ABORTED,
        ):
            return self._result()

        # 1. 运行过程中的安全状态检查
        reason = self._check_state(state, now_ns)

        if reason:
            return self._abort(reason, now_ns)

        if (
            state.reset.odometry_reset_counter
            != self.reset_counter
        ):
            return self._abort(
                "ESTIMATOR_RESET",
                now_ns,
            )

        # 2. 计算当前参考轨迹
        target_reached = False

        reference = self.hold_position

        if phase == OffboardPhase.NAVIGATING:

            elapsed_s = (
                now_ns - self.trajectory_started_ns
            ) / 1e9

            if elapsed_s < 0:
                return self._abort(
                    "CLOCK_BACKWARD",
                    now_ns,
                )

            sample = self.trajectory.sample(elapsed_s)

            reference = sample.position

            arrival = self.arrival.update(
                state=state,
                trajectory_finished=sample.finished,
                data_ready=True,
                now_ns=now_ns,
            )

            target_reached = arrival.reached

            # 轨迹结束后仍无法到达目标
            if (
                elapsed_s > self.trajectory.duration + self.arrival_timeout_s
                and not target_reached
            ):
                return self._abort(
                    "ARRIVAL_TIMEOUT",
                    now_ns,
                )

        # 3. Offboard 状态转换
        new_phase = self.fsm.update(
            OffboardInputs(
                data_ready=True,
                flight_authorized=flight_authorized,
                armed=state.flight.armed is True,
                airborne=airborne,
                offboard=offboard,
                prestream_confirmed=(
                    self.streamer.prestream_confirmed(now_ns)
                ),
                navigate_requested=(
                    navigate_requested
                    and not self.completed
                ),
                target_reached=target_reached,
                tx_ok=not self.streamer.failed,
                stop_requested=stop_requested,
            ),
            now_s=now_ns / 1e9,
        )

        if new_phase == OffboardPhase.ABORTED:

            return self._abort(
                self.fsm.reason,
                now_ns,
            )

        # 4. 开始点到点导航
        if (
            phase == OffboardPhase.HOLD
            and new_phase == OffboardPhase.NAVIGATING
        ):

            position = state.world.position
            hold = self.hold_position

            error = Vector3(
                position.x - hold.x,
                position.y - hold.y,
                position.z - hold.z,
            )

            if (
                error.norm() > self.hold_error_limit_m
                or state.world.velocity.norm() > self.start_speed_limit_m_s
            ):
                return self._abort(
                    "UNSTABLE_NAVIGATION_START",
                    now_ns,
                )

            self.trajectory = PointToPointTrajectory(
                start=hold,
                target=self.target,
                max_velocity=0.3,
                max_acceleration=0.3,
            )

            self.trajectory_started_ns = now_ns

            self.arrival.reset()

            reference = hold

        # 5. 导航完成后保持最终目标
        if (
            phase == OffboardPhase.NAVIGATING
            and new_phase == OffboardPhase.HOLD
        ):

            self.completed = True

            self.hold_position = self.target

            reference = self.target

        # 6. 每个参考轨迹点均进行边界检查
        check = self.target_guard.check_target(
            reference,
            frame="WORLD_FLU",
        )

        if not check.accepted:

            return self._abort(
                "REFERENCE_OUT_OF_BOUNDS",
                now_ns,
            )

        # 7. 转换为 PX4 局部坐标
        self.reference_world = reference

        self.reference_local = (
            self.transform.world_to_local_position(
                reference
            )
        )

        # 8. 按发送周期调度位置指令
        self.streamer.tick(
            self.reference_local,
            now_ns=now_ns,
        )

        if self.streamer.failed:

            return self._abort(
                self.streamer.reason,
                now_ns,
            )

        return self._result()
