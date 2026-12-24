"""
无人机基础安全状态检查模块。

仅负责状态数据检查，
不负责解锁、模式切换、飞行控制和故障处置。

检查通过不代表允许实机飞行。
"""

import time

from dataclasses import dataclass

from state.vehicle_state import VehicleState


@dataclass(frozen=True)
class SafetyConfig:

    world_frame: str = "WORLD_FLU"

    heartbeat_timeout_ms: float = 3000.0

    position_timeout_ms: float = 3000.0

    estimator_timeout_ms: float = 3000.0

    reset_timeout_ms: float = 3000.0

    landed_timeout_ms: float = 3000.0


@dataclass(frozen=True)
class SafetyResult:

    vehicle_name: str

    ready: bool

    reasons: tuple[str, ...]

    checked_at_ns: int


class SafetyMonitor:

    def __init__(
        self,
        config: SafetyConfig | None = None,
    ):

        self.config = config or SafetyConfig()

    def check_state(
        self,
        state: VehicleState,
        now_ns: int | None = None,
    ) -> SafetyResult:

        if now_ns is None:
            now_ns = time.monotonic_ns()

        cfg = self.config

        reasons = []

        # 1. 飞控在线状态
        if not state.is_online(
            cfg.heartbeat_timeout_ms,
            now_ns,
        ):
            reasons.append("HEARTBEAT_STALE")

        # 2. 解锁状态是否已知
        if state.flight.armed is None:
            reasons.append("ARMED_STATE_UNKNOWN")

        # 3. 局部位置及速度
        if not state.local.has_finite_position():
            reasons.append("LOCAL_POSITION_INVALID")

        if not state.local.has_finite_velocity():
            reasons.append("LOCAL_VELOCITY_INVALID")

        if not state.position_fresh(
            cfg.position_timeout_ms,
            now_ns,
        ):
            reasons.append("LOCAL_POSITION_STALE")

        # 4. 世界坐标状态
        world = state.world

        if world.frame != cfg.world_frame:
            reasons.append("WORLD_FRAME_MISMATCH")

        if not world.transform_valid:
            reasons.append("WORLD_TRANSFORM_INVALID")

        if (
            world.position is None
            or not world.position.is_finite()
        ):
            reasons.append("WORLD_POSITION_INVALID")

        if (
            world.velocity is None
            or not world.velocity.is_finite()
        ):
            reasons.append("WORLD_VELOCITY_INVALID")

        if not world.timestamp.is_fresh(
            cfg.position_timeout_ms,
            now_ns,
        ):
            reasons.append("WORLD_POSITION_STALE")

        # 5. EKF 状态有效性
        estimator = state.estimator

        if not estimator.timestamp.is_fresh(
            cfg.estimator_timeout_ms,
            now_ns,
        ):
            reasons.append("ESTIMATOR_STATUS_STALE")

        checks = {
            "HORIZONTAL_POSITION":
                estimator.horizontal_position_valid,

            "VERTICAL_POSITION":
                estimator.vertical_position_valid,

            "HORIZONTAL_VELOCITY":
                estimator.horizontal_velocity_valid,

            "VERTICAL_VELOCITY":
                estimator.vertical_velocity_valid,

            "ATTITUDE":
                estimator.attitude_valid,
        }

        for name, value in checks.items():

            if value is None:
                reasons.append(f"{name}_UNKNOWN")

            elif value is not True:
                reasons.append(f"{name}_INVALID")

        # 6. 里程计重置计数
        if state.reset.odometry_reset_counter is None:
            reasons.append("RESET_COUNTER_UNKNOWN")

        if not state.reset.timestamp.is_fresh(
            cfg.reset_timeout_ms,
            now_ns,
        ):
            reasons.append("RESET_COUNTER_STALE")

        # 7. 返回检查结果
        return SafetyResult(
            vehicle_name=state.name,
            ready=not reasons,
            reasons=tuple(reasons),
            checked_at_ns=now_ns,
        )
