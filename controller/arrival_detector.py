"""
指定位置点到达判定模块。

基于真实飞机的世界坐标位置、速度及数据时间戳，
判断飞机是否稳定到达目标。

不发送飞行控制指令。
"""

import math
import time

from dataclasses import dataclass

from state.vehicle_state import Vector3, VehicleState


@dataclass(frozen=True)
class ArrivalConfig:

    horizontal_tolerance_m: float = 0.05

    vertical_tolerance_m: float = 0.03

    velocity_tolerance_mps: float = 0.05

    dwell_time_s: float = 1.0

    position_timeout_ms: float = 3000.0

    max_sample_gap_ms: float = 100.0

    world_frame: str = "WORLD_FLU"

    def __post_init__(self):

        for value in (
            self.horizontal_tolerance_m,
            self.vertical_tolerance_m,
            self.velocity_tolerance_mps,
            self.dwell_time_s,
            self.position_timeout_ms,
            self.max_sample_gap_ms,
        ):

            if not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid arrival config")


@dataclass(frozen=True)
class ArrivalResult:

    reached: bool = False

    within_tolerance: bool = False

    horizontal_error_m: float | None = None

    vertical_error_m: float | None = None

    distance_error_m: float | None = None

    speed_mps: float | None = None

    dwell_time_s: float = 0.0

    reason: str = ""


class ArrivalDetector:

    def __init__(
        self,
        target: Vector3,
        config: ArrivalConfig | None = None,
    ):

        if not target.is_finite():
            raise ValueError("Invalid arrival target")

        self.target = target

        self.config = config or ArrivalConfig()

        self.inside_since_ns = None
        self.last_sample_ns = None
        self.last_update_ns = None

    def reset(self):

        self.inside_since_ns = None
        self.last_sample_ns = None
        self.last_update_ns = None

    def _reject(self, reason: str) -> ArrivalResult:

        self.inside_since_ns = None

        return ArrivalResult(reason=reason)

    def update(
        self,
        state: VehicleState,
        trajectory_finished: bool,
        data_ready: bool,
        now_ns: int | None = None,
    ) -> ArrivalResult:

        if now_ns is None:
            now_ns = time.monotonic_ns()

        cfg = self.config

        if (
            self.last_update_ns is not None
            and now_ns < self.last_update_ns
        ):

            return self._reject("CLOCK_BACKWARD")

        self.last_update_ns = now_ns

        # 1. 安全状态检查
        if not data_ready:
            return self._reject("STATE_NOT_READY")

        world = state.world

        if (
            world.frame != cfg.world_frame
            or not world.transform_valid
        ):

            return self._reject("INVALID_WORLD_FRAME")

        if not world.timestamp.is_fresh(
            cfg.position_timeout_ms,
            now_ns,
        ):

            return self._reject("POSITION_STALE")

        position = world.position
        velocity = world.velocity

        if (
            position is None
            or velocity is None
            or not position.is_finite()
            or not velocity.is_finite()
        ):

            return self._reject("INVALID_KINEMATICS")

        # 2. 实际位置误差及速度
        dx = position.x - self.target.x
        dy = position.y - self.target.y
        dz = position.z - self.target.z

        horizontal_error = math.hypot(dx, dy)

        vertical_error = abs(dz)

        distance_error = math.hypot(dx, dy, dz)

        speed = math.hypot(*velocity.as_tuple())

        within = (
            horizontal_error <= cfg.horizontal_tolerance_m
            and vertical_error <= cfg.vertical_tolerance_m
            and speed <= cfg.velocity_tolerance_mps
        )

        # 3. 检查真实状态样本是否连续
        sample_ns = world.timestamp.receive_time_ns

        previous_ns = self.last_sample_ns

        if (
            previous_ns is not None
            and sample_ns < previous_ns
        ):

            return self._reject("SAMPLE_TIME_BACKWARD")

        new_sample = (
            previous_ns is None
            or sample_ns > previous_ns
        )

        if new_sample:

            if previous_ns is not None:

                gap_ms = (
                    sample_ns - previous_ns
                ) / 1_000_000

                if gap_ms > cfg.max_sample_gap_ms:
                    self.inside_since_ns = None

            self.last_sample_ns = sample_ns

        # 4. 必须完成参考轨迹并稳定进入目标区域
        if not trajectory_finished or not within:

            self.inside_since_ns = None

            return ArrivalResult(
                reached=False,
                within_tolerance=within,
                horizontal_error_m=horizontal_error,
                vertical_error_m=vertical_error,
                distance_error_m=distance_error,
                speed_mps=speed,
                reason=(
                    "TRAJECTORY_RUNNING"
                    if not trajectory_finished
                    else "OUTSIDE_TOLERANCE"
                ),
            )

        # 5. 只允许新状态样本开始或推进计时
        if (
            self.inside_since_ns is None
            and new_sample
        ):

            self.inside_since_ns = sample_ns

        dwell_time = 0.0

        if self.inside_since_ns is not None:

            dwell_time = (
                sample_ns - self.inside_since_ns
            ) / 1_000_000_000

        reached = (
            self.inside_since_ns is not None
            and dwell_time >= cfg.dwell_time_s
        )

        return ArrivalResult(
            reached=reached,
            within_tolerance=True,
            horizontal_error_m=horizontal_error,
            vertical_error_m=vertical_error,
            distance_error_m=distance_error,
            speed_mps=speed,
            dwell_time_s=dwell_time,
            reason=(
                "TARGET_REACHED"
                if reached
                else "WAITING_FOR_STABILITY"
            ),
        )
