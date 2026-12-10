"""
三维点到点平滑轨迹生成。

采用五次多项式时间参数化直线轨迹。

输入输出均为 WORLD_FLU 坐标，
位置单位 m，速度单位 m/s，
加速度单位 m/s^2。

不负责通信、障碍物检测及飞行控制。
"""

import math

from dataclasses import dataclass

from state.vehicle_state import Vector3


@dataclass(frozen=True)
class TrajectorySample:

    position: Vector3

    velocity: Vector3

    acceleration: Vector3

    finished: bool


class PointToPointTrajectory:

    def __init__(
        self,
        start: Vector3,
        target: Vector3,
        max_velocity: float = 0.3,
        max_acceleration: float = 0.3,
        min_duration: float = 1.0,
    ):

        if not (
            start.is_finite()
            and target.is_finite()
        ):
            raise ValueError("Invalid trajectory endpoint")

        for value in (
            max_velocity,
            max_acceleration,
            min_duration,
        ):

            if not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid trajectory limit")

        self.start = start
        self.target = target

        self.max_velocity = max_velocity
        self.max_acceleration = max_acceleration

        self.delta = Vector3(
            target.x - start.x,
            target.y - start.y,
            target.z - start.z,
        )

        self.distance = math.hypot(
            *self.delta.as_tuple()
        )

        if not math.isfinite(self.distance):
            raise ValueError("Invalid trajectory distance")

        if self.distance == 0.0:

            self.duration = 0.0

        else:

            # 五次多项式最大归一化速度：1.875
            duration_velocity = (
                1.875 * self.distance
                / max_velocity
            )

            # 最大归一化加速度：10 / sqrt(3)
            duration_acceleration = math.sqrt(
                (10.0 / math.sqrt(3.0))
                * self.distance
                / max_acceleration
            )

            self.duration = max(
                min_duration,
                duration_velocity,
                duration_acceleration,
            )

            if not math.isfinite(self.duration):
                raise ValueError("Invalid trajectory duration")

    def sample(
        self,
        elapsed_s: float,
    ) -> TrajectorySample:

        if (
            not math.isfinite(elapsed_s)
            or elapsed_s < 0.0
        ):
            raise ValueError("Invalid trajectory time")

        zero = Vector3(0.0, 0.0, 0.0)

        # 轨迹结束后保持最终位置
        if elapsed_s >= self.duration:

            return TrajectorySample(
                position=self.target,
                velocity=zero,
                acceleration=zero,
                finished=True,
            )

        # 归一化时间
        u = elapsed_s / self.duration

        # 五次多项式
        s = (
            10 * u**3
            - 15 * u**4
            + 6 * u**5
        )

        # 一阶时间导数
        ds = (
            30 * u**2 * (1 - u)**2
        ) / self.duration

        # 二阶时间导数
        dds = (
            60 * u
            - 180 * u**2
            + 120 * u**3
        ) / self.duration**2

        position = Vector3(
            self.start.x + self.delta.x * s,
            self.start.y + self.delta.y * s,
            self.start.z + self.delta.z * s,
        )

        velocity = Vector3(
            self.delta.x * ds,
            self.delta.y * ds,
            self.delta.z * ds,
        )

        acceleration = Vector3(
            self.delta.x * dds,
            self.delta.y * dds,
            self.delta.z * dds,
        )

        return TrajectorySample(
            position=position,
            velocity=velocity,
            acceleration=acceleration,
            finished=False,
        )
