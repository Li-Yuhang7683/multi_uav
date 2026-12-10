"""
导航目标点安全检查。

负责：
1. 世界坐标系检查
2. 目标点数值检查
3. 三维飞行空间边界检查
4. 安全余量检查

不负责轨迹生成、障碍物检测及飞行控制。
"""

import math

from dataclasses import dataclass

from state.vehicle_state import Vector3


@dataclass(frozen=True)
class FlightBounds:

    minimum: Vector3

    maximum: Vector3

    margin_m: float

    world_frame: str = "WORLD_FLU"

    def __post_init__(self):

        if not (
            self.minimum.is_finite()
            and self.maximum.is_finite()
        ):
            raise ValueError("Invalid flight bounds")

        if (
            not math.isfinite(self.margin_m)
            or self.margin_m < 0
        ):
            raise ValueError("Invalid safety margin")

        for low, high in zip(
            self.minimum.as_tuple(),
            self.maximum.as_tuple(),
        ):

            if low >= high:
                raise ValueError(
                    "Invalid boundary range"
                )

            if high - low <= 2 * self.margin_m:
                raise ValueError(
                    "Safety margin exceeds boundary"
                )

    @property
    def safe_minimum(self) -> Vector3:

        return Vector3(
            self.minimum.x + self.margin_m,
            self.minimum.y + self.margin_m,
            self.minimum.z + self.margin_m,
        )

    @property
    def safe_maximum(self) -> Vector3:

        return Vector3(
            self.maximum.x - self.margin_m,
            self.maximum.y - self.margin_m,
            self.maximum.z - self.margin_m,
        )


@dataclass(frozen=True)
class TargetCheckResult:

    accepted: bool

    target: Vector3

    reasons: tuple[str, ...]


class TargetGuard:

    def __init__(
        self,
        bounds: FlightBounds,
    ):

        self.bounds = bounds

    def check_target(
        self,
        target: Vector3,
        frame: str = "WORLD_FLU",
    ) -> TargetCheckResult:

        reasons = []

        if frame != self.bounds.world_frame:
            reasons.append("TARGET_FRAME_MISMATCH")

        if not target.is_finite():

            reasons.append("TARGET_NOT_FINITE")

        else:

            safe_min = self.bounds.safe_minimum
            safe_max = self.bounds.safe_maximum

            for axis in ("x", "y", "z"):

                value = getattr(target, axis)
                low = getattr(safe_min, axis)
                high = getattr(safe_max, axis)

                if value < low:
                    reasons.append(
                        f"TARGET_{axis.upper()}_BELOW_MIN"
                    )

                elif value > high:
                    reasons.append(
                        f"TARGET_{axis.upper()}_ABOVE_MAX"
                    )

        return TargetCheckResult(
            accepted=not reasons,
            target=target,
            reasons=tuple(reasons),
        )
