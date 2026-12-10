"""Shortest-path quintic yaw trajectory."""

import math

from dataclasses import dataclass

from state.yaw_state import wrap_angle, yaw_error


@dataclass(frozen=True)
class YawTrajectorySample:

    yaw_rad: float
    yaw_rate_rad_s: float
    yaw_acceleration_rad_s2: float
    finished: bool


class YawTrajectory:

    def __init__(
        self,
        start_yaw_rad: float,
        target_yaw_rad: float,
        *,
        max_rate_rad_s: float = math.radians(30.0),
        max_acceleration_rad_s2: float = math.radians(60.0),
        min_duration_s: float = 1.0,
    ):

        for value in (
            max_rate_rad_s,
            max_acceleration_rad_s2,
            min_duration_s,
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid yaw trajectory limit")

        self.start = wrap_angle(start_yaw_rad)
        self.target = wrap_angle(target_yaw_rad)

        self.delta = yaw_error(
            self.target,
            self.start,
        )

        self.max_rate = max_rate_rad_s
        self.max_acceleration = max_acceleration_rad_s2

        distance = abs(self.delta)

        # Quintic trajectory:
        # s(u) = 10u^3 - 15u^4 + 6u^5
        #
        # max(ds/du) = 1.875
        # max(abs(d2s/du2)) = 10/sqrt(3)

        rate_duration = (
            1.875 * distance / self.max_rate
        )

        acceleration_duration = math.sqrt(
            (10.0 / math.sqrt(3.0))
            * distance
            / self.max_acceleration
        )

        self.duration = max(
            min_duration_s,
            rate_duration,
            acceleration_duration,
        )

    def sample(
        self,
        elapsed_s: float,
    ) -> YawTrajectorySample:

        if not math.isfinite(elapsed_s) or elapsed_s < 0:
            raise ValueError("Invalid elapsed time")

        if elapsed_s >= self.duration:

            return YawTrajectorySample(
                yaw_rad=self.target,
                yaw_rate_rad_s=0.0,
                yaw_acceleration_rad_s2=0.0,
                finished=True,
            )

        u = elapsed_s / self.duration

        s = (
            10.0 * u**3
            - 15.0 * u**4
            + 6.0 * u**5
        )

        ds = (
            30.0 * u**2
            - 60.0 * u**3
            + 30.0 * u**4
        )

        dds = (
            60.0 * u
            - 180.0 * u**2
            + 120.0 * u**3
        )

        return YawTrajectorySample(
            yaw_rad=wrap_angle(
                self.start + self.delta * s
            ),
            yaw_rate_rad_s=(
                self.delta * ds / self.duration
            ),
            yaw_acceleration_rad_s2=(
                self.delta * dds / self.duration**2
            ),
            finished=False,
        )
