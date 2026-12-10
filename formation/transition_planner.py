"""Smooth relative-pose transition in leader heading FLU."""

import math
from dataclasses import dataclass

from formation.leader_follower import (
    FormationOffset,
    wrap_angle,
)

from state.vehicle_state import Vector3


@dataclass(frozen=True)
class FormationSample:

    offset: FormationOffset
    velocity: Vector3
    acceleration: Vector3
    yaw_rate_rad_s: float
    finished: bool


class FormationTransitionPlanner:

    def __init__(
        self,
        start: FormationOffset,
        target: FormationOffset,
        *,
        min_horizontal_distance_m,
        max_velocity=0.15,
        max_acceleration=0.15,
        max_yaw_rate_deg=20.0,
        max_yaw_acceleration_deg=40.0,
        min_duration_s=1.0,
        direction="shortest",
    ):

        limits = (
            min_horizontal_distance_m,
            max_velocity,
            max_acceleration,
            max_yaw_rate_deg,
            max_yaw_acceleration_deg,
            min_duration_s,
        )

        if not all(
            math.isfinite(v) and v > 0
            for v in limits
        ):
            raise ValueError("Invalid trajectory limits")

        self.start = start
        self.target = target

        self.r0 = math.hypot(start.x, start.y)
        self.r1 = math.hypot(target.x, target.y)

        # Reject unsafe initial or final horizontal separation.
        if min(self.r0, self.r1) < min_horizontal_distance_m:
            raise ValueError("UNSAFE_HORIZONTAL_SEPARATION")

        self.theta0 = math.atan2(start.y, start.x)
        theta1 = math.atan2(target.y, target.x)

        raw_delta = theta1 - self.theta0

        if direction == "shortest":
            self.dtheta = wrap_angle(raw_delta)

        elif direction == "ccw":
            self.dtheta = raw_delta % (2 * math.pi)

        elif direction == "cw":
            self.dtheta = -((-raw_delta) % (2 * math.pi))

        else:
            raise ValueError("Invalid transition direction")

        self.dr = self.r1 - self.r0
        self.dz = target.z - start.z

        self.dyaw = wrap_angle(
            target.yaw_rad - start.yaw_rad
        )

        # Quintic interpolation derivative bounds.
        peak_ds = 1.875
        peak_dds = 10.0 / math.sqrt(3.0)

        r_max = max(self.r0, self.r1)

        # Bounds on derivatives with respect to progress s.
        b1 = math.hypot(
            self.dr,
            r_max * self.dtheta,
            self.dz,
        )

        b2 = math.hypot(
            r_max * self.dtheta ** 2,
            2.0 * self.dr * self.dtheta,
        )

        position_velocity_time = (
            peak_ds * b1 / max_velocity
        )

        position_acceleration_time = math.sqrt(
            (
                peak_dds * b1
                + peak_ds ** 2 * b2
            ) / max_acceleration
        )

        yaw_velocity_time = (
            peak_ds * abs(self.dyaw)
            / math.radians(max_yaw_rate_deg)
        )

        yaw_acceleration_time = math.sqrt(
            peak_dds * abs(self.dyaw)
            / math.radians(max_yaw_acceleration_deg)
        )

        self.duration = max(
            min_duration_s,
            position_velocity_time,
            position_acceleration_time,
            yaw_velocity_time,
            yaw_acceleration_time,
        )

        if not math.isfinite(self.duration):
            raise ValueError("Invalid trajectory duration")

    def sample(self, elapsed_s) -> FormationSample:

        if not math.isfinite(elapsed_s):
            raise ValueError("Invalid elapsed time")

        t = self.duration
        u = min(1.0, max(0.0, elapsed_s / t))

        # Quintic progress and derivatives.
        s = 10*u**3 - 15*u**4 + 6*u**5

        ds = (
            30*u**2 - 60*u**3 + 30*u**4
        ) / t

        dds = (
            60*u - 180*u**2 + 120*u**3
        ) / t**2

        r = self.r0 + self.dr * s
        theta = self.theta0 + self.dtheta * s

        r_dot = self.dr * ds
        r_ddot = self.dr * dds

        theta_dot = self.dtheta * ds
        theta_ddot = self.dtheta * dds

        c = math.cos(theta)
        sn = math.sin(theta)

        x = r * c
        y = r * sn
        z = self.start.z + self.dz * s

        vx = r_dot * c - r * theta_dot * sn
        vy = r_dot * sn + r * theta_dot * c
        vz = self.dz * ds

        radial_acc = r_ddot - r * theta_dot**2

        tangential_acc = (
            2 * r_dot * theta_dot
            + r * theta_ddot
        )

        ax = radial_acc * c - tangential_acc * sn
        ay = radial_acc * sn + tangential_acc * c
        az = self.dz * dds

        yaw = wrap_angle(
            self.start.yaw_rad + self.dyaw * s
        )

        offset = FormationOffset(
            x=x,
            y=y,
            z=z,
            yaw_rad=yaw,
        )

        return FormationSample(
            offset=offset,
            velocity=Vector3(vx, vy, vz),
            acceleration=Vector3(ax, ay, az),
            yaw_rate_rad_s=self.dyaw * ds,
            finished=elapsed_s >= self.duration,
        )
