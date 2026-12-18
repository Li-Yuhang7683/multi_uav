"""Yaw arrival detection using fresh attitude feedback."""

import math

from dataclasses import dataclass

from state.yaw_state import (
    wrap_angle,
    yaw_error,
    read_yaw_feedback,
)


@dataclass(frozen=True)
class YawArrivalResult:

    reached: bool
    within_tolerance: bool
    error_rad: float
    yaw_rate_rad_s: float
    dwell_s: float
    reason: str


class YawArrivalDetector:

    def __init__(
        self,
        target_yaw_rad: float,
        *,
        tolerance_rad=math.radians(15.0),
        rate_limit_rad_s=math.radians(15.0),
        dwell_s=1.0,
        max_gap_ms=100.0,
    ):

        for value in (
            tolerance_rad,
            rate_limit_rad_s,
            dwell_s,
            max_gap_ms,
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid yaw arrival config")

        self.target = wrap_angle(target_yaw_rad)

        self.tolerance = tolerance_rad
        self.rate_limit = rate_limit_rad_s
        self.dwell_ns = round(dwell_s * 1e9)
        self.max_gap_ns = round(max_gap_ms * 1e6)

        self.reset()

    def reset(self):

        self.first_stable_ns = None
        self.last_sample_ns = None

    def update(
        self,
        state,
        transform,
        *,
        trajectory_finished,
        now_ns,
    ) -> YawArrivalResult:

        # 1. Check actual yaw feedback.
        feedback = read_yaw_feedback(
            state,
            transform,
            now_ns=now_ns,
            timeout_ms=3000.0,
        )

        attitude = state.attitude
        angular_velocity = attitude.angular_velocity

        # Require angular velocity from the same ATTITUDE sample.
        if (
            angular_velocity is None
            or not angular_velocity.is_finite()
            or not attitude.angular_velocity_timestamp.is_fresh(
                3000.0, now_ns
            )
            or attitude.angular_velocity_timestamp.receive_time_ns
            != feedback.receive_time_ns
        ):
            self.reset()
            raise RuntimeError("YAW_RATE_UNAVAILABLE")

        # 2. Convert body angular velocity into Euler yaw rate.
        roll = attitude.euler.roll
        pitch = attitude.euler.pitch

        if not all(math.isfinite(v) for v in (roll, pitch)):
            self.reset()
            raise RuntimeError("ATTITUDE_INVALID")

        cos_pitch = math.cos(pitch)

        if abs(cos_pitch) < 0.2:
            self.reset()
            raise RuntimeError("YAW_RATE_SINGULARITY")

        local_yaw_rate = (
            angular_velocity.y * math.sin(roll)
            + angular_velocity.z * math.cos(roll)
        ) / cos_pitch

        world_yaw_rate = -local_yaw_rate

        # 3. Calculate shortest angular error.
        error = yaw_error(
            self.target,
            feedback.world_yaw_rad,
        )

        within = (
            abs(error) <= self.tolerance
            and abs(world_yaw_rate) <= self.rate_limit
        )

        sample_ns = feedback.receive_time_ns

        # 4. Validate feedback timestamp continuity.
        previous = self.last_sample_ns

        if previous is not None and sample_ns < previous:
            self.reset()
            raise RuntimeError("YAW_TIMESTAMP_BACKWARD")

        if (
            previous is not None
            and sample_ns - previous > self.max_gap_ns
        ):
            self.first_stable_ns = None

        is_new = (
            previous is None or sample_ns > previous
        )

        self.last_sample_ns = sample_ns

        # 5. Start dwell only after trajectory completion.
        if trajectory_finished is not True or not within:

            self.first_stable_ns = None

        elif is_new and self.first_stable_ns is None:

            self.first_stable_ns = sample_ns

        elapsed_ns = (
            sample_ns - self.first_stable_ns
            if self.first_stable_ns is not None
            else 0
        )

        reached = (
            trajectory_finished is True
            and within
            and self.first_stable_ns is not None
            and elapsed_ns >= self.dwell_ns
        )

        if trajectory_finished is not True:
            reason = "TRAJECTORY_RUNNING"
        elif abs(error) > self.tolerance:
            reason = "YAW_ERROR"
        elif abs(world_yaw_rate) > self.rate_limit:
            reason = "YAW_RATE_TOO_HIGH"
        elif reached:
            reason = "REACHED"
        else:
            reason = "DWELL_REQUIRED"

        return YawArrivalResult(
            reached=reached,
            within_tolerance=within,
            error_rad=error,
            yaw_rate_rad_s=world_yaw_rate,
            dwell_s=elapsed_ns / 1e9,
            reason=reason,
        )
