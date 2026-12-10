"""Offline coordinated trajectory time scaling."""

import math

from dataclasses import dataclass, replace

from formation.combined_motion import (
    MotionLimits,
    sample_combined_motion,
    check_motion,
    norm,
    scale,
)


def scale_state(state, factor):

    return replace(
        state,
        velocity=scale(
            state.velocity, 1.0 / factor
        ),
        acceleration=scale(
            state.acceleration, 1.0 / factor**2
        ),
        yaw_rate_rad_s=(
            state.yaw_rate_rad_s / factor
        ),
        yaw_acceleration_rad_s2=(
            state.yaw_acceleration_rad_s2
            / factor**2
        ),
    )


@dataclass(frozen=True)
class CoordinatedTimingPlan:

    leader_at: object
    planner: object
    factor: float

    @property
    def original_duration(self):

        return self.planner.duration

    @property
    def duration(self):

        return self.original_duration * self.factor

    def sample(self, elapsed_s):

        if not math.isfinite(elapsed_s):
            raise ValueError("INVALID_ELAPSED_TIME")

        if not 0.0 <= elapsed_s <= self.duration:
            raise ValueError("TIME_OUTSIDE_PLAN")

        base_time = min(
            elapsed_s / self.factor,
            self.original_duration,
        )

        original = sample_combined_motion(
            self.leader_at(base_time),
            self.planner,
            base_time,
        )

        return replace(
            original,
            leader=scale_state(
                original.leader,
                self.factor,
            ),
            follower=scale_state(
                original.follower,
                self.factor,
            ),
        )


def required_factor(state, limits):

    return max(
        1.0,

        norm(state.velocity)
        / limits.max_velocity,

        math.sqrt(
            norm(state.acceleration)
            / limits.max_acceleration
        ),

        abs(state.yaw_rate_rad_s)
        / math.radians(
            limits.max_yaw_rate_deg
        ),

        math.sqrt(
            abs(state.yaw_acceleration_rad_s2)
            / math.radians(
                limits.max_yaw_acceleration_deg
            )
        ),
    )


def build_coordinated_plan(
    leader_at,
    planner,
    guard,
    limits=MotionLimits(),
    *,
    sample_interval_s=0.02,
    max_duration_s=120.0,
    scaling_margin=1.05,
):

    if not all(
        math.isfinite(v) and v > 0
        for v in (
            sample_interval_s,
            max_duration_s,
            planner.duration,
        )
    ):
        raise ValueError("INVALID_TIMING_CONFIG")

    if not (
        math.isfinite(scaling_margin)
        and scaling_margin >= 1.0
    ):
        raise ValueError("INVALID_SCALING_MARGIN")

    if planner.duration > max_duration_s:
        raise ValueError("TRAJECTORY_TOO_LONG")

    dynamic_reasons = {
        f"{name}_{suffix}"

        for name in (
            "LEADER",
            "FOLLOWER",
        )

        for suffix in (
            "VELOCITY_LIMIT",
            "ACCELERATION_LIMIT",
            "YAW_RATE_LIMIT",
            "YAW_ACCELERATION_LIMIT",
        )
    }

    count = math.ceil(
        planner.duration / sample_interval_s
    )

    if count > 20000:
        raise ValueError("TOO_MANY_SAMPLES")

    factor = 1.0

    for i in range(count + 1):

        t = min(
            i * sample_interval_s,
            planner.duration,
        )

        motion = sample_combined_motion(
            leader_at(t),
            planner,
            t,
        )

        result = check_motion(
            motion,
            guard,
            limits,
        )

        # Geometry violations cannot be solved
        # by slowing down the trajectory.
        geometry_errors = [
            reason
            for reason in result.reasons
            if reason not in dynamic_reasons
        ]

        if geometry_errors:

            raise ValueError(
                "GEOMETRY_REJECTED:"
                + "|".join(geometry_errors)
            )

        factor = max(
            factor,
            required_factor(
                motion.leader, limits
            ),
            required_factor(
                motion.follower, limits
            ),
        )

    if factor > 1.0:
        factor *= scaling_margin

    plan = CoordinatedTimingPlan(
        leader_at=leader_at,
        planner=planner,
        factor=factor,
    )

    if plan.duration > max_duration_s:

        raise ValueError(
            "SCALED_TRAJECTORY_TOO_LONG"
        )

    # Revalidate the scaled trajectory using
    # the original geometric sampling grid.
    for i in range(count + 1):

        base_time = min(
            i * sample_interval_s,
            planner.duration,
        )

        elapsed = min(
            base_time * factor,
            plan.duration,
        )

        result = check_motion(
            plan.sample(elapsed),
            guard,
            limits,
        )

        if not result.accepted:

            raise ValueError(
                "SCALED_TRAJECTORY_REJECTED:"
                + "|".join(result.reasons)
            )

    return plan
