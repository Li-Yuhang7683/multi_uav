"""Rigid three-dimensional formation translation in WORLD_FLU."""

import math

from state.vehicle_state import Vector3

from formation.leader_follower import (
    FormationOffset,
    wrap_angle,
)

from formation.combined_motion import (
    MotionState,
    MotionLimits,
    add,
    scale,
    rotate,
)

from formation.transition_planner import (
    FormationTransitionPlanner,
)

from formation.coordinated_timing import (
    build_coordinated_plan,
)


def build_rigid_translation(
    leader_position,
    follower_position,
    leader_yaw,
    follower_yaw,
    dx,
    dy,
    guard,
    limits=MotionLimits(),
    *,
    dz=0.0,
):

    if not all(
        math.isfinite(v)
        for v in (dx, dy, dz, leader_yaw, follower_yaw)
    ):
        raise ValueError("NONFINITE_TRANSLATION_INPUT")

    if not (
        leader_position.is_finite()
        and follower_position.is_finite()
    ):
        raise ValueError("INVALID_INITIAL_POSITION")

    delta = Vector3(dx, dy, dz)
    distance = math.hypot(dx, dy, dz)

    if distance <= 0.0:
        raise ValueError("ZERO_TRANSLATION")

    # Relative position expressed in leader heading FLU.
    relative_world = Vector3(
        follower_position.x - leader_position.x,
        follower_position.y - leader_position.y,
        follower_position.z - leader_position.z,
    )

    relative_body = rotate(
        relative_world,
        -leader_yaw,
    )

    offset = FormationOffset(
        x=relative_body.x,
        y=relative_body.y,
        z=relative_body.z,
        yaw_rad=wrap_angle(
            follower_yaw - leader_yaw
        ),
    )

    # Analytical quintic trajectory duration bounds.
    duration = max(
        1.0,
        1.875 * distance / limits.max_velocity,
        math.sqrt(
            (10.0 / math.sqrt(3.0))
            * distance
            / limits.max_acceleration
        ),
    )

    # Identical start/end offsets preserve formation shape.
    planner = FormationTransitionPlanner(
        start=offset,
        target=offset,
        min_horizontal_distance_m=(
            limits.min_horizontal_distance_m
        ),
        min_duration_s=duration,
    )

    duration = planner.duration

    def leader_at(elapsed_s):

        u = min(
            1.0,
            max(0.0, elapsed_s / duration),
        )

        s = 10*u**3 - 15*u**4 + 6*u**5

        ds = (
            30*u**2 - 60*u**3 + 30*u**4
        ) / duration

        dds = (
            60*u - 180*u**2 + 120*u**3
        ) / duration**2

        return MotionState(
            position=add(
                leader_position,
                scale(delta, s),
            ),
            velocity=scale(delta, ds),
            acceleration=scale(delta, dds),
            yaw_rad=wrap_angle(leader_yaw),
            yaw_rate_rad_s=0.0,
            yaw_acceleration_rad_s2=0.0,
        )

    return build_coordinated_plan(
        leader_at,
        planner,
        guard,
        limits,
    )
