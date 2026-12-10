"""Adapter between FormationMission and vehicle references."""

import math

from state.vehicle_state import Vector3

from formation.combined_motion import (
    MotionState,
    CombinedMotion,
    check_motion,
)

from formation.leader_follower import wrap_angle


ZERO = Vector3(0.0, 0.0, 0.0)

MIN_HEIGHT = 0.45
MAX_HEIGHT = 2.00


def convert_yaw(yaw, convert_vector):

    if not math.isfinite(yaw):
        raise ValueError("INVALID_YAW")

    heading = Vector3(
        math.cos(yaw),
        math.sin(yaw),
        0.0,
    )

    converted = convert_vector(heading)

    if not converted.is_finite():
        raise ValueError("INVALID_HEADING")

    if math.hypot(converted.x, converted.y) < 1e-9:
        raise ValueError("INVALID_HORIZONTAL_HEADING")

    return wrap_angle(
        math.atan2(converted.y, converted.x)
    )


def locked_to_motion(names, targets, transforms):

    names = tuple(names)

    if len(names) != 2 or len(set(names)) != 2:
        raise ValueError("DUAL_VEHICLE_REQUIRED")

    states = []

    for name in names:

        wp, lp, local_yaw = targets[name]
        transform = transforms[name]

        if not (wp.is_finite() and lp.is_finite()):
            raise ValueError(name + ":INVALID_POSITION")

        if not MIN_HEIGHT <= wp.z <= MAX_HEIGHT:
            raise ValueError(name + ":INVALID_HEIGHT")

        converted = transform.world_to_local_position(wp)

        if math.dist(
            converted.as_tuple(),
            lp.as_tuple(),
        ) > 1e-6:

            raise ValueError(
                name + ":INITIAL_TRANSFORM_MISMATCH"
            )

        world_yaw = convert_yaw(
            local_yaw,
            transform.local_to_world_velocity,
        )

        states.append(
            MotionState(
                position=wp,
                velocity=ZERO,
                acceleration=ZERO,
                yaw_rad=world_yaw,
                yaw_rate_rad_s=0.0,
                yaw_acceleration_rad_s2=0.0,
            )
        )

    leader, follower = states

    return CombinedMotion(
        leader=leader,
        follower=follower,
        horizontal_distance_m=math.hypot(
            follower.position.x - leader.position.x,
            follower.position.y - leader.position.y,
        ),
    )


def motion_to_targets(
    motion,
    names,
    transforms,
    guard,
    limits,
):

    names = tuple(names)

    if len(names) != 2 or len(set(names)) != 2:
        raise ValueError("DUAL_VEHICLE_REQUIRED")

    result = check_motion(
        motion,
        guard,
        limits,
    )

    if not result.accepted:
        raise RuntimeError(
            "REFERENCE_REJECTED:"
            + "|".join(result.reasons)
        )

    targets = {}

    for name, state in zip(
        names,
        (motion.leader, motion.follower),
    ):

        transform = transforms[name]
        wp = state.position

        if not MIN_HEIGHT <= wp.z <= MAX_HEIGHT:
            raise RuntimeError(
                name + ":REFERENCE_HEIGHT_INVALID"
            )

        lp = transform.world_to_local_position(wp)

        local_yaw = convert_yaw(
            state.yaw_rad,
            transform.world_to_local_velocity,
        )

        if not lp.is_finite():
            raise RuntimeError(
                name + ":INVALID_LOCAL_TARGET"
            )

        targets[name] = (
            wp,
            lp,
            local_yaw,
        )

    return targets
