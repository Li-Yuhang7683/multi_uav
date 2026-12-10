"""Combined leader-follower kinematics in WORLD_FLU."""

import math
from dataclasses import dataclass

from state.vehicle_state import Vector3

from formation.leader_follower import wrap_angle

from formation.transition_planner import (
    FormationSample,
    FormationTransitionPlanner,
)


def add(*vectors):

    return Vector3(
        sum(v.x for v in vectors),
        sum(v.y for v in vectors),
        sum(v.z for v in vectors),
    )


def scale(v, k):

    return Vector3(
        v.x * k,
        v.y * k,
        v.z * k,
    )


def norm(v):

    return math.hypot(v.x, v.y, v.z)


def rotate(v, yaw):

    c = math.cos(yaw)
    s = math.sin(yaw)

    return Vector3(
        c * v.x - s * v.y,
        s * v.x + c * v.y,
        v.z,
    )


def J(v):

    return Vector3(
        -v.y,
        v.x,
        0.0,
    )


@dataclass(frozen=True)
class MotionState:

    position: Vector3
    velocity: Vector3
    acceleration: Vector3

    yaw_rad: float
    yaw_rate_rad_s: float
    yaw_acceleration_rad_s2: float

    def __post_init__(self):

        if not all(v.is_finite() for v in (
            self.position,
            self.velocity,
            self.acceleration,
        )):
            raise ValueError("NONFINITE_MOTION_VECTOR")

        if not all(math.isfinite(v) for v in (
            self.yaw_rad,
            self.yaw_rate_rad_s,
            self.yaw_acceleration_rad_s2,
        )):
            raise ValueError("NONFINITE_YAW_STATE")


@dataclass(frozen=True)
class MotionLimits:

    max_velocity: float = 0.30
    max_acceleration: float = 0.30

    max_yaw_rate_deg: float = 30.0
    max_yaw_acceleration_deg: float = 60.0

    min_horizontal_distance_m: float = 0.40

    def __post_init__(self):

        if not all(
            math.isfinite(v) and v > 0.0
            for v in (
                self.max_velocity,
                self.max_acceleration,
                self.max_yaw_rate_deg,
                self.max_yaw_acceleration_deg,
                self.min_horizontal_distance_m,
            )
        ):
            raise ValueError("INVALID_MOTION_LIMITS")


@dataclass(frozen=True)
class CombinedMotion:

    leader: MotionState
    follower: MotionState

    horizontal_distance_m: float


@dataclass(frozen=True)
class MotionCheckResult:

    accepted: bool
    reasons: tuple


def compose_motion(
    leader: MotionState,
    relative: FormationSample,
    relative_yaw_acceleration_rad_s2: float,
) -> CombinedMotion:

    offset = relative.offset

    r = Vector3(
        offset.x,
        offset.y,
        offset.z,
    )

    r_dot = relative.velocity
    r_ddot = relative.acceleration

    yaw = leader.yaw_rad
    omega = leader.yaw_rate_rad_s
    alpha = leader.yaw_acceleration_rad_s2

    # Position
    follower_position = add(
        leader.position,
        rotate(r, yaw),
    )

    # Velocity
    rotational_velocity = scale(
        J(r),
        omega,
    )

    follower_velocity = add(
        leader.velocity,
        rotate(
            add(
                r_dot,
                rotational_velocity,
            ),
            yaw,
        ),
    )

    # Acceleration terms
    coriolis = scale(
        J(r_dot),
        2.0 * omega,
    )

    tangential = scale(
        J(r),
        alpha,
    )

    centripetal = scale(
        J(J(r)),
        omega ** 2,
    )

    follower_acceleration = add(
        leader.acceleration,
        rotate(
            add(
                r_ddot,
                coriolis,
                tangential,
                centripetal,
            ),
            yaw,
        ),
    )

    follower = MotionState(
        position=follower_position,
        velocity=follower_velocity,
        acceleration=follower_acceleration,

        yaw_rad=wrap_angle(
            yaw + offset.yaw_rad
        ),

        yaw_rate_rad_s=(
            omega + relative.yaw_rate_rad_s
        ),

        yaw_acceleration_rad_s2=(
            alpha
            + relative_yaw_acceleration_rad_s2
        ),
    )

    return CombinedMotion(
        leader=leader,
        follower=follower,
        horizontal_distance_m=math.hypot(
            offset.x,
            offset.y,
        ),
    )


def sample_combined_motion(
    leader: MotionState,
    planner: FormationTransitionPlanner,
    elapsed_s: float,
) -> CombinedMotion:

    relative = planner.sample(elapsed_s)

    duration = planner.duration

    u = min(
        1.0,
        max(0.0, elapsed_s / duration),
    )

    # Analytical second derivative of
    # quintic interpolation progress.
    dds = (
        60.0 * u
        - 180.0 * u ** 2
        + 120.0 * u ** 3
    ) / duration ** 2

    relative_yaw_acceleration = (
        planner.dyaw * dds
    )

    return compose_motion(
        leader,
        relative,
        relative_yaw_acceleration,
    )


def check_motion(
    motion: CombinedMotion,
    guard,
    limits: MotionLimits = MotionLimits(),
) -> MotionCheckResult:

    reasons = []
    eps = 1e-9

    for name, state in (
        ("LEADER", motion.leader),
        ("FOLLOWER", motion.follower),
    ):

        # Position/geofence constraint
        result = guard.check_target(
            state.position
        )

        if not result.accepted:

            for reason in result.reasons:

                reasons.append(
                    f"{name}_BOUNDS:{reason}"
                )

        # Translational speed
        if norm(state.velocity) > (
            limits.max_velocity + eps
        ):
            reasons.append(
                f"{name}_VELOCITY_LIMIT"
            )

        # Translational acceleration
        if norm(state.acceleration) > (
            limits.max_acceleration + eps
        ):
            reasons.append(
                f"{name}_ACCELERATION_LIMIT"
            )

        # Yaw rate
        if abs(state.yaw_rate_rad_s) > (
            math.radians(
                limits.max_yaw_rate_deg
            ) + eps
        ):
            reasons.append(
                f"{name}_YAW_RATE_LIMIT"
            )

        # Yaw acceleration
        if abs(
            state.yaw_acceleration_rad_s2
        ) > (
            math.radians(
                limits.max_yaw_acceleration_deg
            ) + eps
        ):
            reasons.append(
                f"{name}_YAW_ACCELERATION_LIMIT"
            )

    distance = motion.horizontal_distance_m

    if not math.isfinite(distance):

        reasons.append(
            "NONFINITE_HORIZONTAL_DISTANCE"
        )

    elif distance + eps < (
        limits.min_horizontal_distance_m
    ):

        reasons.append(
            "UNSAFE_HORIZONTAL_SEPARATION"
        )

    return MotionCheckResult(
        accepted=not reasons,
        reasons=tuple(reasons),
    )
