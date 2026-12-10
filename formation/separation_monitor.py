"""Read-only actual separation and closest-approach monitoring."""

import math

from dataclasses import dataclass

from state.vehicle_state import Vector3


@dataclass(frozen=True)
class SeparationSample:

    position: Vector3
    velocity: Vector3
    receive_time_ns: int


@dataclass(frozen=True)
class SeparationResult:

    accepted: bool
    reasons: tuple

    horizontal_distance_m: float
    distance_3d_m: float

    aligned_horizontal_distance_m: float

    closing_speed_m_s: float

    predicted_min_distance_m: float
    time_to_closest_s: float

    receive_skew_ms: float


def check_separation(
    leader,
    follower,
    *,
    now_ns,
    min_distance_m,
    prediction_horizon_s=1.5,
    timeout_ms=3000.0,
    max_skew_ms=500.0,
):

    if not all(
        math.isfinite(v) and v > 0
        for v in (
            min_distance_m,
            prediction_horizon_s,
            timeout_ms,
            max_skew_ms,
        )
    ):
        raise ValueError("INVALID_SEPARATION_CONFIG")

    ages = []

    for name, sample in (
        ("LEADER", leader),
        ("FOLLOWER", follower),
    ):

        if not (
            sample.position.is_finite()
            and sample.velocity.is_finite()
        ):
            raise RuntimeError(
                name + "_KINEMATICS_INVALID"
            )

        age_ms = (
            now_ns - sample.receive_time_ns
        ) / 1e6

        if age_ms < 0:
            raise RuntimeError(
                name + "_CLOCK_BACKWARD"
            )

        if age_ms > timeout_ms:
            raise RuntimeError(
                name + "_POSITION_STALE"
            )

        ages.append(age_ms / 1000.0)

    receive_skew_ms = abs(
        leader.receive_time_ns
        - follower.receive_time_ns
    ) / 1e6

    if receive_skew_ms > max_skew_ms:
        print(
            f"[SKEW DIAG] "
            f"skew={receive_skew_ms:.3f}ms | "
            f"limit={max_skew_ms:.3f}ms | "
            f"leader_age={ages[0] * 1000:.3f}ms | "
            f"follower_age={ages[1] * 1000:.3f}ms | "
            f"older={'leader' if leader.receive_time_ns < follower.receive_time_ns else 'follower'}",
            flush=True,
        )
        raise RuntimeError("SEPARATION_TIME_SKEW")

    # Raw measured relative position.
    dx = follower.position.x - leader.position.x
    dy = follower.position.y - leader.position.y
    dz = follower.position.z - leader.position.z

    horizontal_distance = math.hypot(dx, dy)

    distance_3d = math.hypot(dx, dy, dz)

    # Approximate time alignment using constant velocity
    # and host receive timestamps.
    leader_age, follower_age = ages

    rx = (
        dx
        + follower.velocity.x * follower_age
        - leader.velocity.x * leader_age
    )

    ry = (
        dy
        + follower.velocity.y * follower_age
        - leader.velocity.y * leader_age
    )

    vx = (
        follower.velocity.x
        - leader.velocity.x
    )

    vy = (
        follower.velocity.y
        - leader.velocity.y
    )

    aligned_distance = math.hypot(rx, ry)

    dot = rx*vx + ry*vy

    relative_speed_sq = vx*vx + vy*vy

    # Positive: approaching.
    # Negative: separating.
    closing_speed = (
        -dot / aligned_distance
        if aligned_distance > 1e-9
        else 0.0
    )

    # Closest point of approach under
    # constant relative velocity.
    if relative_speed_sq < 1e-12:

        closest_time = 0.0

    else:

        closest_time = max(
            0.0,
            min(
                prediction_horizon_s,
                -dot / relative_speed_sq,
            ),
        )

    predicted_distance = math.hypot(
        rx + vx*closest_time,
        ry + vy*closest_time,
    )

    reasons = []

    if min(
        horizontal_distance,
        aligned_distance,
    ) < min_distance_m:

        reasons.append(
            "ACTUAL_HORIZONTAL_SEPARATION"
        )

    if predicted_distance < min_distance_m:

        reasons.append(
            "PREDICTED_HORIZONTAL_SEPARATION"
        )

    return SeparationResult(
        accepted=not reasons,
        reasons=tuple(reasons),
        horizontal_distance_m=horizontal_distance,
        distance_3d_m=distance_3d,
        aligned_horizontal_distance_m=aligned_distance,
        closing_speed_m_s=closing_speed,
        predicted_min_distance_m=predicted_distance,
        time_to_closest_s=closest_time,
        receive_skew_ms=receive_skew_ms,
    )
