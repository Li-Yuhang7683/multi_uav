"""Yaw transformation and validated heading feedback."""

import math
import time

from dataclasses import dataclass


def wrap_angle(angle: float) -> float:
    """Normalize angle to [-pi, pi)."""

    if not math.isfinite(angle):
        raise ValueError("Invalid yaw angle")

    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_error(target: float, current: float) -> float:
    """Shortest signed angular displacement."""

    return wrap_angle(target - current)


def world_to_local_yaw(transform, yaw_world: float) -> float:

    return wrap_angle(
        transform.local_x_yaw_rad - yaw_world
    )


def local_to_world_yaw(transform, yaw_local: float) -> float:

    return wrap_angle(
        transform.local_x_yaw_rad - yaw_local
    )


@dataclass(frozen=True)
class YawFeedback:

    local_yaw_rad: float
    world_yaw_rad: float
    receive_time_ns: int
    age_ms: float

    @property
    def local_yaw_deg(self):
        return math.degrees(self.local_yaw_rad)

    @property
    def world_yaw_deg(self):
        return math.degrees(self.world_yaw_rad)


def read_yaw_feedback(
    state,
    transform,
    *,
    now_ns=None,
    timeout_ms=3000.0,
) -> YawFeedback:

    if now_ns is None:
        now_ns = time.monotonic_ns()

    if not (
        math.isfinite(timeout_ms)
        and timeout_ms > 0
    ):
        raise ValueError("Invalid yaw timeout")

    if not (
        state.world.transform_valid
        and state.world.frame == "WORLD_FLU"
    ):
        raise RuntimeError("YAW_TRANSFORM_INVALID")

    if state.estimator.attitude_valid is not True:
        raise RuntimeError("ATTITUDE_INVALID")

    if state.estimator.heading_valid is False:
        raise RuntimeError("HEADING_INVALID")

    attitude = state.attitude

    if attitude.euler is None:
        raise RuntimeError("YAW_UNAVAILABLE")

    timestamp = attitude.euler_timestamp

    if not timestamp.is_fresh(timeout_ms, now_ns):
        raise RuntimeError("YAW_STALE")

    yaw_local = wrap_angle(attitude.euler.yaw)

    yaw_world = local_to_world_yaw(
        transform,
        yaw_local,
    )

    return YawFeedback(
        local_yaw_rad=yaw_local,
        world_yaw_rad=yaw_world,
        receive_time_ns=timestamp.receive_time_ns,
        age_ms=timestamp.age_ms(now_ns),
    )
