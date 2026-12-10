"""Read-only leader motion estimation in WORLD_FLU."""

import math
import time

from state.vehicle_state import Vector3
from state.yaw_state import read_yaw_feedback
from formation.combined_motion import MotionState


def world_yaw_rate(euler, angular_velocity):

    roll = euler.roll
    pitch = euler.pitch

    q = angular_velocity.y
    r = angular_velocity.z

    if not all(math.isfinite(v) for v in (
        roll, pitch, q, r
    )):
        raise ValueError("NONFINITE_ANGULAR_STATE")

    denominator = math.cos(pitch)

    if abs(denominator) < 0.2:
        raise RuntimeError("YAW_RATE_SINGULARITY")

    local_rate = (
        q * math.sin(roll)
        + r * math.cos(roll)
    ) / denominator

    return -local_rate


class FilteredDerivative:

    def __init__(
        self,
        cutoff_hz=3.0,
        max_gap_ms=100.0,
        warmup_s=0.30,
    ):

        if not all(
            math.isfinite(v) and v > 0
            for v in (
                cutoff_hz,
                max_gap_ms,
                warmup_s,
            )
        ):
            raise ValueError("INVALID_FILTER_CONFIG")

        self.cutoff_hz = cutoff_hz
        self.max_gap_ms = max_gap_ms
        self.warmup_s = warmup_s

        self.reset()

    def reset(self):

        self.last_value = None
        self.last_source_ms = None
        self.last_receive_ns = None

        self.filtered = None
        self.valid_duration_s = 0.0

    @property
    def ready(self):

        return (
            self.filtered is not None
            and self.valid_duration_s >= self.warmup_s
        )

    def update(self, values, timestamp):

        values = tuple(float(v) for v in values)

        if not all(math.isfinite(v) for v in values):
            raise ValueError("NONFINITE_DERIVATIVE_INPUT")

        source_ms = timestamp.time_boot_ms
        receive_ns = timestamp.receive_time_ns

        if source_ms is None or receive_ns is None:
            raise RuntimeError("SOURCE_TIMESTAMP_UNAVAILABLE")

        source_ms = int(source_ms)

        if not 0 <= source_ms <= 0xFFFFFFFF:
            raise RuntimeError("INVALID_SOURCE_TIMESTAMP")

        if self.last_value is None:

            self.last_value = values
            self.last_source_ms = source_ms
            self.last_receive_ns = receive_ns

            return None

        # uint32 boot-time rollover supported.
        delta_ms = (
            source_ms - self.last_source_ms
        ) & 0xFFFFFFFF

        receive_gap_ms = (
            receive_ns - self.last_receive_ns
        ) / 1e6

        if receive_gap_ms < 0:
            raise RuntimeError("RECEIVE_CLOCK_BACKWARD")

        if receive_gap_ms > self.max_gap_ms:
            raise RuntimeError("DERIVATIVE_RECEIVE_GAP")

        # Repeated polling of the same source sample
        # must not advance the derivative filter.
        if delta_ms == 0:
            return self.filtered if self.ready else None

        if delta_ms > self.max_gap_ms:
            raise RuntimeError("DERIVATIVE_SOURCE_GAP")

        dt = delta_ms / 1000.0

        raw = tuple(
            (current - previous) / dt
            for current, previous in zip(
                values,
                self.last_value,
            )
        )

        beta = -math.expm1(
            -2.0 * math.pi * self.cutoff_hz * dt
        )

        if self.filtered is None:

            self.filtered = raw

        else:

            self.filtered = tuple(
                previous + beta * (current - previous)
                for previous, current in zip(
                    self.filtered,
                    raw,
                )
            )

        self.last_value = values
        self.last_source_ms = source_ms
        self.last_receive_ns = receive_ns

        self.valid_duration_s += dt

        if not all(
            math.isfinite(v) for v in self.filtered
        ):
            raise RuntimeError("NONFINITE_DERIVATIVE_OUTPUT")

        return self.filtered if self.ready else None


class LeaderMotionEstimator:

    def __init__(
        self,
        *,
        preview_height=0.60,
        timeout_ms=3000.0,
        max_skew_ms=60.0,
        cutoff_hz=3.0,
        warmup_s=0.30,
    ):

        if not all(
            math.isfinite(v) and v > 0
            for v in (
                preview_height,
                timeout_ms,
                max_skew_ms,
            )
        ):
            raise ValueError("INVALID_ESTIMATOR_CONFIG")

        self.preview_height = preview_height
        self.timeout_ms = timeout_ms
        self.max_skew_ms = max_skew_ms

        self.linear = FilteredDerivative(
            cutoff_hz=cutoff_hz,
            max_gap_ms=timeout_ms,
            warmup_s=warmup_s,
        )

        self.angular = FilteredDerivative(
            cutoff_hz=cutoff_hz,
            max_gap_ms=timeout_ms,
            warmup_s=warmup_s,
        )

        self.reset()

    def reset(self):

        self.linear.reset()
        self.angular.reset()

        self.reset_counter = None

    def update(
        self,
        state,
        transform,
        *,
        now_ns=None,
    ):

        if now_ns is None:
            now_ns = time.monotonic_ns()

        try:

            return self._update(
                state,
                transform,
                now_ns,
            )

        except (ValueError, RuntimeError):

            # Never carry pre-fault derivatives across
            # a discontinuity or invalid feedback.
            self.reset()
            raise

    def _update(
        self,
        state,
        transform,
        now_ns,
    ):

        world = state.world
        local = state.local
        attitude = state.attitude
        estimator = state.estimator
        reset = state.reset

        if not (
            world.transform_valid
            and world.frame == "WORLD_FLU"
        ):
            raise RuntimeError("WORLD_TRANSFORM_INVALID")

        if not estimator.timestamp.is_fresh(
            3000.0, now_ns
        ):
            raise RuntimeError("ESTIMATOR_STALE")

        if not (
            estimator.position_valid()
            and estimator.velocity_valid()
        ):
            raise RuntimeError("KINEMATIC_STATE_INVALID")

        if not reset.timestamp.is_fresh(
            3000.0, now_ns
        ):
            raise RuntimeError("RESET_COUNTER_STALE")

        counter = reset.odometry_reset_counter

        if counter is None:
            raise RuntimeError("RESET_COUNTER_UNAVAILABLE")

        if self.reset_counter is None:

            self.reset_counter = counter

        elif counter != self.reset_counter:

            raise RuntimeError("EKF_RESET_DETECTED")

        if not world.timestamp.is_fresh(
            self.timeout_ms, now_ns
        ):
            raise RuntimeError("WORLD_POSITION_STALE")

        if not local.timestamp.is_fresh(
            self.timeout_ms, now_ns
        ):
            raise RuntimeError("LOCAL_POSITION_STALE")

        if (
            world.timestamp.receive_time_ns
            != local.timestamp.receive_time_ns
        ):
            raise RuntimeError("WORLD_LOCAL_SAMPLE_MISMATCH")

        if (
            world.position is None
            or world.velocity is None
            or not world.position.is_finite()
            or not world.velocity.is_finite()
        ):
            raise RuntimeError("WORLD_KINEMATICS_INVALID")

        yaw = read_yaw_feedback(
            state,
            transform,
            now_ns=now_ns,
            timeout_ms=self.timeout_ms,
        )

        angular_timestamp = (
            attitude.angular_velocity_timestamp
        )

        if not angular_timestamp.is_fresh(
            self.timeout_ms, now_ns
        ):
            raise RuntimeError("ANGULAR_VELOCITY_STALE")

        if attitude.angular_velocity is None:
            raise RuntimeError("ANGULAR_VELOCITY_UNAVAILABLE")

        if not attitude.angular_velocity.is_finite():
            raise RuntimeError("ANGULAR_VELOCITY_INVALID")

        euler_timestamp = attitude.euler_timestamp

        if (
            angular_timestamp.receive_time_ns
            != euler_timestamp.receive_time_ns
            or angular_timestamp.time_boot_ms
            != euler_timestamp.time_boot_ms
        ):
            raise RuntimeError("ATTITUDE_SAMPLE_MISMATCH")

        receive_skew_ms = abs(
            local.timestamp.receive_time_ns
            - angular_timestamp.receive_time_ns
        ) / 1e6

        if receive_skew_ms > self.max_skew_ms:
            raise RuntimeError("MOTION_RECEIVE_SKEW")

        local_source = local.timestamp.time_boot_ms
        attitude_source = angular_timestamp.time_boot_ms

        if local_source is None or attitude_source is None:
            raise RuntimeError("SOURCE_TIMESTAMP_UNAVAILABLE")

        source_skew_ms = (
            int(local_source)
            - int(attitude_source)
            + 2**31
        ) % 2**32 - 2**31

        if abs(source_skew_ms) > self.max_skew_ms:
            raise RuntimeError("MOTION_SOURCE_SKEW")

        omega = world_yaw_rate(
            attitude.euler,
            attitude.angular_velocity,
        )

        # Virtual-height preview:
        # z is constant, so vz and az must remain zero.
        position = Vector3(
            world.position.x,
            world.position.y,
            self.preview_height,
        )

        velocity = Vector3(
            world.velocity.x,
            world.velocity.y,
            0.0,
        )

        acceleration = self.linear.update(
            velocity.as_tuple(),
            local.timestamp,
        )

        yaw_acceleration = self.angular.update(
            (omega,),
            angular_timestamp,
        )

        if (
            acceleration is None
            or yaw_acceleration is None
        ):
            return None

        return MotionState(
            position=position,
            velocity=velocity,
            acceleration=Vector3(*acceleration),
            yaw_rad=yaw.world_yaw_rad,
            yaw_rate_rad_s=omega,
            yaw_acceleration_rad_s2=yaw_acceleration[0],
        )
