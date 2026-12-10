"""Actual dual-vehicle stopped-state readiness gate."""

import math


class StoppedReadiness:

    def __init__(self):

        self.max_speed = 0.05
        self.max_position_error = 0.05

        self.max_yaw_error = math.radians(5.0)
        self.max_angular_speed = math.radians(5.0)

        self.required_duration_s = 2.0
        self.feedback_timeout_ms = 100.0
        self.max_skew_ms = 500.0

        self.reset()

    def reset(self):

        self.stable_since_ns = None
        self.last_update_ns = None
        self.stable_time_s = 0.0
        self.ready = False
        self.reason = "NOT_EVALUATED"

    def reject(self, reason):

        self.reset()
        self.reason = reason

        return False

    def update(
        self,
        data,
        targets,
        separation,
        now_ns,
    ):

        if (
            len(targets) != 2
            or set(data) != set(targets)
        ):
            return self.reject("INVALID_FLEET")

        if self.last_update_ns is not None:

            gap_ms = (
                now_ns - self.last_update_ns
            ) / 1e6

            if not 0 <= gap_ms <= 100.0:

                return self.reject(
                    "STOP_CHECK_UPDATE_GAP"
                )

        self.last_update_ns = now_ns

        if not separation.accepted:

            return self.reject(
                "SEPARATION_REJECTED"
            )

        if not (
            0 <= separation.receive_skew_ms
            <= self.max_skew_ms
        ):
            return self.reject("POSITION_SKEW")

        for name, values in data.items():

            state, fb, safety, pos, yaw = values

            if not (
                fb.armed is True
                and fb.airborne is True
                and fb.offboard is True
                and fb.main_mode == 6
                and fb.heartbeat_fresh
                and fb.landed_state_fresh
                and safety.ready
                and pos.accepted
                and state.world.transform_valid
            ):
                return self.reject(
                    name + ":INVALID_FLIGHT_STATE"
                )

            if not state.world.timestamp.is_fresh(
                self.feedback_timeout_ms,
                now_ns,
            ):
                return self.reject(
                    name + ":POSITION_STALE"
                )

            p = state.world.position
            v = state.world.velocity

            omega = state.attitude.angular_velocity

            if not (
                p is not None
                and p.is_finite()
                and v is not None
                and v.is_finite()
                and omega is not None
                and omega.is_finite()
            ):
                return self.reject(
                    name + ":INVALID_KINEMATICS"
                )

            if not (
                state.attitude
                .angular_velocity_timestamp
                .is_fresh(
                    self.feedback_timeout_ms,
                    now_ns,
                )
            ):
                return self.reject(
                    name + ":ANGULAR_VELOCITY_STALE"
                )

            wp, lp, target_yaw = targets[name]

            if not (
                wp.is_finite()
                and lp.is_finite()
                and math.isfinite(target_yaw)
                and math.isfinite(yaw.local_yaw_rad)
            ):
                return self.reject(
                    name + ":INVALID_REFERENCE"
                )

            speed = math.hypot(*v.as_tuple())

            angular_speed = math.hypot(
                *omega.as_tuple()
            )

            position_error = math.dist(
                p.as_tuple(),
                wp.as_tuple(),
            )

            delta = (
                target_yaw - yaw.local_yaw_rad
            )

            yaw_error = abs(
                math.atan2(
                    math.sin(delta),
                    math.cos(delta),
                )
            )

            if speed > self.max_speed:

                return self.reject(
                    name + ":SPEED_TOO_HIGH"
                )

            if angular_speed > self.max_angular_speed:

                return self.reject(
                    name + ":ANGULAR_SPEED_TOO_HIGH"
                )

            if position_error > self.max_position_error:

                return self.reject(
                    name + ":POSITION_ERROR_TOO_HIGH"
                )

            if yaw_error > self.max_yaw_error:

                return self.reject(
                    name + ":YAW_ERROR_TOO_HIGH"
                )

        if self.stable_since_ns is None:

            self.stable_since_ns = now_ns

        self.stable_time_s = (
            now_ns - self.stable_since_ns
        ) / 1e9

        self.ready = (
            self.stable_time_s
            >= self.required_duration_s
        )

        self.reason = (
            "READY"
            if self.ready
            else "WAIT_STABLE"
        )

        return self.ready
