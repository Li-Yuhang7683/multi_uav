"""Ground-only formation preview with actual separation monitoring."""

import scripts.run_formation_combined as combined

from formation.separation_monitor import (
    SeparationSample,
    check_separation,
)


class SafeCombinedPreview(combined.CombinedPreview):

    def __init__(self, guard, test_clearance):

        super().__init__(
            guard,
            test_clearance,
        )

        self.actual_min_distance = test_clearance
        self.prediction_horizon = 1.5

        self.last_separation = None
        self.last_separation_report_ns = None
        self.last_separation_status = None

        print("\n[SEPARATION] Actual separation monitoring enabled")
        print("[SEPARATION] Minimum distance:",
              self.actual_min_distance, "m")
        print("[SEPARATION] Prediction horizon:",
              self.prediction_horizon, "s")
        print("[SEPARATION] Disarmed ground-only preview\n")


    def read_actual_sample(self, name, now_ns):

        manager = combined.world_manager

        if manager is None:
            raise RuntimeError("WORLD_MANAGER_UNAVAILABLE")

        if not manager.is_active(name):
            raise RuntimeError(
                name + ":TRANSFORM_INVALID"
            )

        state = manager.get_state(name)

        world = state.world

        if not state.flight.heartbeat_timestamp.is_fresh(
            3000.0, now_ns
        ):
            raise RuntimeError(
                name + ":HEARTBEAT_STALE"
            )

        if state.flight.armed is not False:
            raise RuntimeError(
                name + ":DISARMED_STATE_REQUIRED"
            )

        if not (
            world.transform_valid
            and world.frame == "WORLD_FLU"
        ):
            raise RuntimeError(
                name + ":WORLD_TRANSFORM_INVALID"
            )

        if not world.timestamp.is_fresh(
            3000.0, now_ns
        ):
            raise RuntimeError(
                name + ":WORLD_POSITION_STALE"
            )

        if not state.estimator.timestamp.is_fresh(
            3000.0, now_ns
        ):
            raise RuntimeError(
                name + ":ESTIMATOR_STALE"
            )

        if not (
            state.estimator.position_valid()
            and state.estimator.velocity_valid()
        ):
            raise RuntimeError(
                name + ":ESTIMATOR_INVALID"
            )

        if not state.reset.timestamp.is_fresh(
            3000.0, now_ns
        ):
            raise RuntimeError(
                name + ":RESET_COUNTER_STALE"
            )

        if state.reset.odometry_reset_counter is None:
            raise RuntimeError(
                name + ":RESET_COUNTER_UNAVAILABLE"
            )

        if (
            world.position is None
            or world.velocity is None
            or not world.position.is_finite()
            or not world.velocity.is_finite()
        ):
            raise RuntimeError(
                name + ":KINEMATICS_INVALID"
            )

        if (
            world.timestamp.receive_time_ns
            != state.local.timestamp.receive_time_ns
        ):
            raise RuntimeError(
                name + ":WORLD_LOCAL_SAMPLE_MISMATCH"
            )

        return SeparationSample(
            position=world.position,
            velocity=world.velocity,
            receive_time_ns=(
                world.timestamp.receive_time_ns
            ),
        )


    def report_separation(self, result, now_ns):

        status = (
            "PASS"
            if result.accepted
            else "|".join(result.reasons)
        )

        status_changed = (
            status != self.last_separation_status
        )

        if (
            not status_changed
            and self.last_separation_report_ns is not None
            and now_ns - self.last_separation_report_ns
            < 2_000_000_000
        ):
            return

        self.last_separation_status = status
        self.last_separation_report_ns = now_ns

        print("\n========== ACTUAL SEPARATION ==========")

        print(
            f"Phase={self.phase} | "
            f"Progress={self.progress:.1f}%"
        )

        print(
            "Actual horizontal distance: "
            f"{result.horizontal_distance_m:.4f} m"
        )

        print(
            "Actual 3D distance: "
            f"{result.distance_3d_m:.4f} m"
        )

        print(
            "Aligned horizontal distance: "
            f"{result.aligned_horizontal_distance_m:.4f} m"
        )

        print(
            "Closing speed: "
            f"{result.closing_speed_m_s:+.5f} m/s"
        )

        print(
            "Predicted minimum distance: "
            f"{result.predicted_min_distance_m:.4f} m"
        )

        print(
            "Time to closest approach: "
            f"{result.time_to_closest_s:.3f} s"
        )

        print(
            "Receive time skew: "
            f"{result.receive_skew_ms:.3f} ms"
        )

        print(
            "Actual separation check:",
            status,
        )

        print("=======================================", flush=True)



    def _log_separation_fault(self, now_ns, reason):

        import time

        manager = combined.world_manager

        if manager is None:
            return

        last = getattr(
            self, "_last_fault_log", None
        )

        if (
            last is not None
            and last[0] == reason
            and now_ns - last[1] < 1_000_000_000
        ):
            return

        self._last_fault_log = (reason, now_ns)

        def age_text(timestamp):

            age = timestamp.age_ms(now_ns)

            if age is None:
                return "UNKNOWN"

            return f"{age:.3f} ms"

        print("\n========== SEPARATION FAULT ==========")

        print("Reason:", reason)
        print("Phase:", self.phase)
        print(f"Progress: {self.progress:.2f}%")
        print(f"Unix time: {time.time():.6f}")
        print("Monotonic time ns:", now_ns)

        arrivals = {}

        for name in ("body_4", "body_5"):

            state = manager.get_state(name)

            world = state.world

            arrivals[name] = (
                world.timestamp.receive_time_ns
            )

            print(f"\n--- {name} ---")

            print(
                "WORLD position age:",
                age_text(world.timestamp),
            )

            print(
                "LOCAL position age:",
                age_text(state.local.timestamp),
            )

            print(
                "ATTITUDE age:",
                age_text(
                    state.attitude.euler_timestamp
                ),
            )

            print(
                "ODOMETRY age:",
                age_text(state.reset.timestamp),
            )

            print(
                "ESTIMATOR_STATUS age:",
                age_text(state.estimator.timestamp),
            )

            print(
                "HEARTBEAT age:",
                age_text(
                    state.flight.heartbeat_timestamp
                ),
            )

            print(
                "Position receive ns:",
                world.timestamp.receive_time_ns,
            )

            print(
                "Position source boot ms:",
                state.local.timestamp.time_boot_ms,
            )

            print(
                "Reset counter:",
                state.reset.odometry_reset_counter,
            )

            print(
                "Transform valid:",
                world.transform_valid,
            )

            print(
                "Transform active:",
                manager.is_active(name),
            )

            print("Position:", world.position)
            print("Velocity:", world.velocity)

        t4 = arrivals.get("body_4")
        t5 = arrivals.get("body_5")

        if t4 is not None and t5 is not None:

            skew_ms = (t4 - t5) / 1e6

            print("\n--- Diagnosis ---")

            print(
                f"Receive skew: "
                f"{abs(skew_ms):.3f} ms"
            )

            print(
                "Allowed skew: 60.000 ms"
            )

            if skew_ms < 0:

                print("OLDER FEEDBACK: body_4")

                print(
                    f"body_4 older by "
                    f"{abs(skew_ms):.3f} ms"
                )

            elif skew_ms > 0:

                print("OLDER FEEDBACK: body_5")

                print(
                    f"body_5 older by "
                    f"{abs(skew_ms):.3f} ms"
                )

            else:

                print(
                    "Both receive timestamps equal"
                )

        else:

            print("Position timestamp unavailable")

        print("======================================",
              flush=True)


    def validate_actual_separation(self, now_ns):

        try:

            return self._validate_actual_separation(
                now_ns
            )

        except (RuntimeError, ValueError) as exc:

            try:

                self._log_separation_fault(
                    now_ns,
                    str(exc),
                )

            except Exception as diagnostic_error:

                print(
                    "[DIAGNOSTIC ERROR]",
                    diagnostic_error,
                    flush=True,
                )

            raise


    def _validate_actual_separation(self, now_ns):


        leader = self.read_actual_sample(
            "body_4",
            now_ns,
        )

        follower = self.read_actual_sample(
            "body_5",
            now_ns,
        )

        result = check_separation(
            leader,
            follower,
            now_ns=now_ns,
            min_distance_m=self.actual_min_distance,
            prediction_horizon_s=self.prediction_horizon,
            timeout_ms=3000.0,
            max_skew_ms=60.0,
        )

        self.last_separation = result

        self.report_separation(
            result,
            now_ns,
        )

        if not result.accepted:

            raise RuntimeError(
                "|".join(result.reasons)
            )

        return result


    def update(
        self,
        leader,
        yaw,
        actual_offset,
        now_ns,
    ):

        if self.phase == "INVALIDATED":
            return

        try:

            self.validate_actual_separation(
                now_ns
            )

        except (RuntimeError, ValueError) as exc:

            self.last_separation = None

            self.reject_motion(
                "ACTUAL_SEPARATION:" + str(exc)
            )

            return

        # Actual separation is acceptable.
        # Continue the original combined checks.
        super().update(
            leader,
            yaw,
            actual_offset,
            now_ns,
        )


    def request(
        self,
        goal,
        leader,
        yaw,
        now_ns,
    ):

        if self.phase in (
            "INVALIDATED",
            "RUNNING",
        ):

            return super().request(
                goal,
                leader,
                yaw,
                now_ns,
            )

        # Revalidate actual separation immediately
        # before accepting a new trajectory.
        try:

            self.validate_actual_separation(
                now_ns
            )

        except (RuntimeError, ValueError) as exc:

            self.last_separation = None

            self.reject_motion(
                "ACTUAL_SEPARATION:" + str(exc)
            )

            raise ValueError(
                "SEPARATION_NOT_READY:" + str(exc)
            ) from exc

        return super().request(
            goal,
            leader,
            yaw,
            now_ns,
        )


def main():

    original_class = combined.CombinedPreview

    combined.CombinedPreview = SafeCombinedPreview

    try:

        combined.main()

    finally:

        combined.CombinedPreview = original_class

        print("\n[STOP] Safe formation preview exited")


if __name__ == "__main__":

    main()
