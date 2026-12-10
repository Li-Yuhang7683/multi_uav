"""Read-only combined formation motion preview."""

import math
import runpy

from pathlib import Path

from state.vehicle_state import Vector3
from state.world_state_manager import WorldStateManager
from state.yaw_state import wrap_angle

import formation.transition_preview as preview_module

from formation.transition_preview import (
    FormationTransitionPreview,
)

from formation.transition_planner import FormationSample

from formation.leader_motion_estimator import (
    LeaderMotionEstimator,
)

from formation.combined_motion import (
    MotionLimits,
    compose_motion,
    sample_combined_motion,
    check_motion,
    norm,
)


ZERO = Vector3(0.0, 0.0, 0.0)

world_manager = None


class CombinedPreview(FormationTransitionPreview):

    def __init__(self, guard, test_clearance):

        super().__init__(
            guard,
            test_clearance,
        )

        self.motion_estimator = None

        self.limits = MotionLimits(
            max_velocity=0.30,
            max_acceleration=0.30,
            max_yaw_rate_deg=30.0,
            max_yaw_acceleration_deg=60.0,
            min_horizontal_distance_m=test_clearance,
        )

        self.last_report_ns = None
        self.last_status = None
        self.last_motion = None

        print("\n[COMBINED] Runtime motion checks enabled")
        print("[COMBINED] Leader: body_4")
        print("[COMBINED] Limits:", self.limits)
        print("[COMBINED] Ground-only operation\n")


    def read_motion(self, leader, yaw, now_ns):

        if world_manager is None:
            raise RuntimeError("WORLD_MANAGER_UNAVAILABLE")

        name = "body_4"

        if not world_manager.is_active(name):
            raise RuntimeError("LEADER_TRANSFORM_INVALID")

        state = world_manager.get_state(name)
        transform = world_manager.transforms[name]

        if self.motion_estimator is None:

            self.motion_estimator = LeaderMotionEstimator(
                preview_height=leader.z,
                timeout_ms=100.0,
                max_skew_ms=60.0,
                cutoff_hz=3.0,
                warmup_s=0.30,
            )

        motion = self.motion_estimator.update(
            state,
            transform,
            now_ns=now_ns,
        )

        if motion is None:
            return None

        # Verify that geometry and motion estimation
        # use the same leader reference.
        position_error = math.dist(
            motion.position.as_tuple(),
            leader.as_tuple(),
        )

        yaw_difference = abs(
            wrap_angle(motion.yaw_rad - yaw)
        )

        if position_error > 0.001:
            raise RuntimeError(
                "LEADER_POSITION_REFERENCE_MISMATCH"
            )

        if yaw_difference > math.radians(0.1):
            raise RuntimeError(
                "LEADER_YAW_REFERENCE_MISMATCH"
            )

        return motion


    def stationary_relative(self, offset):

        return FormationSample(
            offset=offset,
            velocity=ZERO,
            acceleration=ZERO,
            yaw_rate_rad_s=0.0,
            finished=True,
        )


    def compose_current(self, motion, now_ns):

        if self.phase == "RUNNING":

            elapsed = (
                now_ns - self.started_ns
            ) / 1e9

            if elapsed < 0:
                raise RuntimeError("CLOCK_BACKWARD")

            return sample_combined_motion(
                motion,
                self.planner,
                elapsed,
            )

        # IDLE or COMPLETED:
        # Treat the current relative reference as fixed.
        return compose_motion(
            motion,
            self.stationary_relative(
                self.current
            ),
            0.0,
        )


    def report_status(self, status):

        if status != self.last_status:

            print(
                "\n[COMBINED]",
                status,
                flush=True,
            )

            self.last_status = status


    def reject_motion(self, reason):

        self.last_motion = None

        if self.phase in (
            "RUNNING",
            "COMPLETED",
        ):

            self.invalidate(
                "COMBINED:" + reason
            )

            self.report_status(
                "INVALIDATED:" + reason
            )

        else:

            self.report_status(
                "NOT_READY:" + reason
            )


    def report_motion(
        self,
        motion,
        now_ns,
    ):

        if (
            self.last_report_ns is not None
            and now_ns - self.last_report_ns
            < 2_000_000_000
        ):
            return

        self.last_report_ns = now_ns

        leader = motion.leader
        follower = motion.follower

        print("\n========== COMBINED MOTION ==========")

        print(
            f"Phase={self.phase} | "
            f"Progress={self.progress:.1f}%"
        )

        for name, state in (
            ("Leader", leader),
            ("Follower reference", follower),
        ):

            print(f"\n{name}:")

            print("  Position:", state.position)
            print("  Velocity:", state.velocity)
            print("  Acceleration:", state.acceleration)

            print(
                f"  Speed: "
                f"{norm(state.velocity):.5f} m/s"
            )

            print(
                f"  Acceleration norm: "
                f"{norm(state.acceleration):.5f} m/s^2"
            )

            print(
                f"  Yaw: "
                f"{math.degrees(state.yaw_rad):+.3f} deg"
            )

            print(
                f"  Yaw rate: "
                f"{math.degrees(state.yaw_rate_rad_s):+.4f} deg/s"
            )

            print(
                f"  Yaw acceleration: "
                f"{math.degrees(state.yaw_acceleration_rad_s2):+.4f} deg/s^2"
            )

        print(
            f"\nReference horizontal distance: "
            f"{motion.horizontal_distance_m:.4f} m"
        )

        print("Combined constraints: PASS")
        print("Position transmission: DISABLED")
        print("=====================================", flush=True)


    def update(
        self,
        leader,
        yaw,
        actual_offset,
        now_ns,
    ):

        if self.phase == "INVALIDATED":
            return

        # Preserve original IDLE initialization.
        if self.phase == "IDLE":

            super().update(
                leader,
                yaw,
                actual_offset,
                now_ns,
            )

        try:

            motion = self.read_motion(
                leader,
                yaw,
                now_ns,
            )

            if motion is None:

                self.reject_motion(
                    "MOTION_ESTIMATOR_WARMUP"
                )

                return

            if self.current is None:

                self.reject_motion(
                    "REFERENCE_UNAVAILABLE"
                )

                return

            # Evaluate the next reference before
            # committing it to the preview state.
            combined = self.compose_current(
                motion,
                now_ns,
            )

            result = check_motion(
                combined,
                self.guard,
                self.limits,
            )

            if not result.accepted:

                self.reject_motion(
                    "|".join(result.reasons)
                )

                return

        except (RuntimeError, ValueError) as exc:

            self.reject_motion(str(exc))
            return

        if self.phase != "IDLE":

            super().update(
                leader,
                yaw,
                actual_offset,
                now_ns,
            )

        if self.phase == "INVALIDATED":

            self.last_motion = None

            self.report_status(
                "INVALIDATED:" + self.reason
            )

            return

        self.last_motion = combined

        self.report_status("READY")

        self.report_motion(
            combined,
            now_ns,
        )


    def request(
        self,
        goal,
        leader,
        yaw,
        now_ns,
    ):

        if self.phase == "INVALIDATED":
            raise ValueError(
                "PREVIEW_INVALIDATED: restart required"
            )

        if self.phase == "RUNNING":
            raise ValueError(
                "TRANSITION_ALREADY_RUNNING"
            )

        if self.current is None:
            raise ValueError(
                "INITIAL_OFFSET_UNAVAILABLE"
            )

        # Revalidate current motion at request time.
        try:

            motion = self.read_motion(
                leader,
                yaw,
                now_ns,
            )

            if motion is None:
                raise RuntimeError(
                    "MOTION_ESTIMATOR_WARMUP"
                )

            combined = compose_motion(
                motion,
                self.stationary_relative(
                    self.current
                ),
                0.0,
            )

            result = check_motion(
                combined,
                self.guard,
                self.limits,
            )

            if not result.accepted:

                raise RuntimeError(
                    "|".join(result.reasons)
                )

        except (RuntimeError, ValueError) as exc:

            self.reject_motion(str(exc))

            raise ValueError(
                "COMBINED_NOT_READY:" + str(exc)
            ) from exc

        return super().request(
            goal,
            leader,
            yaw,
            now_ns,
        )


def main():

    global world_manager

    original_update = WorldStateManager.update

    original_preview = (
        preview_module.FormationTransitionPreview
    )

    def capture_world(self, received):

        global world_manager

        world_manager = self

        return original_update(
            self,
            received,
        )

    # Runtime-only integration.
    # No existing source file is modified.
    WorldStateManager.update = capture_world

    preview_module.FormationTransitionPreview = (
        CombinedPreview
    )

    original_script = Path(__file__).with_name(
        "run_formation_transition.py"
    )

    try:

        runpy.run_path(
            str(original_script),
            run_name="__main__",
        )

    finally:

        WorldStateManager.update = original_update

        preview_module.FormationTransitionPreview = (
            original_preview
        )

        world_manager = None

        print("\n[STOP] Combined preview exited")


if __name__ == "__main__":

    main()
