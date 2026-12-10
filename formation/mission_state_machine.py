"""Offline cooperative formation mission state machine."""

import math
from dataclasses import dataclass

from formation.combined_motion import (
    MotionLimits,
    check_motion,
)

from formation.phase_stop import (
    build_checked_stop,
    sample_stop,
)

from formation.replan import (
    build_replan,
    validate_stopped,
)


@dataclass(frozen=True)
class PreparedStop:

    base_plan: object
    stop_plan: object


def prepare_scheduled_stop(
    base_plan,
    start_phase_s,
    guard,
    limits,
):

    # Pure planning operation.
    # Can be executed outside the control loop.
    stop_plan = build_checked_stop(
        base_plan,
        start_phase_s,
        guard,
        limits,
    )

    return PreparedStop(
        base_plan=base_plan,
        stop_plan=stop_plan,
    )


class FormationMission:

    def __init__(
        self,
        guard,
        limits=MotionLimits(),
    ):

        self.guard = guard
        self.limits = limits

        self.phase = "IDLE"
        self.reason = ""

        self.plan = None
        self.stop_plan = None

        self.reference = None

        self.started_s = None
        self.stop_started_s = None
        self.last_time_s = None

        self.elapsed_s = 0.0


    def abort(self, reason):

        if self.phase != "ABORTED":

            self.phase = "ABORTED"
            self.reason = str(reason)

            # Do not expose an old reference
            # as a valid control target.
            self.reference = None


    def check_runtime(self, now_s, safety_ok):

        if self.phase == "ABORTED":
            return False

        if safety_ok is not True:

            self.abort("SAFETY_CHECK_FAILED")
            return False

        if not math.isfinite(now_s):

            self.abort("INVALID_CLOCK")
            return False

        if (
            self.last_time_s is not None
            and now_s < self.last_time_s
        ):

            self.abort("CLOCK_BACKWARD")
            return False

        self.last_time_s = now_s

        return True


    def check_reference(self, motion):

        result = check_motion(
            motion,
            self.guard,
            self.limits,
        )

        if not result.accepted:

            raise RuntimeError(
                "REFERENCE_REJECTED:"
                + "|".join(result.reasons)
            )

        return motion


    def initialize_hold(self, stopped_motion):

        if self.phase != "IDLE":
            raise ValueError("MISSION_NOT_IDLE")

        validate_stopped(stopped_motion)

        reference = self.check_reference(
            stopped_motion
        )

        self.reference = reference
        self.phase = "STOPPED"
        self.reason = ""

        return self.reference


    def prepare(
        self,
        stopped_motion,
        leader_goal_position,
        leader_goal_yaw_rad,
        formation_goal,
    ):

        if self.phase != "IDLE":
            raise ValueError("MISSION_NOT_IDLE")

        return self._build_plan(
            stopped_motion,
            leader_goal_position,
            leader_goal_yaw_rad,
            formation_goal,
        )


    def _build_plan(
        self,
        stopped_motion,
        leader_goal_position,
        leader_goal_yaw_rad,
        formation_goal,
    ):

        previous_phase = self.phase

        self.phase = "REPLANNING"

        try:

            validate_stopped(stopped_motion)

            self.check_reference(
                stopped_motion
            )

            candidate = build_replan(
                stopped_motion,
                leader_goal_position,
                leader_goal_yaw_rad,
                formation_goal,
                self.guard,
                self.limits,
            )

            initial = self.check_reference(
                candidate.sample(0.0)
            )

            final = self.check_reference(
                candidate.sample(
                    candidate.duration
                )
            )

            validate_stopped(initial)
            validate_stopped(final)

        except (ValueError, RuntimeError) as exc:

            # Planning rejection does not start
            # or resume a mission.
            self.phase = previous_phase
            self.reason = str(exc)

            raise

        self.plan = candidate
        self.stop_plan = None

        self.reference = initial

        self.started_s = None
        self.stop_started_s = None

        self.elapsed_s = 0.0

        self.phase = "READY"
        self.reason = ""

        return candidate


    def start(
        self,
        now_s,
        *,
        approved,
        safety_ok,
    ):

        if self.phase != "READY":
            raise ValueError("MISSION_NOT_READY")

        if approved is not True:
            raise ValueError("EXECUTION_NOT_APPROVED")

        if not self.check_runtime(
            now_s, safety_ok
        ):
            return False

        try:

            self.check_reference(
                self.reference
            )

            validate_stopped(
                self.reference
            )

        except (ValueError, RuntimeError) as exc:

            self.abort(str(exc))
            return False

        self.started_s = now_s
        self.elapsed_s = 0.0

        self.phase = "RUNNING"
        self.reason = ""

        return True


    def tick(
        self,
        now_s,
        *,
        safety_ok,
    ):

        if not self.check_runtime(
            now_s, safety_ok
        ):
            return None

        if self.phase == "IDLE":
            return None

        try:

            if self.phase == "RUNNING":

                self.elapsed_s = min(
                    now_s - self.started_s,
                    self.plan.duration,
                )

                motion = self.plan.sample(
                    self.elapsed_s
                )

                self.reference = (
                    self.check_reference(motion)
                )

                if (
                    self.elapsed_s
                    >= self.plan.duration
                ):

                    validate_stopped(
                        self.reference
                    )

                    self.phase = "COMPLETED"

            elif self.phase == "STOPPING":

                stop_elapsed = (
                    now_s - self.stop_started_s
                )

                motion = sample_stop(
                    self.plan,
                    self.stop_plan,
                    stop_elapsed,
                )

                self.reference = (
                    self.check_reference(motion)
                )

                if (
                    stop_elapsed
                    >= self.stop_plan.stop_duration_s
                ):

                    validate_stopped(
                        self.reference
                    )

                    self.phase = "STOPPED"

            elif self.phase in (
                "READY",
                "STOPPED",
                "COMPLETED",
            ):

                self.check_reference(
                    self.reference
                )

                validate_stopped(
                    self.reference
                )

            else:

                raise RuntimeError(
                    "INVALID_MISSION_PHASE"
                )

        except (ValueError, RuntimeError) as exc:

            self.abort(str(exc))
            return None

        return self.reference


    def commit_prepared_stop(
        self,
        prepared,
        now_s,
        *,
        safety_ok,
    ):

        if self.phase != "RUNNING":
            raise ValueError("MISSION_NOT_RUNNING")

        if not self.check_runtime(
            now_s,
            safety_ok,
        ):
            return False

        if prepared.base_plan is not self.plan:

            self.abort("STOP_PLAN_MISMATCH")
            return False

        stop = prepared.stop_plan

        scheduled_time = (
            self.started_s + stop.start_phase_s
        )

        lateness = now_s - scheduled_time

        # Not yet at the scheduled stop phase.
        if lateness < 0.0:
            return False

        # Never rewind the mission to a stale phase.
        if lateness > 0.05:

            self.abort("STOP_COMMIT_DEADLINE_MISSED")
            return False

        if now_s - self.started_s >= self.plan.duration:

            self.abort("STOP_PLAN_EXPIRED")
            return False

        try:

            motion = sample_stop(
                self.plan,
                stop,
                lateness,
            )

            self.check_reference(motion)

        except (ValueError, RuntimeError) as exc:

            self.abort(
                "STOP_COMMIT_REJECTED:" + str(exc)
            )

            return False

        self.stop_plan = stop

        # Preserve the scheduled time origin.
        self.stop_started_s = scheduled_time

        self.elapsed_s = stop.start_phase_s
        self.reference = motion

        self.phase = "STOPPING"
        self.reason = ""

        return True


    def request_stop(
        self,
        now_s,
        *,
        safety_ok,
    ):

        if self.phase != "RUNNING":
            raise ValueError("MISSION_NOT_RUNNING")

        # Evaluate the reference at the actual
        # stop-request time.
        current = self.tick(
            now_s,
            safety_ok=safety_ok,
        )

        if (
            current is None
            or self.phase != "RUNNING"
        ):
            return False

        try:

            candidate = build_checked_stop(
                self.plan,
                self.elapsed_s,
                self.guard,
                self.limits,
            )

            initial = sample_stop(
                self.plan,
                candidate,
                0.0,
            )

            self.check_reference(initial)

        except (ValueError, RuntimeError) as exc:

            self.abort(
                "STOP_REJECTED:" + str(exc)
            )

            return False

        self.stop_plan = candidate
        self.stop_started_s = now_s

        self.reference = initial

        self.phase = "STOPPING"

        return True


    def replan(
        self,
        leader_goal_position,
        leader_goal_yaw_rad,
        formation_goal,
    ):

        if self.phase not in (
            "STOPPED",
            "COMPLETED",
        ):

            raise ValueError(
                "MISSION_NOT_STOPPED"
            )

        return self._build_plan(
            self.reference,
            leader_goal_position,
            leader_goal_yaw_rad,
            formation_goal,
        )
