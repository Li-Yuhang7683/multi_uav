"""Read-only runtime formation transition preview."""

import math

from formation.leader_follower import (
    FormationOffset,
    LeaderFollowerController,
)

from formation.transition_planner import (
    FormationTransitionPlanner,
)


class FormationTransitionPreview:

    def __init__(self, guard, test_clearance):

        if not (
            math.isfinite(test_clearance)
            and test_clearance > 0
        ):
            raise ValueError("Invalid test clearance")

        self.guard = guard
        self.test_clearance = test_clearance

        self.geometry = LeaderFollowerController()

        self.current = None
        self.goal = None
        self.planner = None

        self.phase = "IDLE"
        self.reason = ""
        self.direction = None

        self.started_ns = None
        self.elapsed_s = 0.0

    def world_target(self, leader, yaw, offset):

        self.geometry.set_offset(
            offset.x,
            offset.y,
            offset.z,
            math.degrees(offset.yaw_rad),
        )

        return self.geometry.compute_target(
            leader, yaw
        )

    def check_offset(self, leader, yaw, offset):

        target = self.world_target(
            leader, yaw, offset
        )

        return self.guard.check_target(
            target.position
        )

    def invalidate(self, reason):

        if self.phase in ("RUNNING", "COMPLETED"):
            self.phase = "INVALIDATED"
            self.reason = reason

    def update(
        self,
        leader,
        yaw,
        actual_offset,
        now_ns,
    ):

        if self.phase == "IDLE":

            # Before the first command, use real relative pose.
            self.current = actual_offset
            return

        if self.phase == "INVALIDATED":
            return

        leader_check = self.guard.check_target(leader)

        if not leader_check.accepted:
            self.invalidate("LEADER_OUT_OF_BOUNDS")
            return

        if self.phase == "RUNNING":

            elapsed = (
                now_ns - self.started_ns
            ) / 1e9

            if elapsed < 0:
                self.invalidate("CLOCK_BACKWARD")
                return

            sample = self.planner.sample(elapsed)

            candidate = sample.offset

        else:

            candidate = self.current

        check = self.check_offset(
            leader, yaw, candidate
        )

        if not check.accepted:

            self.invalidate(
                "REFERENCE_OUT_OF_BOUNDS:"
                + "|".join(check.reasons)
            )

            return

        self.current = candidate

        if self.phase == "RUNNING":

            self.elapsed_s = min(
                elapsed, self.planner.duration
            )

            if sample.finished:
                self.phase = "COMPLETED"

    def request(self, goal, leader, yaw, now_ns):

        if self.phase == "RUNNING":
            raise ValueError("TRANSITION_ALREADY_RUNNING")

        if self.phase == "INVALIDATED":
            raise ValueError(
                "PREVIEW_INVALIDATED: restart required"
            )

        if self.current is None:
            raise ValueError("INITIAL_OFFSET_UNAVAILABLE")

        if not self.guard.check_target(leader).accepted:
            raise ValueError("LEADER_OUT_OF_BOUNDS")

        goal_check = self.check_offset(
            leader, yaw, goal
        )

        if not goal_check.accepted:

            raise ValueError(
                "GOAL_OUT_OF_BOUNDS:"
                + "|".join(goal_check.reasons)
            )

        candidates = []
        rejected = []

        for direction in ("cw", "ccw"):

            try:

                planner = FormationTransitionPlanner(
                    self.current,
                    goal,
                    min_horizontal_distance_m=(
                        self.test_clearance
                    ),
                    direction=direction,
                )

                if planner.duration > 120.0:
                    raise ValueError("PREVIEW_TOO_LONG")

                count = math.ceil(
                    planner.duration / 0.05
                )

                for i in range(count + 1):

                    sample = planner.sample(
                        min(
                            i * 0.05,
                            planner.duration,
                        )
                    )

                    check = self.check_offset(
                        leader,
                        yaw,
                        sample.offset,
                    )

                    if not check.accepted:

                        raise ValueError(
                            "PATH_OUT_OF_BOUNDS:"
                            + "|".join(check.reasons)
                        )

                candidates.append(
                    (planner.duration, direction, planner)
                )

            except ValueError as exc:

                rejected.append(
                    f"{direction}:{exc}"
                )

        if not candidates:

            raise ValueError(
                "NO_VALID_PATH: "
                + "; ".join(rejected)
            )

        _, direction, planner = min(
            candidates,
            key=lambda item: item[0],
        )

        self.goal = goal
        self.planner = planner
        self.direction = direction

        self.started_ns = now_ns
        self.elapsed_s = 0.0

        self.phase = "RUNNING"
        self.reason = ""

        return direction, planner.duration

    @property
    def progress(self):

        if self.planner is None:
            return 0.0

        return min(
            100.0,
            100.0 * self.elapsed_s
            / self.planner.duration,
        )
