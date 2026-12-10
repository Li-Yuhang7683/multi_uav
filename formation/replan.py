"""Offline replanning from a stopped formation reference."""

import math

from dataclasses import dataclass

from state.vehicle_state import Vector3

from formation.leader_follower import (
    FormationOffset,
    LeaderFollowerController,
    wrap_angle,
)

from formation.transition_planner import (
    FormationTransitionPlanner,
)

from formation.combined_motion import (
    MotionState,
    MotionLimits,
    check_motion,
    norm,
    add,
    scale,
)

from formation.coordinated_timing import (
    build_coordinated_plan,
)


@dataclass(frozen=True)
class ReplanResult:

    plan: object
    direction: str
    start_offset: FormationOffset
    goal_offset: FormationOffset

    @property
    def duration(self):

        return self.plan.duration

    def sample(self, elapsed_s):

        return self.plan.sample(elapsed_s)


def validate_stopped(motion):

    # Numerical tolerance for a mathematical
    # stopped reference, not real flight feedback.
    epsilon = 1e-8

    for name, state in (
        ("LEADER", motion.leader),
        ("FOLLOWER", motion.follower),
    ):

        if (
            norm(state.velocity) > epsilon
            or norm(state.acceleration) > epsilon
            or abs(state.yaw_rate_rad_s) > epsilon
            or abs(
                state.yaw_acceleration_rad_s2
            ) > epsilon
        ):

            raise ValueError(
                name + "_REFERENCE_NOT_STOPPED"
            )

    distance = math.hypot(
        motion.follower.position.x
        - motion.leader.position.x,

        motion.follower.position.y
        - motion.leader.position.y,
    )

    if not math.isclose(
        distance,
        motion.horizontal_distance_m,
        abs_tol=epsilon,
        rel_tol=0.0,
    ):

        raise ValueError(
            "REFERENCE_DISTANCE_MISMATCH"
        )


def build_leader_profile(
    start,
    goal_position,
    goal_yaw_rad,
    duration,
):

    delta = Vector3(
        goal_position.x - start.position.x,
        goal_position.y - start.position.y,
        goal_position.z - start.position.z,
    )

    dyaw = wrap_angle(
        goal_yaw_rad - start.yaw_rad
    )

    def sample(t):

        if not math.isfinite(t):
            raise ValueError("INVALID_SAMPLE_TIME")

        u = min(
            1.0,
            max(0.0, t/duration),
        )

        s = (
            10*u**3
            - 15*u**4
            + 6*u**5
        )

        ds = (
            30*u**2
            - 60*u**3
            + 30*u**4
        ) / duration

        dds = (
            60*u
            - 180*u**2
            + 120*u**3
        ) / duration**2

        return MotionState(

            position=add(
                start.position,
                scale(delta, s),
            ),

            velocity=scale(
                delta, ds
            ),

            acceleration=scale(
                delta, dds
            ),

            yaw_rad=wrap_angle(
                start.yaw_rad + dyaw*s
            ),

            yaw_rate_rad_s=dyaw*ds,

            yaw_acceleration_rad_s2=dyaw*dds,
        )

    return sample


def build_replan(
    stopped_motion,
    leader_goal_position,
    leader_goal_yaw_rad,
    formation_goal,
    guard,
    limits=MotionLimits(),
    *,
    max_duration_s=120.0,
):

    validate_stopped(stopped_motion)

    if not leader_goal_position.is_finite():

        raise ValueError(
            "INVALID_LEADER_GOAL_POSITION"
        )

    if not math.isfinite(leader_goal_yaw_rad):

        raise ValueError(
            "INVALID_LEADER_GOAL_YAW"
        )

    start_check = check_motion(
        stopped_motion,
        guard,
        limits,
    )

    if not start_check.accepted:

        raise ValueError(
            "INVALID_STOPPED_REFERENCE:"
            + "|".join(start_check.reasons)
        )

    leader = stopped_motion.leader
    follower = stopped_motion.follower

    geometry = LeaderFollowerController()

    relative = geometry.relative_position(
        leader.position,
        leader.yaw_rad,
        follower.position,
    )

    relative_yaw = geometry.relative_yaw(
        leader.yaw_rad,
        follower.yaw_rad,
    )

    start_offset = FormationOffset(
        relative.x,
        relative.y,
        relative.z,
        relative_yaw,
    )

    candidates = []
    rejected = []

    # Try both formation rotation directions.
    for direction in ("cw", "ccw"):

        try:

            planner = FormationTransitionPlanner(
                start_offset,
                formation_goal,

                min_horizontal_distance_m=(
                    limits.min_horizontal_distance_m
                ),

                direction=direction,
            )

            leader_at = build_leader_profile(
                leader,
                leader_goal_position,
                leader_goal_yaw_rad,
                planner.duration,
            )

            plan = build_coordinated_plan(
                leader_at,
                planner,
                guard,
                limits,
                max_duration_s=max_duration_s,
            )

            candidates.append(
                ReplanResult(
                    plan=plan,
                    direction=direction,
                    start_offset=start_offset,
                    goal_offset=formation_goal,
                )
            )

        except ValueError as exc:

            rejected.append(
                f"{direction}:{exc}"
            )

    if not candidates:

        raise ValueError(
            "NO_FEASIBLE_REPLAN:"
            + "; ".join(rejected)
        )

    return min(
        candidates,
        key=lambda item: item.duration,
    )
