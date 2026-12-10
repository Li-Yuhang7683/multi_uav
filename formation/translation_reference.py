"""Convert rigid formation trajectories into local references."""

import math

from state.vehicle_state import Vector3

from formation.combined_motion import (
    MotionLimits,
    check_motion,
)

from formation.rigid_translation import (
    build_rigid_translation,
)


class TranslationReference:

    def __init__(
        self,
        names,
        targets,
        transforms,
        guard,
        dx,
        dy,
        dz=0.0,
    ):

        self.names = tuple(names)

        if len(self.names) != 2:
            raise ValueError("DUAL_VEHICLE_REQUIRED")

        self.transforms = {
            name: transforms[name]
            for name in self.names
        }

        self.targets = {
            name: targets[name]
            for name in self.names
        }

        self.guard = guard

        self.limits = MotionLimits(
            max_velocity=0.15,
            max_acceleration=0.15,
            min_horizontal_distance_m=0.60,
        )

        if not all(
            math.isfinite(v)
            for v in (dx, dy, dz)
        ):
            raise ValueError(
                "INVALID_TRANSLATION_VECTOR"
            )

        world_yaws = {}

        for name in self.names:

            world_pos, local_pos, local_yaw = (
                self.targets[name]
            )

            transform = self.transforms[name]

            if not (
                world_pos.is_finite()
                and local_pos.is_finite()
                and math.isfinite(local_yaw)
                and -math.pi <= local_yaw <= math.pi
            ):
                raise ValueError(
                    name + ":INVALID_LOCKED_TARGET"
                )

            # Validate both height endpoints.
            # Quintic progress is monotonic.
            if not (
                0.45 <= world_pos.z <= 2.00
                and 0.45 <= world_pos.z + dz <= 2.00
            ):
                raise ValueError(
                    name + ":TRANSLATION_HEIGHT_OUT_OF_BOUNDS"
                )

            # Check coordinate consistency.
            converted = (
                transform.world_to_local_position(
                    world_pos
                )
            )

            if math.dist(
                converted.as_tuple(),
                local_pos.as_tuple(),
            ) > 1e-6:
                raise ValueError(
                    name + ":INITIAL_TRANSFORM_MISMATCH"
                )

            # Convert local heading into world heading.
            heading = Vector3(
                math.cos(local_yaw),
                math.sin(local_yaw),
                0.0,
            )

            world_heading = (
                transform.local_to_world_velocity(
                    heading
                )
            )

            world_yaws[name] = math.atan2(
                world_heading.y,
                world_heading.x,
            )

        leader, follower = self.names

        self.plan = build_rigid_translation(
            leader_position=self.targets[leader][0],
            follower_position=self.targets[follower][0],
            leader_yaw=world_yaws[leader],
            follower_yaw=world_yaws[follower],
            dx=dx,
            dy=dy,
            dz=dz,
            guard=self.guard,
            limits=self.limits,
        )

        # Validate the initial reference.
        self.sample(0.0)

    @property
    def duration(self):

        return self.plan.duration

    def sample(self, elapsed_s):

        if not math.isfinite(elapsed_s):
            raise ValueError("INVALID_REFERENCE_TIME")

        if elapsed_s < 0.0:
            raise ValueError("NEGATIVE_REFERENCE_TIME")

        t = min(elapsed_s, self.duration)

        motion = self.plan.sample(t)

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

        references = {}

        for name, state in zip(
            self.names,
            (motion.leader, motion.follower),
        ):

            world_target = state.position

            if not 0.45 <= world_target.z <= 2.00:
                raise RuntimeError(
                    name + ":REFERENCE_HEIGHT_INVALID"
                )

            local_target = (
                self.transforms[name]
                .world_to_local_position(
                    world_target
                )
            )

            # Rigid translation keeps heading unchanged.
            local_yaw = self.targets[name][2]

            if not local_target.is_finite():
                raise RuntimeError(
                    name + ":INVALID_LOCAL_REFERENCE"
                )

            references[name] = (
                world_target,
                local_target,
                local_yaw,
            )

        return references
