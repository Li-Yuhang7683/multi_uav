"""Configurable leader-follower relative pose geometry."""

import math
from dataclasses import dataclass

from state.vehicle_state import Vector3


def wrap_angle(angle):
    if not math.isfinite(angle):
        raise ValueError("Invalid angle")

    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass(frozen=True)
class FormationOffset:

    x: float = 0.0
    y: float = -0.50
    z: float = 0.0
    yaw_rad: float = 0.0

    def __post_init__(self):

        if not all(math.isfinite(v) for v in (
            self.x,
            self.y,
            self.z,
            self.yaw_rad,
        )):
            raise ValueError("Invalid formation offset")


@dataclass(frozen=True)
class FormationTarget:

    position: Vector3
    yaw_rad: float


class LeaderFollowerController:

    def __init__(
        self,
        offset_x=0.0,
        offset_y=-0.50,
        offset_z=0.0,
        offset_yaw_deg=0.0,
    ):

        self.set_offset(
            offset_x,
            offset_y,
            offset_z,
            offset_yaw_deg,
        )

    @property
    def offset(self):

        config = self._offset

        return Vector3(
            config.x,
            config.y,
            config.z,
        )

    def get_offset(self):

        return self._offset

    def set_offset(
        self,
        x,
        y,
        z,
        yaw_deg,
    ):

        candidate = FormationOffset(
            x=float(x),
            y=float(y),
            z=float(z),
            yaw_rad=wrap_angle(
                math.radians(float(yaw_deg))
            ),
        )

        self._offset = candidate

        return candidate

    def compute_target(
        self,
        leader_position: Vector3,
        leader_yaw_rad: float,
    ) -> FormationTarget:

        if not leader_position.is_finite():
            raise ValueError("Invalid leader position")

        if not math.isfinite(leader_yaw_rad):
            raise ValueError("Invalid leader yaw")

        offset = self._offset

        c = math.cos(leader_yaw_rad)
        s = math.sin(leader_yaw_rad)

        dx = c * offset.x - s * offset.y
        dy = s * offset.x + c * offset.y

        target = Vector3(
            leader_position.x + dx,
            leader_position.y + dy,
            leader_position.z + offset.z,
        )

        if not target.is_finite():
            raise ValueError("Invalid formation target")

        return FormationTarget(
            position=target,
            yaw_rad=wrap_angle(
                leader_yaw_rad + offset.yaw_rad
            ),
        )

    def relative_position(
        self,
        leader_position: Vector3,
        leader_yaw_rad: float,
        follower_position: Vector3,
    ) -> Vector3:

        if not (
            leader_position.is_finite()
            and follower_position.is_finite()
            and math.isfinite(leader_yaw_rad)
        ):
            raise ValueError("Invalid formation feedback")

        dx = follower_position.x - leader_position.x
        dy = follower_position.y - leader_position.y
        dz = follower_position.z - leader_position.z

        c = math.cos(leader_yaw_rad)
        s = math.sin(leader_yaw_rad)

        return Vector3(
            c * dx + s * dy,
            -s * dx + c * dy,
            dz,
        )

    def relative_yaw(
        self,
        leader_yaw_rad,
        follower_yaw_rad,
    ):

        return wrap_angle(
            follower_yaw_rad - leader_yaw_rad
        )

    def formation_error(
        self,
        leader_position,
        leader_yaw_rad,
        follower_position,
        follower_yaw_rad,
    ):

        offset = self._offset

        relative = self.relative_position(
            leader_position,
            leader_yaw_rad,
            follower_position,
        )

        relative_yaw = self.relative_yaw(
            leader_yaw_rad,
            follower_yaw_rad,
        )

        return FormationTarget(
            position=Vector3(
                relative.x - offset.x,
                relative.y - offset.y,
                relative.z - offset.z,
            ),
            yaw_rad=wrap_angle(
                relative_yaw - offset.yaw_rad
            ),
        )
