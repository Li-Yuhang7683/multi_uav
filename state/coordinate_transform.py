"""
无人机局部参考坐标系与统一世界坐标系之间的变换。

支持：
1. 标准 NED 与 ENU 转换
2. 局部参考坐标系水平旋转
3. 坐标原点平移
4. 位置正向及逆向转换
5. 速度正向及逆向转换

本模块只提供数学变换，
不自动判断真实无人机是否完成坐标标定。
"""

import math

from dataclasses import dataclass

from .vehicle_state import Vector3


@dataclass(frozen=True)
class CoordinateTransform:

    # 局部 X 轴在世界 ENU 水平面内的方向角。
    # 从世界 X 轴向世界 Y 轴逆时针为正。
    # 单位：rad。
    local_x_yaw_rad: float

    # 局部原点在世界坐标系中的位置。
    # 单位：m。
    translation: Vector3

    def __post_init__(self):

        if not math.isfinite(self.local_x_yaw_rad):
            raise ValueError("Invalid rotation angle")

        if not self.translation.is_finite():
            raise ValueError("Invalid translation")

    @classmethod
    def from_ned(cls, translation: Vector3):
        """
        标准 NED -> ENU。

        局部 X 指北，对应世界 Y。
        局部 Y 指东，对应世界 X。
        局部 Z 向下，对应世界 -Z。
        """

        return cls(
            local_x_yaw_rad=math.pi / 2,
            translation=translation,
        )

    @property
    def rotation_matrix(self):
        """
        局部参考系为右手、Z 轴向下的坐标系。
        世界参考系为右手、Z 轴向上的坐标系。
        """

        c = math.cos(self.local_x_yaw_rad)
        s = math.sin(self.local_x_yaw_rad)

        return (
            (c, s, 0.0),
            (s, -c, 0.0),
            (0.0, 0.0, -1.0),
        )

    @staticmethod
    def _validate_vector(vector: Vector3):

        if not vector.is_finite():
            raise ValueError("Invalid input vector")

    def local_to_world_velocity(
        self,
        velocity: Vector3,
    ) -> Vector3:

        self._validate_vector(velocity)

        c = math.cos(self.local_x_yaw_rad)
        s = math.sin(self.local_x_yaw_rad)

        return Vector3(
            x=c * velocity.x + s * velocity.y,
            y=s * velocity.x - c * velocity.y,
            z=-velocity.z,
        )

    def world_to_local_velocity(
        self,
        velocity: Vector3,
    ) -> Vector3:

        self._validate_vector(velocity)

        c = math.cos(self.local_x_yaw_rad)
        s = math.sin(self.local_x_yaw_rad)

        # R 的转置等于其逆矩阵。
        # 当前限定的变换矩阵恰好为对称矩阵。

        return Vector3(
            x=c * velocity.x + s * velocity.y,
            y=s * velocity.x - c * velocity.y,
            z=-velocity.z,
        )

    def local_to_world_position(
        self,
        position: Vector3,
    ) -> Vector3:

        rotated = self.local_to_world_velocity(
            position
        )

        return Vector3(
            x=rotated.x + self.translation.x,
            y=rotated.y + self.translation.y,
            z=rotated.z + self.translation.z,
        )

    def world_to_local_position(
        self,
        position: Vector3,
    ) -> Vector3:

        self._validate_vector(position)

        shifted = Vector3(
            x=position.x - self.translation.x,
            y=position.y - self.translation.y,
            z=position.z - self.translation.z,
        )

        return self.world_to_local_velocity(
            shifted
        )
