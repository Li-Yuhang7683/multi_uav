"""
无人机统一状态数据结构。

本模块仅定义状态及状态查询接口，
不负责 MAVLink 通信、消息解析、
坐标转换和飞行控制。
"""

import math
import time

from dataclasses import dataclass, field


# ========================================
# 基础数据类型
# ========================================

@dataclass(frozen=True)
class Vector3:
    """三维向量。"""

    x: float
    y: float
    z: float

    def as_tuple(self):
        return self.x, self.y, self.z

    def norm(self) -> float:
        return math.sqrt(
            self.x ** 2
            + self.y ** 2
            + self.z ** 2
        )

    def is_finite(self) -> bool:
        return all(
            math.isfinite(v)
            for v in self.as_tuple()
        )


@dataclass(frozen=True)
class Quaternion:
    """四元数，存储顺序为 w, x, y, z。"""

    w: float
    x: float
    y: float
    z: float

    def as_tuple(self):
        return self.w, self.x, self.y, self.z

    def norm(self) -> float:
        return math.sqrt(
            self.w ** 2
            + self.x ** 2
            + self.y ** 2
            + self.z ** 2
        )

    def is_finite(self) -> bool:
        return all(
            math.isfinite(v)
            for v in self.as_tuple()
        )


@dataclass(frozen=True)
class EulerAngles:
    """欧拉角，单位 rad。"""

    roll: float
    pitch: float
    yaw: float


# ========================================
# 时间信息
# ========================================

@dataclass(frozen=True)
class DataTimestamp:

    # 地面端单调时钟，单位 ns
    receive_time_ns: int | None = None

    # 飞控启动后的时间，单位 ms
    time_boot_ms: int | None = None

    def age_ms(
        self,
        now_ns: int | None = None,
    ) -> float:

        if self.receive_time_ns is None:
            return math.inf

        if now_ns is None:
            now_ns = time.monotonic_ns()

        return (
            now_ns - self.receive_time_ns
        ) / 1_000_000

    def is_fresh(
        self,
        timeout_ms: float,
        now_ns: int | None = None,
    ) -> bool:

        if not math.isfinite(timeout_ms) or timeout_ms <= 0:
            raise ValueError(
                "timeout_ms must be finite and positive"
            )

        age = self.age_ms(now_ns)

        return 0 <= age <= timeout_ms


# ========================================
# 局部运动状态
# ========================================

@dataclass(frozen=True)
class LocalKinematicState:

    # 原始飞控局部位置，单位 m
    position: Vector3 | None = None

    # 原始飞控局部速度，单位 m/s
    velocity: Vector3 | None = None

    # 暂不假设与全局世界坐标系对齐
    frame: str = "UNKNOWN"

    timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )

    def has_finite_position(self) -> bool:
        return (
            self.position is not None
            and self.position.is_finite()
        )

    def has_finite_velocity(self) -> bool:
        return (
            self.velocity is not None
            and self.velocity.is_finite()
        )


# ========================================
# 姿态状态
# ========================================

@dataclass(frozen=True)
class AttitudeState:

    quaternion: Quaternion | None = None

    euler: EulerAngles | None = None

    # 机体角速度，单位 rad/s
    angular_velocity: Vector3 | None = None

    reference_frame: str = "UNKNOWN"

    body_frame: str = "UNKNOWN"

    quaternion_timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )

    euler_timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )

    angular_velocity_timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )


# ========================================
# 飞行状态
# ========================================

@dataclass(frozen=True)
class FlightState:

    armed: bool | None = None

    base_mode: int | None = None

    custom_mode: int | None = None

    system_status: int | None = None

    landed_state: int | None = None

    heartbeat_timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )

    landed_timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )


# ========================================
# 定位有效性
# ========================================

@dataclass(frozen=True)
class EstimatorState:

    # None 表示尚未确认
    horizontal_position_valid: bool | None = None

    vertical_position_valid: bool | None = None

    horizontal_velocity_valid: bool | None = None

    vertical_velocity_valid: bool | None = None

    attitude_valid: bool | None = None

    heading_valid: bool | None = None

    # 原始估计器状态位
    raw_flags: int | None = None

    # 记录有效性信息的实际来源
    validity_source: str = "UNKNOWN"

    timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )

    def position_valid(self) -> bool:

        return (
            self.horizontal_position_valid is True
            and self.vertical_position_valid is True
        )

    def velocity_valid(self) -> bool:

        return (
            self.horizontal_velocity_valid is True
            and self.vertical_velocity_valid is True
        )


# ========================================
# 估计器重置信息
# ========================================

@dataclass(frozen=True)
class ResetState:

    odometry_reset_counter: int | None = None

    timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )


# ========================================
# 统一世界坐标系状态
# ========================================

@dataclass(frozen=True)
class WorldKinematicState:

    position: Vector3 | None = None

    velocity: Vector3 | None = None

    frame: str = "ENU"

    # 尚未完成坐标标定时保持 False
    transform_valid: bool = False

    timestamp: DataTimestamp = field(
        default_factory=DataTimestamp
    )


# ========================================
# 单架无人机完整状态
# ========================================

@dataclass
class VehicleState:

    name: str

    sys_id: int

    comp_id: int

    local: LocalKinematicState = field(
        default_factory=LocalKinematicState
    )

    attitude: AttitudeState = field(
        default_factory=AttitudeState
    )

    flight: FlightState = field(
        default_factory=FlightState
    )

    estimator: EstimatorState = field(
        default_factory=EstimatorState
    )

    reset: ResetState = field(
        default_factory=ResetState
    )

    world: WorldKinematicState = field(
        default_factory=WorldKinematicState
    )

    def is_online(
        self,
        timeout_ms: float = 3000.0,
        now_ns: int | None = None,
    ) -> bool:
        """根据心跳新鲜度判断是否在线。"""

        return self.flight.heartbeat_timestamp.is_fresh(
            timeout_ms,
            now_ns,
        )

    def position_age_ms(
        self,
        now_ns: int | None = None,
    ) -> float:

        return self.local.timestamp.age_ms(now_ns)

    def position_fresh(
        self,
        timeout_ms: float = 3000.0,
        now_ns: int | None = None,
    ) -> bool:

        return self.local.timestamp.is_fresh(
            timeout_ms,
            now_ns,
        )

    def world_position_available(
        self,
        timeout_ms: float = 3000.0,
        estimator_timeout_ms: float = 3000.0,
        now_ns: int | None = None,
    ) -> bool:
        """
        检查世界坐标位置的数据可用性。

        仅为数据层检查，不代表允许飞行。
        """

        if now_ns is None:
            now_ns = time.monotonic_ns()

        return (
            self.world.transform_valid
            and self.world.position is not None
            and self.world.position.is_finite()
            and self.world.timestamp.is_fresh(
                timeout_ms,
                now_ns,
            )
            and self.estimator.position_valid()
            and self.estimator.timestamp.is_fresh(
                estimator_timeout_ms,
                now_ns,
            )
        )
