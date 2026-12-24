"""
多无人机世界坐标状态管理。

负责：
1. 加载每架飞机的独立坐标变换配置
2. 管理坐标标定的运行时激活状态
3. 自动更新世界位置及速度
4. 估计器重置后使坐标标定失效
5. 飞控时间戳回退后的安全处理

不负责实际坐标标定及飞行控制。
"""

import json
import math
import time

from collections import Counter
from pathlib import Path

from .vehicle_state import (
    Vector3,
    WorldKinematicState,
)

from .coordinate_transform import CoordinateTransform
from .state_manager import StateManager


class WorldStateManager:

    def __init__(
        self,
        state_manager: StateManager,
        config_path: str = "config/transforms.json",
    ):

        self.state_manager = state_manager

        self.config_path = Path(config_path)

        self.transforms = {}

        self.active_resets = {}
        # Strict invalidation is the default, including ground review. Only
        # an authorized relative flight with an open archive opts in.
        self.reset_review = None
        self.reset_timeout_ms = 3000.0

        self.stats = Counter()

        self._load_config()

    def _load_config(self):

        with self.config_path.open(
            "r", encoding="utf-8"
        ) as f:

            config = json.load(f)

        self.world_frame = config["world_frame"]

        if self.world_frame not in ("ENU", "WORLD_FLU"):

            raise ValueError(
                f"Unsupported world frame: {self.world_frame}"
            )

        entries = config["transforms"]

        for name in self.state_manager.vehicle_names:

            if name not in entries:

                raise ValueError(
                    f"Missing transform config: {name}"
                )

            entry = entries[name]

            if entry.get("calibrated") is not True:

                continue

            yaw_deg = float(
                entry["local_x_yaw_deg"]
            )

            translation = Vector3(
                *map(float, entry["translation_m"])
            )

            self.transforms[name] = CoordinateTransform(
                local_x_yaw_rad=math.radians(yaw_deg),
                translation=translation,
            )

    def has_calibration(self, name: str) -> bool:

        return name in self.transforms

    def is_active(self, name: str) -> bool:

        return name in self.active_resets

    def activate(
        self,
        name: str,
        now_ns: int | None = None,
        *,
        position_timeout_ms: float = 3000.0,
    ):

        """
        显式激活当前运行会话中的坐标变换。

        激活前必须已完成实际标定，
        并获得新鲜的位置与重置计数。
        """

        if now_ns is None:

            now_ns = time.monotonic_ns()

        state = self.state_manager.get_state(name)

        if not self.has_calibration(name):

            raise RuntimeError(
                f"{name}: calibration unavailable"
            )

        if not state.local.has_finite_position():

            raise RuntimeError(
                f"{name}: local position unavailable"
            )

        if not state.position_fresh(
            timeout_ms=position_timeout_ms, now_ns=now_ns
        ):

            raise RuntimeError(
                f"{name}: local position stale"
            )

        counter = state.reset.odometry_reset_counter

        if counter is None:

            raise RuntimeError(
                f"{name}: reset counter unknown"
            )

        if not state.reset.timestamp.is_fresh(
            self.reset_timeout_ms, now_ns
        ):

            raise RuntimeError(
                f"{name}: reset counter stale"
            )

        self.active_resets[name] = counter

        state.world = WorldKinematicState(frame=self.world_frame)

        self.stats["ACTIVATED"] += 1

    def invalidate(
        self,
        name: str,
        reason: str,
    ):

        """使指定飞机的运行时坐标标定失效。"""

        state = self.state_manager.get_state(name)

        if self.is_active(name):

            self.stats["INVALIDATED"] += 1

            self.stats[
                f"INVALIDATED_{reason}"
            ] += 1

        self.active_resets.pop(name, None)

        state.world = WorldKinematicState(frame=self.world_frame)

    def update(self, received) -> bool:

        """
        更新单条 MAVLink 消息。

        先更新局部状态，再处理世界坐标状态。
        """

        name = received.vehicle_name

        before_reset = self.state_manager.stats[
            "ESTIMATOR_RESET"
        ]

        before_backward = self.state_manager.stats[
            "BACKWARD_TIMESTAMP"
        ]

        review = None
        if (self.reset_review is not None and self.is_active(name)
                and received.message.get_type() == "ODOMETRY"
                and self.active_resets[name] == self.get_state(name).reset.odometry_reset_counter):
            review = self.reset_review
        if review is None:
            accepted = self.state_manager.update(received)
        else:
            accepted = self.state_manager.update(received, reset_review=review)

        if name not in self.state_manager.states:

            return False

        # 检测本次消息是否导致估计器重置。
        if (
            self.state_manager.stats["ESTIMATOR_RESET"]
            > before_reset
        ):

            if accepted and review is not None and review.latest[name].continued:
                # Carry the original calibration across this counter change
                # only. A later packet cannot re-activate an invalid transform.
                self.active_resets[name] = review.latest[name].counter_after
                self.stats["RESET_CONTINUED"] += 1
            else:
                self.invalidate(name, "ESTIMATOR_RESET")

            return accepted

        # 飞控时间戳回退可能意味着乱序或重启。
        if (
            self.state_manager.stats["BACKWARD_TIMESTAMP"]
            > before_backward
        ):

            self.invalidate(
                name,
                "BACKWARD_TIMESTAMP",
            )

            return False

        if not accepted:

            return False

        msg_type = received.message.get_type()

        if msg_type == "LOCAL_POSITION_NED":

            self._update_world_position(
                name,
                received.receive_time_ns,
            )

        return True

    def _update_world_position(
        self,
        name: str,
        now_ns: int,
    ):

        state = self.state_manager.get_state(name)

        if not self.is_active(name):

            state.world = WorldKinematicState(frame=self.world_frame)

            return False

        if (
            state.reset.odometry_reset_counter
            != self.active_resets[name]
        ):

            self.invalidate(
                name,
                "RESET_COUNTER_CHANGED",
            )

            return False

        if not state.reset.timestamp.is_fresh(
            self.reset_timeout_ms, now_ns
        ):

            self.invalidate(
                name,
                "RESET_COUNTER_STALE",
            )

            return False

        local = state.local

        if not (
            local.has_finite_position()
            and local.has_finite_velocity()
        ):

            state.world = WorldKinematicState(frame=self.world_frame)

            return False

        transform = self.transforms[name]

        world_position = (
            transform.local_to_world_position(
                local.position
            )
        )

        world_velocity = (
            transform.local_to_world_velocity(
                local.velocity
            )
        )

        state.world = WorldKinematicState(
            position=world_position,
            velocity=world_velocity,
            frame=self.world_frame,
            transform_valid=True,
            timestamp=local.timestamp,
        )

        self.stats["WORLD_POSITION_UPDATED"] += 1

        return True

    def update_many(self, messages) -> int:

        return sum(
            self.update(message)
            for message in messages
        )

    def get_state(self, name: str):

        return self.state_manager.get_state(name)

    def get_statistics(self) -> dict:

        return dict(self.stats)
