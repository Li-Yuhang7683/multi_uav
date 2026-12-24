"""
多无人机统一状态管理模块。

负责：
1. MAVLink 消息到 VehicleState 的映射
2. 无人机身份校验
3. 独立状态更新
4. 非有限数值过滤
5. 重复及回退时间戳检测
6. 估计器重置检测

不负责网络通信、坐标转换及飞行控制。
"""

import math

from collections import Counter
from dataclasses import replace

from pymavlink.dialects.v20 import common as mavlink

from communication import (
    FleetManager,
    ReceivedMessage,
)

from .vehicle_state import (
    Vector3,
    Quaternion,
    EulerAngles,
    DataTimestamp,
    LocalKinematicState,
    EstimatorState,
    ResetState,
    WorldKinematicState,
    VehicleState,
)
from .odometry_reset import MAX_RESET_POSITION_JUMP_M, MAX_RESET_YAW_JUMP_DEG


def validate_reset_history(
    manager,
    initial_events,
    initial_counters,
    current_counters,
    previous_budget,
):
    if (
        manager._pending_reset_checks
        or manager._pending_reset_yaw_checks
    ):
        raise RuntimeError("RESET_DIAGNOSTIC_INCOMPLETE")

    last_event = manager.stats["ESTIMATOR_RESET"]

    if not 0 < last_event - initial_events <= 128:
        raise RuntimeError("RESET_EVENT_COUNT_INVALID")

    expected = set(
        range(initial_events + 1, last_event + 1)
    )

    def collect(history):
        records = [
            d for d in history
            if d["event_id"] > initial_events
        ]

        result = {
            d["event_id"]: d for d in records
        }

        if (
            set(result) != expected
            or len(result) != len(records)
        ):
            raise RuntimeError(
                "RESET_DIAGNOSTIC_INCOMPLETE"
            )

        return result

    positions = collect(manager.reset_position_history)
    yaws = collect(manager.reset_yaw_history)

    counters = dict(initial_counters)
    budget = dict(previous_budget)
    changed = []

    def yaw_distance(a, b):
        return abs(math.degrees(
            (b - a + math.pi)
            % (2.0 * math.pi) - math.pi
        ))

    for event_id in sorted(expected):

        p = positions[event_id]
        y = yaws[event_id]

        name = p["vehicle_name"]

        if (
            name not in counters
            or y["vehicle_name"] != name
            or p["counter_before"] != counters[name]
            or y["counter_before"] != p["counter_before"]
            or y["counter_after"] != p["counter_after"]
        ):
            raise RuntimeError(
                "RESET_DIAGNOSTIC_MISMATCH"
            )

        jump = p["jump_m"]
        yaw_delta = y["yaw_difference_deg"]

        if (
            jump is None
            or not math.isfinite(jump)
            or jump < 0.0
            or jump > MAX_RESET_POSITION_JUMP_M
        ):
            raise RuntimeError(
                name + ":RESET_POSITION_EXCEEDS_10CM"
            )

        if (
            yaw_delta is None
            or not math.isfinite(yaw_delta)
            or yaw_delta < 0.0
            or yaw_delta > MAX_RESET_YAW_JUMP_DEG
        ):
            raise RuntimeError(
                name + ":RESET_YAW_DISCONTINUITY"
            )

        pb = p["position_before"]
        pa = p["position_after"]
        yb = y["yaw_before"]
        ya = y["yaw_after"]

        if (
            pb is None or pa is None
            or not pb.is_finite()
            or not pa.is_finite()
            or yb is None or ya is None
            or not math.isfinite(yb)
            or not math.isfinite(ya)
            or p["source_interval_ms"] is None
            or y["source_interval_ms"] is None
        ):
            raise RuntimeError(
                name + ":RESET_DIAGNOSTIC_INCOMPLETE"
            )

        total_p, total_y, last_p, last_y = budget.get(
            name, (0.0, 0.0, None, None)
        )

        # 包括连续事件之间未被单次诊断覆盖的变化
        if last_p is not None:
            total_p += math.dist(
                last_p.as_tuple(), pb.as_tuple()
            )

        if last_y is not None:
            total_y += yaw_distance(last_y, yb)

        total_p += jump
        total_y += yaw_delta

        if total_p > MAX_RESET_POSITION_JUMP_M:
            raise RuntimeError(
                name + ":CUMULATIVE_RESET_POSITION_EXCEEDED"
            )

        if total_y > MAX_RESET_YAW_JUMP_DEG:
            raise RuntimeError(
                name + ":CUMULATIVE_RESET_YAW_EXCEEDED"
            )

        budget[name] = (
            total_p, total_y, pa, ya
        )

        counters[name] = p["counter_after"]

        if name not in changed:
            changed.append(name)

    if counters != current_counters:
        raise RuntimeError("RESET_COUNTER_CHAIN_MISMATCH")

    return changed, budget


class StateManager:

    def __init__(self, fleet: FleetManager):

        self.states: dict[str, VehicleState] = {}

        self.stats = Counter()

        # 保存每架飞机重置前的位置
        self._pending_reset_checks = {}

        # 保存最近一次位置连续性检查结果
        self.reset_diagnostics = {}

        self._pending_reset_yaw_checks = {}
        self.reset_yaw_diagnostics = {}

        self.reset_position_history = []
        self.reset_yaw_history = []

        # 每架飞机、每种消息独立记录时间戳
        self._last_source_time = {}
        self._last_receive_time = {}
        self._last_odometry = {}

        for name in fleet.vehicle_names:

            client = fleet.get_client(name)

            self.states[name] = VehicleState(
                name=name,
                sys_id=client.target_system_id,
                comp_id=client.target_component_id,
            )

        self._handlers = {
            "HEARTBEAT": self._update_heartbeat,
            "LOCAL_POSITION_NED": self._update_position,
            "ATTITUDE": self._update_attitude,
            "ATTITUDE_QUATERNION": self._update_quaternion,
            "EXTENDED_SYS_STATE": self._update_extended_state,
            "ESTIMATOR_STATUS": self._update_estimator,
            "ODOMETRY": self._update_odometry,
        }

    @property
    def vehicle_names(self) -> list[str]:

        return list(self.states.keys())

    @property
    def vehicle_count(self) -> int:

        return len(self.states)

    def get_state(self, name: str) -> VehicleState:

        return self.states[name]

    def update(self, received: ReceivedMessage, *, reset_review=None) -> bool:
        """处理一条 MAVLink 消息。"""

        name = received.vehicle_name

        state = self.states.get(name)

        if state is None:

            self.stats["UNKNOWN_VEHICLE"] += 1

            return False

        msg = received.message

        msg_type = msg.get_type()

        # 防止错误分发至其他飞机
        if (
            msg.get_srcSystem() != state.sys_id
            or msg.get_srcComponent() != state.comp_id
        ):

            self.stats["IDENTITY_MISMATCH"] += 1

            return False

        handler = self._handlers.get(msg_type)

        if handler is None:

            self.stats["IGNORED_MESSAGE"] += 1

            return False

        # 检查每类消息的时间顺序
        if not self._check_timestamp(received):
            # A changed counter cannot be silently dropped as a duplicate
            # when the two poses have no trustworthy time ordering.
            if (reset_review is not None and msg_type == "ODOMETRY"
                    and getattr(msg, "reset_counter", None) is not None
                    and msg.reset_counter != state.reset.odometry_reset_counter):
                self.stats["ESTIMATOR_RESET"] += 1
                reset_review.check(state, self._last_odometry.get(name), received,
                                   timestamp_valid=False)
            return False

        if msg_type == "ODOMETRY":
            updated = handler(state, received, reset_review=reset_review)
        else:
            updated = handler(state, received)

        if updated:

            self.stats[msg_type] += 1

        return updated

    def update_many(
        self,
        messages: list[ReceivedMessage],
    ) -> int:

        return sum(
            self.update(message)
            for message in messages
        )

    def _check_timestamp(
        self,
        received: ReceivedMessage,
    ) -> bool:

        msg = received.message

        key = (
            received.vehicle_name,
            msg.get_type(),
        )

        now_ns = received.receive_time_ns

        previous_ns = self._last_receive_time.get(key)

        if (
            previous_ns is not None
            and now_ns < previous_ns
        ):

            self.stats["RECEIVE_TIME_BACKWARD"] += 1

            return False

        source_time = None

        if hasattr(msg, "time_boot_ms"):

            source_time = int(msg.time_boot_ms)

            previous = self._last_source_time.get(key)

            if previous is not None:

                delta = (
                    source_time - previous
                ) & 0xFFFFFFFF

                if delta == 0:

                    self.stats["DUPLICATE_TIMESTAMP"] += 1

                    return False

                if delta >= 0x80000000:

                    self.stats["BACKWARD_TIMESTAMP"] += 1

                    self.states[
                        received.vehicle_name
                    ].world = WorldKinematicState()

                    return False

        elif hasattr(msg, "time_usec"):

            source_time = int(msg.time_usec)

            previous = self._last_source_time.get(key)

            if source_time > 0 and previous is not None:

                if source_time == previous:

                    self.stats["DUPLICATE_TIMESTAMP"] += 1

                    return False

                if source_time < previous:

                    self.stats["BACKWARD_TIMESTAMP"] += 1

                    self.states[
                        received.vehicle_name
                    ].world = WorldKinematicState()

                    return False

            if source_time == 0:
                source_time = None

        if source_time is not None:

            self._last_source_time[key] = source_time

        self._last_receive_time[key] = now_ns

        return True

    @staticmethod
    def _timestamp(
        received: ReceivedMessage,
    ) -> DataTimestamp:

        msg = received.message

        return DataTimestamp(
            receive_time_ns=received.receive_time_ns,
            time_boot_ms=getattr(
                msg,
                "time_boot_ms",
                None,
            ),
        )

    def _update_heartbeat(
        self,
        state,
        received,
    ) -> bool:

        msg = received.message

        state.flight = replace(
            state.flight,
            armed=bool(
                msg.base_mode
                & mavlink.MAV_MODE_FLAG_SAFETY_ARMED
            ),
            base_mode=int(msg.base_mode),
            custom_mode=int(msg.custom_mode),
            system_status=int(msg.system_status),
            heartbeat_timestamp=self._timestamp(
                received
            ),
        )

        return True

    def _update_position(
        self,
        state,
        received,
    ) -> bool:

        msg = received.message

        position = Vector3(
            msg.x,
            msg.y,
            msg.z,
        )

        velocity = Vector3(
            msg.vx,
            msg.vy,
            msg.vz,
        )

        if not (
            position.is_finite()
            and velocity.is_finite()
        ):

            self.stats["INVALID_POSITION"] += 1

            state.local = LocalKinematicState()

            state.world = WorldKinematicState()

            return False

        state.local = LocalKinematicState(
            position=position,
            velocity=velocity,
            frame="LOCAL_UNVERIFIED",
            timestamp=self._timestamp(received),
        )

        pending = self._pending_reset_checks.pop(
            state.name, None
        )

        if pending is not None:

            before = pending["position_before"]
            after = position

            source_before = (
                pending["timestamp_before"].time_boot_ms
            )

            source_after = (
                state.local.timestamp.time_boot_ms
            )

            source_interval_ms = None

            if (
                source_before is not None
                and source_after is not None
            ):
                source_interval_ms = (
                    source_after - source_before
                ) & 0xFFFFFFFF

            jump_m = None

            if (
                before is not None
                and before.is_finite()
                and after.is_finite()
            ):
                jump_m = math.dist(
                    before.as_tuple(),
                    after.as_tuple(),
                )

            if jump_m is None:
                result = "UNKNOWN"

            elif jump_m <= MAX_RESET_POSITION_JUMP_M:
                result = "WITHIN_10CM"

            else:
                result = "EXCEEDS_10CM"

            self.reset_diagnostics[state.name] = {
                **pending,
                "position_after": after,
                "source_interval_ms": source_interval_ms,
                "jump_m": jump_m,
                "result": result,
            }

            self.reset_position_history.append(
                dict(
                    self.reset_diagnostics[state.name],
                    vehicle_name=state.name,
                )
            )
            del self.reset_position_history[:-128]

            self.stats["RESET_POSITION_" + result] += 1

            print(
                "\\n========== EKF RESET POSITION ==========",
                flush=True,
            )

            print("Vehicle:", state.name)

            print(
                "Reset counter:",
                pending["counter_before"],
                "->",
                pending["counter_after"],
            )

            print(
                "Position before:",
                before.as_tuple()
                if before is not None
                else None,
            )

            print(
                "Position after:",
                after.as_tuple(),
            )

            print(
                "Source interval (ms):",
                source_interval_ms,
            )

            if jump_m is not None:

                print(
                    "Position difference (m):",
                    round(jump_m, 6),
                )

                print(
                    "Position difference (cm):",
                    round(jump_m * 100, 3),
                )

            print(
                "Threshold (m):",
                MAX_RESET_POSITION_JUMP_M,
            )

            print("Position continuity:", result)

            print(
                "========================================",
                flush=True,
            )

        # 新局部状态到来后，旧世界状态不再使用。
        # 下一步由坐标转换模块重新生成。
        state.world = WorldKinematicState()

        return True

    def _update_attitude(
        self,
        state,
        received,
    ) -> bool:

        msg = received.message

        values = (
            msg.roll,
            msg.pitch,
            msg.yaw,
            msg.rollspeed,
            msg.pitchspeed,
            msg.yawspeed,
        )

        if not all(math.isfinite(v) for v in values):

            self.stats["INVALID_ATTITUDE"] += 1

            state.attitude = replace(
                state.attitude,
                euler=None,
                angular_velocity=None,
                euler_timestamp=DataTimestamp(),
                angular_velocity_timestamp=DataTimestamp(),
            )

            return False

        timestamp = self._timestamp(received)

        state.attitude = replace(
            state.attitude,
            euler=EulerAngles(
                roll=msg.roll,
                pitch=msg.pitch,
                yaw=msg.yaw,
            ),
            angular_velocity=Vector3(
                msg.rollspeed,
                msg.pitchspeed,
                msg.yawspeed,
            ),
            reference_frame="LOCAL_UNVERIFIED",
            body_frame="FRD",
            euler_timestamp=timestamp,
            angular_velocity_timestamp=timestamp,
        )

        pending = self._pending_reset_yaw_checks.pop(
            state.name, None
        )

        if pending is not None:

            before = pending["yaw_before"]
            after = msg.yaw

            before_ms = pending["timestamp_before"].time_boot_ms
            after_ms = timestamp.time_boot_ms

            interval_ms = None

            if before_ms is not None and after_ms is not None:
                interval_ms = (after_ms - before_ms) & 0xFFFFFFFF

            delta_deg = None

            if (
                before is not None
                and math.isfinite(before)
                and math.isfinite(after)
            ):
                delta_rad = (
                    after - before + math.pi
                ) % (2.0 * math.pi) - math.pi

                delta_deg = abs(math.degrees(delta_rad))

            self.reset_yaw_diagnostics[state.name] = {
                **pending,
                "yaw_after": after,
                "yaw_difference_deg": delta_deg,
                "source_interval_ms": interval_ms,
            }

            self.reset_yaw_history.append(
                dict(
                    self.reset_yaw_diagnostics[state.name],
                    vehicle_name=state.name,
                )
            )
            del self.reset_yaw_history[:-128]

            print("\n========== EKF RESET YAW ==========")
            print("Vehicle:", state.name)

            print(
                "Reset counter:",
                pending["counter_before"],
                "->",
                pending["counter_after"],
            )

            print(
                "Yaw before (deg):",
                math.degrees(before)
                if before is not None
                else None,
            )

            print("Yaw after (deg):", math.degrees(after))
            print("Yaw difference (deg):", delta_deg)
            print("Source interval (ms):", interval_ms)
            print("===================================", flush=True)

        return True

    def _update_quaternion(
        self,
        state,
        received,
    ) -> bool:

        msg = received.message

        q = Quaternion(
            w=msg.q1,
            x=msg.q2,
            y=msg.q3,
            z=msg.q4,
        )

        norm = q.norm() if q.is_finite() else math.nan

        # 0.9~1.1 为当前软件数值校验范围
        if not math.isfinite(norm) or not 0.9 <= norm <= 1.1:

            self.stats["INVALID_QUATERNION"] += 1

            state.attitude = replace(
                state.attitude,
                quaternion=None,
                quaternion_timestamp=DataTimestamp(),
            )

            return False

        # 四元数归一化
        q = Quaternion(
            w=q.w / norm,
            x=q.x / norm,
            y=q.y / norm,
            z=q.z / norm,
        )

        state.attitude = replace(
            state.attitude,
            quaternion=q,
            reference_frame="LOCAL_UNVERIFIED",
            body_frame="FRD",
            quaternion_timestamp=self._timestamp(
                received
            ),
        )

        return True

    def _update_extended_state(
        self,
        state,
        received,
    ) -> bool:

        state.flight = replace(
            state.flight,
            landed_state=int(
                received.message.landed_state
            ),
            landed_timestamp=self._timestamp(received),
        )

        return True

    def _update_estimator(
        self,
        state,
        received,
    ) -> bool:

        msg = received.message

        flags = int(msg.flags)

        def has(flag):
            return bool(flags & flag)

        # PX4 v1.18.0, commit 935addf1:
        # CONST_POS_MODE 也可能由 vehicle_at_rest 触发，
        # 因此不直接将其作为水平定位无效的依据。

        horizontal_valid = has(
            mavlink.ESTIMATOR_POS_HORIZ_REL
        )

        horizontal_aiding = has(
            mavlink.ESTIMATOR_PRED_POS_HORIZ_REL
        )

        vertical_valid = has(
            mavlink.ESTIMATOR_VELOCITY_VERT
        )

        vertical_aiding = has(
            mavlink.ESTIMATOR_POS_VERT_ABS
        )

        state.estimator = EstimatorState(
            horizontal_position_valid=(
                horizontal_valid and horizontal_aiding
            ),

            vertical_position_valid=(
                vertical_valid and vertical_aiding
            ),

            horizontal_velocity_valid=has(
                mavlink.ESTIMATOR_VELOCITY_HORIZ
            ),

            vertical_velocity_valid=has(
                mavlink.ESTIMATOR_VELOCITY_VERT
            ),

            attitude_valid=has(
                mavlink.ESTIMATOR_ATTITUDE
            ),

            # 不将 attitude_valid 等同于航向有效
            heading_valid=None,

            raw_flags=flags,

            validity_source="ESTIMATOR_STATUS",

            timestamp=self._timestamp(received),
        )

        return True

    def _update_odometry(
        self,
        state,
        received,
        *,
        reset_review=None,
    ) -> bool:

        msg = received.message

        counter = getattr(
            msg,
            "reset_counter",
            None,
        )

        if counter is None:

            return False

        counter = int(counter)

        previous = state.reset.odometry_reset_counter
        prior = self._last_odometry.get(state.name)
        self._last_odometry[state.name] = received

        if (
            previous is not None
            and previous != counter
        ):

            self.stats["ESTIMATOR_RESET"] += 1

            if reset_review is not None:
                # Never refresh local position, yaw or estimator timestamps
                # with the odometry counter's receipt timestamp.
                keep = reset_review.check(state, prior, received)
                if not keep:
                    state.local = LocalKinematicState()
                    state.world = WorldKinematicState()
                    state.estimator = EstimatorState()
                state.reset = ResetState(counter, self._timestamp(received))
                return True

            self._pending_reset_checks[state.name] = {
                "event_id": self.stats["ESTIMATOR_RESET"],
                "counter_before": previous,
                "counter_after": counter,
                "position_before": state.local.position,
                "timestamp_before": state.local.timestamp,
                "yaw_before": (
                    state.attitude.euler.yaw
                    if state.attitude.euler is not None
                    else None
                ),
            }

            self._pending_reset_yaw_checks[state.name] = {
                "event_id": self.stats["ESTIMATOR_RESET"],
                "counter_before": previous,
                "counter_after": counter,
                "yaw_before": (
                    state.attitude.euler.yaw
                    if state.attitude.euler is not None
                    else None
                ),
                "timestamp_before": state.attitude.euler_timestamp,
            }

            print(
                "[EKF RESET DETECTED]",
                state.name,
                f"counter: {previous} -> {counter}",
                flush=True,
            )

            # 发现估计器重置时清除原局部状态，
            # 等待下一条新位置消息。
            state.local = LocalKinematicState()

            state.world = WorldKinematicState()

            state.estimator = EstimatorState()

        state.reset = ResetState(
            odometry_reset_counter=counter,
            timestamp=self._timestamp(received),
        )

        return True

    def get_statistics(self) -> dict:

        return dict(self.stats)
