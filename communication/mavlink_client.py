"""
单架无人机 MAVLink UDP 通信客户端。

职责：
1. UDP Socket 生命周期管理
2. MAVLink 2 消息编解码
3. GCS 心跳发送
4. System ID / Component ID 过滤
5. 消息接收时间记录
6. 通信异常统计

本模块暂不负责飞行控制和状态管理。
"""

import math
import socket
import time

from collections import Counter
from dataclasses import dataclass

from pymavlink.dialects.v20 import common as mavlink


@dataclass(frozen=True)
class ReceivedMessage:
    """携带地面端接收时间的 MAVLink 消息。"""

    vehicle_name: str
    receive_time_ns: int
    message: object


class MAVLinkClient:
    """单架无人机的独立 MAVLink UDP 客户端。"""

    def __init__(
        self,
        vehicle_config: dict,
        ground_ip: str,
        source_system_id: int = 245,
        source_component_id: int = 190,
    ):
        self.name = vehicle_config["name"]

        self.target_system_id = vehicle_config["sys_id"]
        self.target_component_id = vehicle_config["comp_id"]

        self.local_address = (
            ground_ip,
            vehicle_config["local_port"],
        )

        self.remote_address = (
            vehicle_config["ip"],
            vehicle_config["remote_port"],
        )

        self.source_system_id = source_system_id
        self.source_component_id = source_component_id

        self.sock = None

        # 每架无人机使用独立的 MAVLink 编解码器
        self.tx = mavlink.MAVLink(
            None,
            srcSystem=source_system_id,
            srcComponent=source_component_id,
        )

        self.rx = mavlink.MAVLink(None)
        self.rx.robust_parsing = True

        # 通信统计
        self.stats = Counter()
        self.rejected_sources = Counter()

    @property
    def is_open(self) -> bool:
        """Socket 是否已经打开，不代表飞控在线。"""
        return self.sock is not None

    def open(self):
        """建立非阻塞 UDP Socket。"""

        if self.is_open:
            return

        sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM,
        )

        try:
            sock.bind(self.local_address)
            sock.connect(self.remote_address)
            sock.setblocking(False)

        except Exception:
            sock.close()
            raise

        self.sock = sock

    def close(self):
        """关闭 Socket 并释放本地端口。"""

        if self.sock is not None:
            self.sock.close()
            self.sock = None

    def fileno(self):
        """供 selectors 事件循环注册使用。"""

        if not self.is_open:
            raise RuntimeError(
                f"{self.name}: socket is not open"
            )

        return self.sock.fileno()

    def send_heartbeat(self) -> bool:
        """发送地面站 MAVLink 心跳。"""

        if not self.is_open:
            raise RuntimeError(
                f"{self.name}: socket is not open"
            )

        heartbeat = self.tx.heartbeat_encode(
            mavlink.MAV_TYPE_GCS,
            mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavlink.MAV_STATE_ACTIVE,
            3,
        )

        packet = heartbeat.pack(self.tx)

        try:
            self.sock.send(packet)

        except OSError:
            self.stats["TX_ERROR"] += 1
            return False

        self.tx.seq = (self.tx.seq + 1) % 256

        self.stats["TX_HEARTBEAT"] += 1

        return True

    def set_message_interval(
        self,
        message_id: int,
        frequency_hz: float,
    ) -> bool:
        """
        请求 PX4 修改指定 MAVLink 消息的发送频率。

        True 仅表示 UDP 数据报发送成功，
        不代表 PX4 已接受或执行该命令。
        """

        if not self.is_open:
            raise RuntimeError(
                f"{self.name}: socket is not open"
            )

        if (
            type(message_id) is not int
            or not 0 <= message_id <= 0xFFFFFF
        ):
            raise ValueError("Invalid message ID")

        if (
            not math.isfinite(frequency_hz)
            or not 0.1 <= frequency_hz <= 1000.0
        ):
            raise ValueError("Invalid message frequency")

        interval_us = round(
            1_000_000 / frequency_hz
        )

        command = self.tx.command_long_encode(
            self.target_system_id,
            self.target_component_id,
            mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
            0,
            float(message_id),
            float(interval_us),
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        )

        packet = command.pack(self.tx)

        try:
            self.sock.send(packet)

        except OSError:
            self.stats["TX_ERROR"] += 1
            return False

        self.tx.seq = (self.tx.seq + 1) % 256

        self.stats["TX_SET_MESSAGE_INTERVAL"] += 1

        return True

    def request_px4_offboard(self) -> bool:
        """Send one addressed mode request. Only a subsequent heartbeat proves entry."""
        if not self.is_open:
            raise RuntimeError(f"{self.name}: socket is not open")
        if not (1 <= self.target_system_id <= 255 and 1 <= self.target_component_id <= 255):
            raise ValueError("Offboard requires a specific vehicle and component")
        # PX4 COMMAND_LONG takes the custom main mode in param2, unshifted.
        command = self.tx.command_long_encode(
            self.target_system_id, self.target_component_id, mavlink.MAV_CMD_DO_SET_MODE, 0,
            mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6, 0, 0, 0, 0, 0)
        packet = command.pack(self.tx)
        try:
            if self.sock.send(packet) != len(packet):
                self.stats["TX_ERROR"] += 1
                return False
        except OSError:
            self.stats["TX_ERROR"] += 1
            return False
        self.tx.seq = (self.tx.seq + 1) % 256
        self.stats["TX_OFFBOARD_REQUEST"] += 1
        return True

    def send_local_position_target(
        self,
        x: float,
        y: float,
        z: float,
        *,
        yaw: float | None = None,
    ) -> bool:
        """
        发送 PX4 局部坐标位置目标。

        x, y, z: 单位 m，Z 轴向下为正。
        yaw: PX4 局部航向，单位 rad，范围 [-pi, pi]。
        yaw=None 时不指定航向。

        本接口不进行世界坐标转换，
        不执行解锁、模式切换及安全许可判断。

        True 仅表示 UDP 数据报发送成功。
        """

        if not self.is_open:
            raise RuntimeError(
                f"{self.name}: socket is not open"
            )

        values = (x, y, z)

        if not all(
            math.isfinite(v)
            and abs(v) <= 3.4e38
            for v in values
        ):
            raise ValueError(
                "Invalid local position target"
            )

        if yaw is not None:

            if not (
                math.isfinite(yaw)
                and -math.pi <= yaw <= math.pi
            ):
                raise ValueError("Invalid local yaw target")

        # 启用位置控制，可选启用航向控制
        type_mask = (
            mavlink.POSITION_TARGET_TYPEMASK_VX_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_VY_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_VZ_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AX_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AY_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | mavlink.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE
        )

        if yaw is None:
            type_mask |= mavlink.POSITION_TARGET_TYPEMASK_YAW_IGNORE

        # 地面计算机单调时钟，转换为 uint32 毫秒
        time_boot_ms = (
            time.monotonic_ns() // 1_000_000
        ) & 0xFFFFFFFF

        message = self.tx.set_position_target_local_ned_encode(
            time_boot_ms,
            self.target_system_id,
            self.target_component_id,
            mavlink.MAV_FRAME_LOCAL_NED,
            type_mask,

            # 位置
            float(x),
            float(y),
            float(z),

            # 速度：忽略
            0.0,
            0.0,
            0.0,

            # 加速度：忽略
            0.0,
            0.0,
            0.0,

            # 航向可选启用，航向角速度始终忽略
            0.0 if yaw is None else float(yaw),
            0.0,
        )

        packet = message.pack(self.tx)

        try:
            self.sock.send(packet)

        except OSError:
            self.stats["TX_ERROR"] += 1
            return False

        self.tx.seq = (self.tx.seq + 1) % 256

        self.stats["TX_LOCAL_POSITION_TARGET"] += 1

        return True

    def send_unload_target(self, thrust: float) -> bool:
        """Offboard body rates (zero FRD rad/s) and positive collective only."""
        if not self.is_open:
            raise RuntimeError(f"{self.name}: socket is not open")
        # Stay within normal positive float32 values on the wire.
        if type(thrust) not in (int, float) or not 2**-126 <= thrust <= 1.0:
            raise ValueError("Invalid unload thrust")
        message = self.tx.set_attitude_target_encode(
            (time.monotonic_ns() // 1_000_000) & 0xFFFFFFFF,
            self.target_system_id, self.target_component_id,
            mavlink.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE,
            (1., 0., 0., 0.), 0., 0., 0., float(thrust),
        )
        packet = message.pack(self.tx)
        try:
            if self.sock.send(packet) != len(packet):
                self.stats["TX_ERROR"] += 1
                return False
        except OSError:
            self.stats["TX_ERROR"] += 1
            return False
        self.tx.seq = (self.tx.seq + 1) % 256
        self.stats["TX_UNLOAD_TARGET"] += 1
        return True

    def decode_datagram(
        self,
        data: bytes,
        receive_time_ns: int,
    ) -> list[ReceivedMessage]:
        """解析 UDP 数据并过滤非目标飞机消息。"""

        results = []

        messages = self.rx.parse_buffer(data) or []

        for message in messages:

            message_type = message.get_type()

            if message_type == "BAD_DATA":
                self.stats["BAD_DATA"] += 1
                continue

            source = (
                message.get_srcSystem(),
                message.get_srcComponent(),
            )

            expected = (
                self.target_system_id,
                self.target_component_id,
            )

            if source != expected:
                self.rejected_sources[source] += 1
                continue

            self.stats[message_type] += 1

            results.append(
                ReceivedMessage(
                    vehicle_name=self.name,
                    receive_time_ns=receive_time_ns,
                    message=message,
                )
            )

        return results

    def receive(self) -> list[ReceivedMessage]:
        """非阻塞接收一个 UDP 数据报。"""

        if not self.is_open:
            raise RuntimeError(
                f"{self.name}: socket is not open"
            )

        try:
            data = self.sock.recv(65535)

        except BlockingIOError:
            return []

        except OSError:
            self.stats["RX_ERROR"] += 1
            return []

        receive_time_ns = time.monotonic_ns()

        self.stats["UDP_DATAGRAM"] += 1

        return self.decode_datagram(
            data,
            receive_time_ns,
        )

    def get_statistics(self) -> dict:
        """返回当前客户端通信统计快照。"""

        return {
            "name": self.name,
            "local_address": self.local_address,
            "remote_address": self.remote_address,
            "message_counts": dict(self.stats),
            "rejected_sources": dict(
                self.rejected_sources
            ),
        }

    def __enter__(self):
        self.open()
        return self

    def __exit__(
        self,
        exc_type,
        exc_value,
        traceback,
    ):
        self.close()
