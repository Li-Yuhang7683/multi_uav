"""
多无人机 MAVLink 通信管理模块。

负责：
1. 加载及校验无人机配置
2. 管理所有 MAVLinkClient
3. 统一管理 UDP Socket
4. selectors 非阻塞事件循环
5. 统一心跳发送调度
6. 消息接收与分发
7. 通信统计汇总

不负责坐标转换、状态估计及飞行控制。
"""

import json
import math
import time
import selectors

from pathlib import Path

from .mavlink_client import (
    MAVLinkClient,
    ReceivedMessage,
)


class FleetManager:
    """统一管理多架无人机的 MAVLink 通信。"""

    def __init__(
        self,
        config_path: str = "config/vehicles.json",
    ):
        self.config_path = Path(config_path)

        with self.config_path.open(
            "r", encoding="utf-8"
        ) as f:
            self.config = json.load(f)

        self.ground_ip = self.config["ground_ip"]

        self.source_system_id = self.config[
            "source_system_id"
        ]

        self.source_component_id = self.config[
            "source_component_id"
        ]

        self.heartbeat_rate_hz = float(
            self.config.get("heartbeat_rate_hz", 1)
        )

        if (
            not math.isfinite(self.heartbeat_rate_hz)
            or self.heartbeat_rate_hz <= 0
        ):
            raise ValueError(
                "heartbeat_rate_hz must be positive"
            )

        self.heartbeat_interval_ns = int(
            1_000_000_000 / self.heartbeat_rate_hz
        )

        if self.heartbeat_interval_ns < 1:
            raise ValueError(
                "Heartbeat interval is too short"
            )

        self.clients: dict[str, MAVLinkClient] = {}

        self.selector = None

        self._next_heartbeat_ns = None

        self._create_clients()

    def _create_clients(self):
        """根据配置创建独立通信客户端。"""

        names = set()
        system_ids = set()
        local_ports = set()
        remote_addresses = set()

        for vehicle in self.config["vehicles"]:

            if not vehicle.get("enabled", True):
                continue

            name = vehicle["name"]
            sys_id = vehicle["sys_id"]
            comp_id = vehicle["comp_id"]
            local_port = vehicle["local_port"]
            remote_port = vehicle["remote_port"]

            remote_address = (
                vehicle["ip"],
                remote_port,
            )

            # 检查配置冲突
            if name in names:
                raise ValueError(
                    f"Duplicate vehicle name: {name}"
                )

            if sys_id in system_ids:
                raise ValueError(
                    f"Duplicate SYS_ID: {sys_id}"
                )

            if local_port in local_ports:
                raise ValueError(
                    f"Duplicate local port: {local_port}"
                )

            if remote_address in remote_addresses:
                raise ValueError(
                    f"Duplicate remote address: "
                    f"{remote_address}"
                )

            if not 1 <= sys_id <= 255:
                raise ValueError(
                    f"Invalid SYS_ID: {sys_id}"
                )

            if not 1 <= comp_id <= 255:
                raise ValueError(
                    f"Invalid COMP_ID: {comp_id}"
                )

            if not 1 <= local_port <= 65535:
                raise ValueError(
                    f"Invalid local port: {local_port}"
                )

            if not 1 <= remote_port <= 65535:
                raise ValueError(
                    f"Invalid remote port: {remote_port}"
                )

            if sys_id == self.source_system_id:
                raise ValueError(
                    f"SYS_ID conflicts with ground station: "
                    f"{sys_id}"
                )

            names.add(name)
            system_ids.add(sys_id)
            local_ports.add(local_port)
            remote_addresses.add(remote_address)

            client = MAVLinkClient(
                vehicle_config=vehicle,
                ground_ip=self.ground_ip,
                source_system_id=self.source_system_id,
                source_component_id=self.source_component_id,
            )

            self.clients[name] = client

        if not self.clients:
            raise ValueError(
                "No enabled vehicles in configuration"
            )

    @property
    def vehicle_count(self) -> int:
        """已配置且启用的无人机数量。"""

        return len(self.clients)

    @property
    def vehicle_names(self) -> list[str]:
        """所有已启用的无人机名称。"""

        return list(self.clients.keys())

    @property
    def is_open(self) -> bool:
        """通信管理器是否已经启动。"""

        return self.selector is not None

    def get_client(self, name: str) -> MAVLinkClient:
        """根据无人机名称获取通信客户端。"""

        return self.clients[name]

    def open(self):
        """启动所有无人机的通信 Socket。"""

        if self.is_open:
            return

        selector = selectors.DefaultSelector()

        try:
            for client in self.clients.values():

                client.open()

                selector.register(
                    client.sock,
                    selectors.EVENT_READ,
                    data=client,
                )

        except Exception:

            selector.close()

            for client in self.clients.values():
                client.close()

            raise

        self.selector = selector

        self._next_heartbeat_ns = time.monotonic_ns()

    def close(self):
        """关闭所有通信资源。"""

        if self.selector is not None:

            self.selector.close()

            self.selector = None

        for client in self.clients.values():
            client.close()

        self._next_heartbeat_ns = None

    def _send_heartbeats_if_due(self, now_ns: int):
        """按照指定频率向所有飞机发送心跳。"""

        if now_ns < self._next_heartbeat_ns:
            return

        for client in self.clients.values():
            client.send_heartbeat()

        self._next_heartbeat_ns = (
            now_ns + self.heartbeat_interval_ns
        )

    def poll(
        self,
        timeout: float = 0.01,
    ) -> list[ReceivedMessage]:
        """
        执行一次非阻塞通信调度。

        返回本轮所有无人机收到的有效 MAVLink 消息。
        """

        if not self.is_open:
            raise RuntimeError(
                "FleetManager is not open"
            )

        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError(
                "timeout must be finite and non-negative"
            )

        now_ns = time.monotonic_ns()

        self._send_heartbeats_if_due(now_ns)

        # 避免等待 Socket 时错过下一次心跳调度
        heartbeat_wait = max(
            0.0,
            (
                self._next_heartbeat_ns
                - time.monotonic_ns()
            ) / 1_000_000_000,
        )

        wait_time = min(
            timeout,
            heartbeat_wait,
        )

        events = self.selector.select(
            timeout=wait_time
        )

        messages = []

        for key, mask in events:

            client = key.data

            # 每个就绪客户端每轮读取一个数据报，
            # 避免单架飞机长期占用事件循环。
            messages.extend(
                client.receive()
            )

        self._send_heartbeats_if_due(
            time.monotonic_ns()
        )

        return messages

    def get_statistics(self) -> dict:
        """获取所有无人机的通信统计。"""

        return {
            name: client.get_statistics()
            for name, client in self.clients.items()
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
