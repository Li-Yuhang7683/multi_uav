"""
Offboard 位置目标发送调度模块。

负责：
1. 固定周期位置目标发送
2. 预发送时间及次数统计
3. 发送间隔超时检测
4. 发送失败锁定

不负责坐标转换、模式切换、解锁及飞行许可。
"""

import math
import time

from typing import Callable

from state.vehicle_state import Vector3


class SetpointStreamer:

    def __init__(
        self,
        sender: Callable[..., bool],
        frequency_hz: float = 20.0,
        prestream_duration_s: float = 1.5,
        min_prestream_count: int = 30,
        max_gap_ms: float = 200.0,
    ):

        for value in (
            frequency_hz,
            prestream_duration_s,
            max_gap_ms,
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid timing config")

        if (
            type(min_prestream_count) is not int
            or min_prestream_count <= 0
        ):
            raise ValueError("Invalid prestream count")

        self.sender = sender

        self.period_ns = round(
            1_000_000_000 / frequency_hz
        )

        self.prestream_duration_ns = round(
            prestream_duration_s * 1_000_000_000
        )

        self.max_gap_ns = round(
            max_gap_ms * 1_000_000
        )

        self.min_prestream_count = min_prestream_count

        if not 0 < self.period_ns < self.max_gap_ns:
            raise ValueError("Invalid send period")

        self.running = False
        self.failed = False
        self.started = False

        self.reason = ""

        self.start_ns = None
        self.next_send_ns = None
        self.last_tick_ns = None
        self.first_send_ns = None
        self.last_send_ns = None

        self.sent_count = 0
        self.max_observed_gap_ns = 0

    def start(self, now_ns: int | None = None):

        if self.started or self.failed:
            raise RuntimeError(
                "Streamer cannot be restarted"
            )

        if now_ns is None:
            now_ns = time.monotonic_ns()

        self.started = True
        self.running = True

        self.start_ns = now_ns
        self.next_send_ns = now_ns
        self.last_tick_ns = now_ns

    def _fail(self, reason: str):

        self.failed = True
        self.running = False
        self.reason = reason

        return False

    def stop(self):

        self.running = False

        if not self.failed:
            self.reason = "STOPPED"

    def tick(
        self,
        target: Vector3,
        now_ns: int | None = None,
        *,
        yaw: float | None = None,
    ) -> bool:
        """
        非阻塞调度。

        True 表示本次成功发送。
        False 表示本次未发送或发生故障。
        通过 failed 和 reason 区分具体情况。
        """

        return self._tick(now_ns, target, yaw)

    def tick_unload(self, sender, thrust, *, now_ns):
        """Keep the same clock, send gap, TX count and failure latch across handoff."""
        return self._tick(now_ns, None, None, unload=(sender, thrust))

    def _tick(self, now_ns, target, yaw, *, unload=None):
        if not self.running or self.failed:
            return False

        if now_ns is None:
            now_ns = time.monotonic_ns()

        if now_ns < self.last_tick_ns:
            return self._fail("CLOCK_BACKWARD")

        self.last_tick_ns = now_ns

        if unload is None:
            if target is None or not target.is_finite():
                return self._fail("INVALID_TARGET")
            if yaw is not None and not (math.isfinite(yaw) and -math.pi <= yaw <= math.pi):
                return self._fail("INVALID_YAW_TARGET")

        reference_ns = (
            self.last_send_ns
            if self.last_send_ns is not None
            else self.start_ns
        )

        gap_ns = now_ns - reference_ns

        if gap_ns > self.max_gap_ns:
            return self._fail("SEND_GAP_TIMEOUT")

        # 尚未到发送时间
        if now_ns < self.next_send_ns:
            return False

        # 每次 tick 最多发送一条消息
        try:

            if unload is not None:
                sender, thrust = unload
                success = sender(thrust)
            elif yaw is None:
                success = self.sender(*target.as_tuple())
            else:
                success = self.sender(*target.as_tuple(), yaw=yaw)

        except (OSError, RuntimeError, ValueError):

            return self._fail("TX_EXCEPTION")

        if not success:
            return self._fail("TX_FAILED")

        if self.first_send_ns is None:

            self.first_send_ns = now_ns

        if self.last_send_ns is not None:

            self.max_observed_gap_ns = max(
                self.max_observed_gap_ns,
                now_ns - self.last_send_ns,
            )

        self.last_send_ns = now_ns
        self.sent_count += 1

        # 不集中补发已经错过的发送周期
        self.next_send_ns = (
            now_ns + self.period_ns
        )

        return True

    def prestream_confirmed(
        self,
        now_ns: int | None = None,
    ) -> bool:
        """
        检查本地预发送条件是否满足。

        不代表 PX4 已经确认收到全部目标消息。
        """

        if now_ns is None:
            now_ns = time.monotonic_ns()

        if (
            not self.running
            or self.failed
            or self.first_send_ns is None
            or self.last_send_ns is None
        ):
            return False

        duration_ns = (
            self.last_send_ns - self.first_send_ns
        )

        age_ns = now_ns - self.last_send_ns

        return (
            duration_ns >= self.prestream_duration_ns
            and self.sent_count >= self.min_prestream_count
            and 0 <= age_ns <= self.max_gap_ns
        )

    def get_statistics(self) -> dict:

        return {
            "running": self.running,
            "failed": self.failed,
            "reason": self.reason,
            "sent_count": self.sent_count,
            "max_gap_ms": (
                self.max_observed_gap_ns / 1_000_000
            ),
        }
