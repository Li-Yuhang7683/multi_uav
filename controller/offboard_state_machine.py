"""
PX4 Offboard 控制状态机。

仅管理控制阶段及状态转换。
不发送 MAVLink 指令，不自动解锁或切换模式。
"""

import math
import time

from enum import Enum
from dataclasses import dataclass


class OffboardPhase(str, Enum):

    IDLE = "IDLE"

    PRESTREAM = "PRESTREAM"

    WAIT_OFFBOARD = "WAIT_OFFBOARD"

    HOLD = "HOLD"

    NAVIGATING = "NAVIGATING"

    ABORTED = "ABORTED"


@dataclass(frozen=True)
class OffboardInputs:

    data_ready: bool = False

    flight_authorized: bool = False

    armed: bool = False

    airborne: bool = False

    offboard: bool = False

    prestream_confirmed: bool = False

    navigate_requested: bool = False

    target_reached: bool = False

    tx_ok: bool = True

    stop_requested: bool = False

    # Only the captured follower holding an already transmitted terminal
    # thrust may remain in HOLD when PX4 reports ON_GROUND while armed.
    terminal_thrust_hold: bool = False


class OffboardStateMachine:

    def __init__(
        self,
        prestream_timeout_s: float = 5.0,
        mode_timeout_s: float = 5.0,
    ):

        for value in (
            prestream_timeout_s,
            mode_timeout_s,
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError("Invalid timeout")

        self.prestream_timeout_s = prestream_timeout_s

        self.mode_timeout_s = mode_timeout_s

        self.phase = OffboardPhase.IDLE

        self.reason = ""

        self.phase_started_s = None

    def _transition(
        self,
        phase: OffboardPhase,
        now_s: float,
        reason: str = "",
    ):

        self.phase = phase
        self.phase_started_s = now_s
        self.reason = reason

        return self.phase

    def abort(
        self,
        reason: str,
        now_s: float | None = None,
    ):

        if now_s is None:
            now_s = time.monotonic()

        if self.phase == OffboardPhase.ABORTED:
            return self.phase

        return self._transition(
            OffboardPhase.ABORTED,
            now_s,
            reason,
        )

    def start(
        self,
        inputs: OffboardInputs,
        now_s: float | None = None,
    ):

        if now_s is None:
            now_s = time.monotonic()

        if self.phase != OffboardPhase.IDLE:
            raise RuntimeError("Controller is not idle")

        # 第一版只允许从人工稳定悬停状态接管
        if not (
            inputs.data_ready
            and inputs.flight_authorized
            and inputs.armed
            and inputs.airborne
            and inputs.tx_ok
            and not inputs.offboard
            and not inputs.stop_requested
        ):
            raise RuntimeError(
                "Offboard start conditions not satisfied"
            )

        return self._transition(
            OffboardPhase.PRESTREAM,
            now_s,
        )

    def update(
        self,
        inputs: OffboardInputs,
        now_s: float | None = None,
    ):

        if now_s is None:
            now_s = time.monotonic()

        if self.phase in (
            OffboardPhase.IDLE,
            OffboardPhase.ABORTED,
        ):
            return self.phase

        # A fresh ground report can occur under mechanical support. This
        # exception cannot authorize entry, navigation or a mode change.
        supported_hold = (
            inputs.terminal_thrust_hold is True
            and self.phase == OffboardPhase.HOLD
            and inputs.airborne is False
            and inputs.offboard is True
            and not inputs.navigate_requested
        )
        # 所有运行阶段共用的异常检查
        failures = (
            (inputs.stop_requested, "OPERATOR_STOP"),
            (not inputs.flight_authorized, "AUTHORIZATION_LOST"),
            (not inputs.data_ready, "STATE_NOT_READY"),
            (not inputs.tx_ok, "TX_FAILED"),
            (not inputs.armed, "VEHICLE_DISARMED"),
            (not inputs.airborne and not supported_hold, "NOT_AIRBORNE"),
        )

        for failed, reason in failures:

            if failed:
                return self.abort(reason, now_s)

        elapsed = now_s - self.phase_started_s

        if elapsed < 0:
            return self.abort("CLOCK_BACKWARD", now_s)

        # 1. 预发送阶段
        if self.phase == OffboardPhase.PRESTREAM:

            if inputs.offboard:
                return self.abort(
                    "UNEXPECTED_OFFBOARD",
                    now_s,
                )

            if elapsed > self.prestream_timeout_s:
                return self.abort(
                    "PRESTREAM_TIMEOUT",
                    now_s,
                )

            if inputs.prestream_confirmed:

                return self._transition(
                    OffboardPhase.WAIT_OFFBOARD,
                    now_s,
                )

        # 2. 等待人工切换 Offboard
        elif self.phase == OffboardPhase.WAIT_OFFBOARD:

            if not inputs.prestream_confirmed:
                return self.abort(
                    "PRESTREAM_LOST",
                    now_s,
                )

            if elapsed > self.mode_timeout_s:
                return self.abort(
                    "OFFBOARD_MODE_TIMEOUT",
                    now_s,
                )

            if inputs.offboard:

                return self._transition(
                    OffboardPhase.HOLD,
                    now_s,
                )

        # 3. 保持或导航阶段
        elif self.phase in (
            OffboardPhase.HOLD,
            OffboardPhase.NAVIGATING,
        ):

            if not inputs.offboard:
                return self.abort(
                    "OFFBOARD_MODE_LOST",
                    now_s,
                )

            if not inputs.prestream_confirmed:
                return self.abort(
                    "SETPOINT_STREAM_LOST",
                    now_s,
                )

            if self.phase == OffboardPhase.HOLD:

                if inputs.navigate_requested:

                    return self._transition(
                        OffboardPhase.NAVIGATING,
                        now_s,
                    )

            elif inputs.target_reached:

                return self._transition(
                    OffboardPhase.HOLD,
                    now_s,
                )

        return self.phase
