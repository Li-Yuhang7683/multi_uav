"""
Offboard 导航启动许可联锁。

默认拒绝飞行控制。
仅负责启动许可判断，不执行飞行控制。
"""

from dataclasses import dataclass


@dataclass(frozen=True)
class AuthorizationInputs:

    manual_authorized: bool = False

    bounds_verified: bool = False

    data_ready: bool = False

    position_in_bounds: bool = False

    armed: bool | None = None

    airborne: bool | None = None

    offboard: bool | None = None

    heading_valid: bool | None = None

    reset_monitor_verified: bool = False

    handover_verified: bool = False

    stable_hover: bool = False


@dataclass(frozen=True)
class AuthorizationResult:

    authorized: bool

    reasons: tuple[str, ...]


class FlightAuthorization:

    def check_start(
        self,
        inputs: AuthorizationInputs,
    ) -> AuthorizationResult:

        checks = (
            (
                inputs.manual_authorized is True,
                "MANUAL_AUTHORIZATION_REQUIRED",
            ),
            (
                inputs.bounds_verified is True,
                "FLIGHT_BOUNDS_UNVERIFIED",
            ),
            (
                inputs.data_ready is True,
                "STATE_NOT_READY",
            ),
            (
                inputs.position_in_bounds is True,
                "POSITION_OUT_OF_BOUNDS",
            ),
            (
                inputs.armed is True,
                "VEHICLE_NOT_ARMED",
            ),
            (
                inputs.airborne is True,
                "VEHICLE_NOT_AIRBORNE",
            ),
            (
                inputs.offboard is False,
                "INITIAL_MODE_INVALID",
            ),
            (
                inputs.heading_valid is True,
                "HEADING_NOT_VERIFIED",
            ),
            (
                inputs.reset_monitor_verified is True,
                "RESET_MONITOR_UNVERIFIED",
            ),
            (
                inputs.handover_verified is True,
                "FAILSAFE_HANDOVER_UNVERIFIED",
            ),
            (
                inputs.stable_hover is True,
                "STABLE_HOVER_REQUIRED",
            ),
        )

        reasons = tuple(
            reason
            for passed, reason in checks
            if not passed
        )

        return AuthorizationResult(
            authorized=not reasons,
            reasons=reasons,
        )
