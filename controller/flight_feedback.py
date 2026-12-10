"""PX4 真实飞行状态解析，不发送控制指令。"""

from dataclasses import dataclass

from pymavlink.dialects.v20 import common as mav
from state.vehicle_state import VehicleState


PX4_MAIN_MODES = {
    1: "MANUAL",
    2: "ALTCTL",
    3: "POSCTL",
    4: "AUTO",
    5: "ACRO",
    6: "OFFBOARD",
    7: "STABILIZED",
}


@dataclass(frozen=True)
class FlightFeedback:

    armed: bool | None
    airborne: bool | None
    offboard: bool | None

    main_mode: int | None
    sub_mode: int | None
    mode_name: str

    heartbeat_fresh: bool
    landed_state_fresh: bool


def read_flight_feedback(
    state: VehicleState,
    now_ns: int,
) -> FlightFeedback:

    flight = state.flight

    heartbeat_fresh = (
        flight.heartbeat_timestamp.is_fresh(
            3000.0, now_ns
        )
    )

    landed_fresh = (
        flight.landed_timestamp.is_fresh(
            3000.0, now_ns
        )
    )

    armed = None
    airborne = None
    offboard = None

    main_mode = None
    sub_mode = None
    mode_name = "UNKNOWN"

    if heartbeat_fresh:

        armed = flight.armed

        if (
            flight.base_mode is not None
            and flight.custom_mode is not None
            and flight.base_mode
            & mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
        ):

            main_mode = (
                flight.custom_mode >> 16
            ) & 0xFF

            sub_mode = (
                flight.custom_mode >> 24
            ) & 0xFF

            mode_name = PX4_MAIN_MODES.get(
                main_mode,
                f"MODE_{main_mode}",
            )

            offboard = main_mode == 6

    if landed_fresh:

        if (
            flight.landed_state
            == mav.MAV_LANDED_STATE_IN_AIR
        ):
            airborne = True

        elif (
            flight.landed_state
            == mav.MAV_LANDED_STATE_ON_GROUND
        ):
            airborne = False

    return FlightFeedback(
        armed=armed,
        airborne=airborne,
        offboard=offboard,
        main_mode=main_mode,
        sub_mode=sub_mode,
        mode_name=mode_name,
        heartbeat_fresh=heartbeat_fresh,
        landed_state_fresh=landed_fresh,
    )
