"""Sequential waypoint navigator built on PointNavigator."""

import time

from controller.point_navigator import PointNavigator
from controller.arrival_detector import ArrivalDetector
from controller.offboard_state_machine import OffboardPhase
from state.vehicle_state import Vector3


class WaypointNavigator(PointNavigator):

    def prepare_next_target(
        self,
        state,
        target: Vector3,
        *,
        flight_authorized=False,
        airborne=False,
        offboard=False,
        now_ns=None,
    ) -> bool:

        if now_ns is None:
            now_ns = time.monotonic_ns()

        # Only advance after completing the current leg.
        if (
            self.fsm.phase != OffboardPhase.HOLD
            or not self.completed
        ):
            raise RuntimeError("Previous waypoint not completed")

        # Preserve all flight interlocks.
        if not (
            flight_authorized is True
            and airborne is True
            and offboard is True
            and state.flight.armed is True
        ):
            raise RuntimeError("Waypoint authorization denied")

        reason = self._check_state(state, now_ns)

        if reason:
            raise RuntimeError(reason)

        if (
            state.reset.odometry_reset_counter
            != self.reset_counter
        ):
            raise RuntimeError("ESTIMATOR_RESET")

        if not self.streamer.running or self.streamer.failed:
            raise RuntimeError("Setpoint stream unavailable")

        # Validate the next target before changing state.
        check = self.target_guard.check_target(
            target,
            frame="WORLD_FLU",
        )

        if not check.accepted:
            raise ValueError("|".join(check.reasons))

        # Wait at the previous waypoint until sufficiently stable.
        position = state.world.position
        hold = self.hold_position

        error = Vector3(
            position.x - hold.x,
            position.y - hold.y,
            position.z - hold.z,
        )

        if (
            error.norm() > self.hold_error_limit_m
            or state.world.velocity.norm()
            > self.start_speed_limit_m_s
        ):
            return False

        arrival = ArrivalDetector(
            target,
            config=self.arrival_config,
        )

        # Prepare the next leg without restarting the FSM
        # or interrupting the setpoint stream.
        self.target = target
        self.arrival = arrival
        self.trajectory = None
        self.trajectory_started_ns = None
        self.completed = False

        return True
