"""Waypoint navigation with fixed world-frame yaw control."""

import math
import time

from state.vehicle_state import Vector3
from controller.waypoint_navigator import WaypointNavigator
from controller.offboard_state_machine import OffboardPhase
from controller.yaw_arrival_detector import YawArrivalDetector

from planner.yaw_trajectory import YawTrajectory

from state.yaw_state import (
    wrap_angle,
    yaw_error,
    world_to_local_yaw,
    read_yaw_feedback,
)


class YawWaypointNavigator(WaypointNavigator):

    def __init__(
        self,
        vehicle_name,
        transform,
        target_guard,
        sender,
        *,
        target_yaw_rad,
        **kwargs,
    ):

        self.target_yaw_world = wrap_angle(target_yaw_rad)

        self.yaw_reference_world = None
        self.yaw_reference_local = None

        self.yaw_trajectory = None
        self.yaw_started_ns = None
        self.yaw_aligned = False

        self.yaw_arrival = YawArrivalDetector(
            self.target_yaw_world
        )

        self.yaw_sender = sender

        # Last successfully transmitted XYZ + Yaw.
        self.last_sent_setpoint = None

        # Reuse the original position streamer and FSM.
        super().__init__(
            vehicle_name=vehicle_name,
            transform=transform,
            target_guard=target_guard,
            sender=self._send_xyz_yaw,
            **kwargs,
        )

    def _send_xyz_yaw(self, x, y, z, *, yaw=None):

        command_yaw = (
            self.yaw_reference_local
            if yaw is None else yaw
        )

        if command_yaw is None:
            raise RuntimeError("Yaw reference unavailable")

        success = self.yaw_sender(
            x, y, z,
            yaw=command_yaw,
        )

        if success:
            self.last_sent_setpoint = (
                Vector3(x, y, z),
                command_yaw,
            )

        return success

    def _replay_last_setpoint(self, now_ns):

        if self.last_sent_setpoint is None:
            raise RuntimeError("NO_VALID_SETPOINT")

        position, yaw = self.last_sent_setpoint

        sent = self.streamer.tick(
            position,
            now_ns=now_ns,
            yaw=yaw,
        )

        if self.streamer.failed:
            raise RuntimeError(self.streamer.reason)

        return sent

    def start(
        self,
        state,
        target,
        *,
        flight_authorized=False,
        airborne=False,
        offboard=False,
        now_ns=None,
    ):

        if now_ns is None:
            now_ns = time.monotonic_ns()

        feedback = read_yaw_feedback(
            state,
            self.transform,
            now_ns=now_ns,
        )

        result = super().start(
            state=state,
            target=target,
            flight_authorized=flight_authorized,
            airborne=airborne,
            offboard=offboard,
            now_ns=now_ns,
        )

        # Hold actual initial heading during prestream.
        self.yaw_reference_world = feedback.world_yaw_rad

        self.yaw_reference_local = world_to_local_yaw(
            self.transform,
            self.yaw_reference_world,
        )

        print(
            "Initial yaw WORLD:",
            feedback.world_yaw_deg,
            "deg",
        )

        print(
            "Target yaw WORLD:",
            math.degrees(self.target_yaw_world),
            "deg",
        )

        return result

    def update(
        self,
        state,
        *,
        flight_authorized=False,
        airborne=False,
        offboard=False,
        navigate_requested=False,
        stop_requested=False,
        now_ns=None,
    ):

        if now_ns is None:
            now_ns = time.monotonic_ns()

        phase = self.fsm.phase

        if phase in (
            OffboardPhase.IDLE,
            OffboardPhase.ABORTED,
        ):
            return self._result()

        # Preserve original safety checks.
        reason = self._check_state(state, now_ns)

        if reason:
            return self._abort(reason, now_ns)

        if (
            state.reset.odometry_reset_counter
            != self.reset_counter
        ):
            return self._abort(
                "ESTIMATOR_RESET", now_ns
            )

        try:
            feedback = read_yaw_feedback(
                state,
                self.transform,
                now_ns=now_ns,
            )

            # Align yaw only after entering Offboard.
            if (
                phase == OffboardPhase.HOLD
                and not self.yaw_aligned
                and offboard is True
                and flight_authorized is True
                and airborne is True
                and state.flight.armed is True
                and not stop_requested
            ):

                displacement = math.dist(
                    state.world.position.as_tuple(),
                    self.hold_position.as_tuple(),
                )

                if displacement > 0.10:
                    return self._abort(
                        "YAW_ALIGN_POSITION_DRIFT",
                        now_ns,
                    )

                # Initialize yaw trajectory exactly once.
                if self.yaw_trajectory is None:

                    initial_error = abs(yaw_error(
                        self.yaw_reference_world,
                        feedback.world_yaw_rad,
                    ))

                    if initial_error > math.radians(10):
                        return self._abort(
                            "INITIAL_YAW_DRIFT",
                            now_ns,
                        )

                    self.yaw_trajectory = YawTrajectory(
                        self.yaw_reference_world,
                        self.target_yaw_world,
                    )

                    self.yaw_started_ns = now_ns

                    print(
                        "[PHASE] YAW_ALIGN | "
                        f"Duration={self.yaw_trajectory.duration:.3f}s"
                    )

                elapsed_s = (
                    now_ns - self.yaw_started_ns
                ) / 1e9

                sample = self.yaw_trajectory.sample(
                    elapsed_s
                )

                self.yaw_reference_world = sample.yaw_rad

                arrival = self.yaw_arrival.update(
                    state,
                    self.transform,
                    trajectory_finished=sample.finished,
                    now_ns=now_ns,
                )

                if (
                    elapsed_s
                    > self.yaw_trajectory.duration + 10.0
                    and not arrival.reached
                ):
                    return self._abort(
                        "YAW_ARRIVAL_TIMEOUT",
                        now_ns,
                    )

                if arrival.reached:

                    self.yaw_aligned = True
                    self.yaw_reference_world = (
                        self.target_yaw_world
                    )

                    print("[PASS] Target yaw reached")
                    print("[PASS] Yaw stable for one second")
                    print("[PASS] Position navigation unlocked")

            elif self.yaw_aligned:

                # Maintain fixed yaw throughout all legs.
                self.yaw_reference_world = (
                    self.target_yaw_world
                )

                tracking_error = abs(yaw_error(
                    self.target_yaw_world,
                    feedback.world_yaw_rad,
                ))

                if tracking_error > math.radians(15):
                    return self._abort(
                        "YAW_TRACKING_ERROR",
                        now_ns,
                    )

            self.yaw_reference_local = world_to_local_yaw(
                self.transform,
                self.yaw_reference_world,
            )

        except (RuntimeError, ValueError) as exc:

            return self._abort(
                "YAW_CONTROL:" + str(exc),
                now_ns,
            )

        # Block all position navigation until yaw is aligned.
        return super().update(
            state,
            flight_authorized=flight_authorized,
            airborne=airborne,
            offboard=offboard,
            navigate_requested=(
                navigate_requested
                and self.yaw_aligned
            ),
            stop_requested=stop_requested,
            now_ns=now_ns,
        )
