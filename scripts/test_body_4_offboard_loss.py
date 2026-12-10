"""Disarmed-only Offboard handover test."""

import argparse
import math
import tempfile
import time
from pathlib import Path

from communication.fleet_manager import FleetManager

from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager

from safety.safety_monitor import SafetyMonitor
from controller.flight_feedback import read_flight_feedback

from scripts.run_body_4 import (
    NAME,
    make_single_config,
    load_flight_bounds,
    wait_ready,
)


def main():

    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--execute-bench",
        action="store_true",
    )
    args = parser.parse_args()

    if not args.execute_bench:
        print("Bench transmission disabled")
        return

    bounds, verified = load_flight_bounds()

    if verified is not True:
        raise RuntimeError("Flight bounds unverified")

    with tempfile.TemporaryDirectory() as tmp:

        config_path = Path(tmp) / "vehicles.json"
        make_single_config(config_path)

        fleet = FleetManager(str(config_path))
        client = fleet.get_client(NAME)

        if (
            client.local_address != ("192.168.31.23", 14551)
            or client.remote_address != ("192.168.31.216", 14550)
            or client.target_system_id != 4
            or client.target_component_id != 1
        ):
            raise RuntimeError("Unexpected body_4 endpoint")

        world_manager = WorldStateManager(
            StateManager(fleet),
            "config/transforms.json",
        )

        monitor = SafetyMonitor()

        try:

            fleet.open()

            state, feedback, now_ns = wait_ready(
                fleet,
                world_manager,
                monitor,
            )

            if feedback.main_mode != 3:
                raise RuntimeError("Position mode required")

            hold_local = state.local.position
            start_world = state.world.position

            reset_counter = state.reset.odometry_reset_counter

            phase = "PRESTREAM"
            phase_started = time.monotonic()

            next_tx = 0.0
            last_tx = None
            sent = 0

            print("\n========== DISARMED BENCH TEST ==========")
            print("Vehicle:", NAME)
            print("Armed:", feedback.armed)
            print("Hold local:", hold_local)
            print("Start world:", start_world)
            print("Reset counter:", reset_counter)
            print("Flight authorization: DISABLED")
            print("[PHASE] PRESTREAM")

            while True:

                messages = fleet.poll(timeout=0.005)
                world_manager.update_many(messages)

                now_ns = time.monotonic_ns()
                now = time.monotonic()

                state = world_manager.get_state(NAME)
                feedback = read_flight_feedback(state, now_ns)

                # 1. Disarmed-only interlock
                if (
                    feedback.armed is not False
                    or feedback.airborne is not False
                    or not feedback.heartbeat_fresh
                    or not feedback.landed_state_fresh
                ):
                    raise RuntimeError("Ground interlock violated")

                # 2. Coordinate and reset interlocks
                if not world_manager.is_active(NAME):
                    raise RuntimeError("World transform invalidated")

                if state.reset.odometry_reset_counter != reset_counter:
                    raise RuntimeError("Estimator reset detected")

                check = monitor.check_state(state, now_ns)

                if not check.ready:
                    raise RuntimeError(
                        "Unsafe state: " + "|".join(check.reasons)
                    )

                # 3. Horizontal flight bounds
                # Ground height is intentionally not checked
                # against the airborne minimum height.
                p = state.world.position
                lo = bounds.safe_minimum
                hi = bounds.safe_maximum

                if not (
                    lo.x <= p.x <= hi.x
                    and lo.y <= p.y <= hi.y
                ):
                    raise RuntimeError("Outside horizontal bounds")

                # 4. Stationary ground test only
                displacement = math.dist(
                    p.as_tuple(),
                    start_world.as_tuple(),
                )

                if (
                    displacement > 0.05
                    or state.world.velocity.norm() > 0.05
                ):
                    raise RuntimeError("Unexpected vehicle movement")

                # 5. Offboard handover state machine
                if phase == "PRESTREAM":

                    if feedback.main_mode != 3:
                        raise RuntimeError("Unexpected initial mode")

                    if now - phase_started >= 2.0 and sent >= 40:

                        phase = "WAIT_OFFBOARD"
                        phase_started = now

                        print("[PASS] Prestream completed")
                        print("[ACTION] Switch to Offboard")

                elif phase == "WAIT_OFFBOARD":

                    if feedback.offboard is True:

                        phase = "OFFBOARD_HOLD"
                        phase_started = now

                        print("[PASS] Offboard entered")
                        print("[ACTION] Stop setpoint stream")
                        print("[INFO] Do not move RC mode switch")

                    elif feedback.main_mode != 3:

                        raise RuntimeError("Unexpected flight mode")

                    elif now - phase_started > 15.0:

                        raise RuntimeError("Offboard entry timeout")

                elif phase == "OFFBOARD_HOLD":

                    elapsed = now - phase_started

                    if feedback.offboard is False:

                        print("Exit mode:", feedback.mode_name)
                        print(f"Observed exit delay: {elapsed:.3f} s")

                        if feedback.main_mode != 3:
                            raise RuntimeError(
                                "Unexpected fallback mode"
                            )

                        print("[PASS] Offboard exited after stream loss")
                        print("[PASS] Position mode observed")
                        print("[PASS] Vehicle remained disarmed")
                        return

                    if elapsed > 8.0:
                        raise RuntimeError(
                            "Offboard loss test timeout; "
                            "switch RC to Position"
                        )

                    time.sleep(0.001)
                    continue

                # Stop transmission immediately after
                # confirming entry into Offboard.
                if phase == "OFFBOARD_HOLD":
                    continue

                # 6. Fixed position at 20 Hz
                if last_tx is not None and now - last_tx > 0.2:
                    raise RuntimeError("Setpoint stream gap exceeded")

                if now >= next_tx:

                    if not client.send_local_position_target(
                        *hold_local.as_tuple()
                    ):
                        raise RuntimeError("Setpoint transmission failed")

                    sent += 1
                    last_tx = now
                    next_tx = now + 0.05

                time.sleep(0.001)

        finally:

            fleet.close()
            print("[STOP] Position transmission stopped")


if __name__ == "__main__":
    main()
