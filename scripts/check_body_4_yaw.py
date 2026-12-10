"""Ground-only real yaw feedback verification."""

import time
import tempfile

from pathlib import Path

from communication.fleet_manager import FleetManager
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.yaw_state import read_yaw_feedback

from safety.safety_monitor import SafetyMonitor
from controller.flight_feedback import read_flight_feedback

from scripts.run_body_4 import (
    make_single_config,
    wait_ready,
)

NAME = "body_4"

with tempfile.TemporaryDirectory() as tmp:

    config_path = Path(tmp) / "vehicles.json"
    make_single_config(config_path)

    fleet = FleetManager(str(config_path))

    state_manager = StateManager(fleet)

    world_manager = WorldStateManager(
        state_manager,
        "config/transforms.json",
    )

    monitor = SafetyMonitor()

    client = fleet.get_client(NAME)

    try:

        fleet.open()

        if (
            client.local_address != ("192.168.31.23", 14551)
            or client.remote_address != ("192.168.31.216", 14550)
            or client.target_system_id != 4
            or client.target_component_id != 1
        ):
            raise RuntimeError("Unexpected vehicle endpoint")

        state, feedback, now_ns = wait_ready(
            fleet,
            world_manager,
            monitor,
        )

        transform = world_manager.transforms[NAME]

        reset_baseline = state.reset.odometry_reset_counter

        print("========== REAL YAW CHECK ==========")
        print("Position transmission: DISABLED")
        print("Manually rotate the aircraft")
        print("Press Ctrl+C to stop")

        next_report = 0.0
        max_age_ms = 0.0

        while True:

            messages = fleet.poll(timeout=0.005)
            world_manager.update_many(messages)

            now_ns = time.monotonic_ns()

            state = world_manager.get_state(NAME)

            feedback = read_flight_feedback(
                state,
                now_ns=now_ns,
            )

            if not (
                feedback.heartbeat_fresh
                and feedback.landed_state_fresh
                and feedback.armed is False
                and feedback.airborne is False
                and feedback.offboard is False
            ):
                raise RuntimeError(
                    "Ground-only interlock triggered"
                )

            if not world_manager.is_active(NAME):
                raise RuntimeError("World transform invalidated")

            if state.reset.odometry_reset_counter != reset_baseline:
                raise RuntimeError("Estimator reset detected")

            safety = monitor.check_state(state, now_ns)

            if not safety.ready:
                raise RuntimeError("|".join(safety.reasons))

            yaw = read_yaw_feedback(
                state,
                transform,
                now_ns=now_ns,
            )

            max_age_ms = max(max_age_ms, yaw.age_ms)

            if time.monotonic() >= next_report:

                print(
                    f"PX4_Yaw={yaw.local_yaw_deg:+8.2f} deg | "
                    f"WORLD_Yaw={yaw.world_yaw_deg:+8.2f} deg | "
                    f"Age={yaw.age_ms:6.2f} ms | "
                    f"MaxAge={max_age_ms:6.2f} ms | "
                    f"Reset={state.reset.odometry_reset_counter}"
                )

                next_report = time.monotonic() + 0.5

            time.sleep(0.001)

    except KeyboardInterrupt:

        print("[STOP] Yaw observation finished")

    finally:

        print(
            "Position targets sent:",
            client.stats["TX_LOCAL_POSITION_TARGET"],
        )

        fleet.close()
