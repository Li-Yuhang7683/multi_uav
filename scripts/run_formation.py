"""Live formation preview. Flight control is disabled."""

import argparse
import math
import select
import sys
import time

from pymavlink.dialects.v20 import common as mav

from communication.fleet_manager import FleetManager
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.yaw_state import read_yaw_feedback

from safety.safety_monitor import SafetyMonitor
from safety.target_guard import TargetGuard

from controller.flight_feedback import read_flight_feedback

from formation.leader_follower import LeaderFollowerController

from scripts.run_uav_waypoints import (
    load_transform,
    load_flight_bounds,
)


ENDPOINTS = {
    "body_4": ("192.168.31.216", 14551, 4),
    "body_5": ("192.168.31.207", 14552, 5),
}


def parse_args():

    parser = argparse.ArgumentParser()

    parser.add_argument("--leader", default="body_4")
    parser.add_argument("--follower", default="body_5")

    parser.add_argument("--offset-x", type=float, default=0.0)
    parser.add_argument("--offset-y", type=float, default=-0.50)
    parser.add_argument("--offset-z", type=float, default=0.0)

    parser.add_argument(
        "--offset-yaw-deg",
        type=float,
        default=0.0,
    )

    return parser.parse_args()


def fmt(v):
    return f"({v.x:+.3f}, {v.y:+.3f}, {v.z:+.3f})"



def update_with_diagnostics(world, messages):

    for received in messages:

        name = received.vehicle_name
        msg = received.message
        msg_type = msg.get_type()

        state = world.get_state(name)

        was_active = world.is_active(name)

        reset_before = state.reset.odometry_reset_counter

        key = (name, msg_type)

        previous_timestamp = getattr(
            world.state_manager,
            "_last_source_time",
            {},
        ).get(key)

        stats_before = world.stats.copy()

        world.update(received)

        if was_active and not world.is_active(name):

            state = world.get_state(name)

            changes = dict(world.stats - stats_before)

            print("\\n========== TRANSFORM FAULT ==========")
            print("Vehicle:", name)
            print("Trigger message:", msg_type)
            print("Reason:", changes)
            print("Reset before:", reset_before)
            print("Reset after:", state.reset.odometry_reset_counter)

            print(
                "Previous source timestamp:",
                previous_timestamp,
            )

            print(
                "Current time_boot_ms:",
                getattr(msg, "time_boot_ms", None),
            )

            print(
                "Current time_usec:",
                getattr(msg, "time_usec", None),
            )

            print(
                "Reset age (ms):",
                state.reset.timestamp.age_ms(
                    received.receive_time_ns
                ),
            )

            print("MAVLink sequence:", msg.get_seq())
            print("State statistics:", dict(world.state_manager.stats))
            print("====================================", flush=True)



def main():

    args = parse_args()

    names = (args.leader, args.follower)

    if set(names) != set(ENDPOINTS):
        raise RuntimeError("Invalid formation members")

    controller = LeaderFollowerController(
        offset_x=args.offset_x,
        offset_y=args.offset_y,
        offset_z=args.offset_z,
        offset_yaw_deg=args.offset_yaw_deg,
    )

    fleet = FleetManager("config/vehicles.json")

    if set(fleet.vehicle_names) != set(names):
        raise RuntimeError("Unexpected fleet members")

    for name in names:

        client = fleet.get_client(name)
        ip, port, sys_id = ENDPOINTS[name]

        if (
            client.local_address != ("192.168.31.23", port)
            or client.remote_address != (ip, 14550)
            or client.target_system_id != sys_id
            or client.target_component_id != 1
        ):
            raise RuntimeError(f"{name}: endpoint mismatch")

    transforms = {
        name: load_transform(name)
        for name in names
    }

    world = WorldStateManager(
        StateManager(fleet),
        "config/transforms.json",
    )

    monitor = SafetyMonitor()

    bounds, verified = load_flight_bounds()
    guard = TargetGuard(bounds)

    if verified is not True:
        raise RuntimeError("Flight bounds unverified")

    requested = set()
    acknowledged = set()
    activated = set()

    print("========== FORMATION PREVIEW ==========")
    print("Leader:", args.leader)
    print("Follower:", args.follower)
    print("Position transmission: DISABLED")

    try:

        fleet.open()

        deadline = time.monotonic() + 15.0

        # Initialize both vehicles while disarmed.
        while time.monotonic() < deadline:

            messages = fleet.poll(timeout=0.005)
            update_with_diagnostics(world, messages)

            now_ns = time.monotonic_ns()

            for received in messages:

                msg = received.message
                name = received.vehicle_name

                if (
                    name in requested
                    and msg.get_type() == "COMMAND_ACK"
                    and msg.command == mav.MAV_CMD_SET_MESSAGE_INTERVAL
                ):

                    client = fleet.get_client(name)

                    if (
                        getattr(msg, "target_system", 0)
                        in (0, client.source_system_id)
                        and getattr(msg, "target_component", 0)
                        in (0, client.source_component_id)
                    ):

                        if msg.result != mav.MAV_RESULT_ACCEPTED:
                            raise RuntimeError(
                                f"{name}: interval request rejected"
                            )

                        acknowledged.add(name)

            ready = set()

            for name in names:

                state = world.get_state(name)
                fb = read_flight_feedback(state, now_ns)

                if fb.armed is True:
                    raise RuntimeError(f"{name}: vehicle armed")

                if not (
                    fb.armed is False
                    and fb.airborne is False
                    and fb.offboard is False
                    and fb.heartbeat_fresh
                    and fb.landed_state_fresh
                ):
                    continue

                if name not in requested:

                    client = fleet.get_client(name)

                    if not client.set_message_interval(
                        mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,
                        5.0,
                    ):
                        raise RuntimeError("Interval request failed")

                    requested.add(name)
                    print(f"[TX] {name}: ESTIMATOR_STATUS 5 Hz")

                if name not in acknowledged:
                    continue

                if name not in activated:

                    try:
                        world.activate(name, now_ns=now_ns)
                    except RuntimeError:
                        continue

                    activated.add(name)

                    print(f"[PASS] {name}: transform activated")

                if not world.is_active(name):
                    raise RuntimeError(f"{name}: transform lost")

                if not monitor.check_state(state, now_ns).ready:
                    continue

                try:
                    read_yaw_feedback(
                        state,
                        transforms[name],
                        now_ns=now_ns,
                    )
                except (RuntimeError, ValueError):
                    continue

                ready.add(name)

            if ready == set(names):
                break

        else:
            raise RuntimeError("Fleet initialization timeout")

        print("[PASS] Both vehicles ready")

        print("\nCommands:")
        print("  set X Y Z YAW_DEG")
        print("  status")
        print("  quit")
        print("Example: set 0 -0.50 0.20 90\n")

        next_report = 0.0

        while True:

            messages = fleet.poll(timeout=0.005)
            update_with_diagnostics(world, messages)

            now_ns = time.monotonic_ns()

            states = {}
            yaws = {}
            reasons = []

            for name in names:

                state = world.get_state(name)
                fb = read_flight_feedback(state, now_ns)

                if fb.armed is True:
                    raise RuntimeError(f"{name}: vehicle armed")

                if not world.is_active(name):
                    raise RuntimeError(f"{name}: transform invalidated")

                if not (
                    fb.armed is False
                    and fb.airborne is False
                    and fb.offboard is False
                    and fb.heartbeat_fresh
                    and fb.landed_state_fresh
                ):
                    reasons.append(f"{name}: invalid ground state")
                    continue

                check = monitor.check_state(state, now_ns)

                if not check.ready:
                    reasons.extend(
                        f"{name}: {r}" for r in check.reasons
                    )
                    continue

                try:
                    yaw = read_yaw_feedback(
                        state,
                        transforms[name],
                        now_ns=now_ns,
                    )
                except (RuntimeError, ValueError) as exc:
                    reasons.append(f"{name}: {exc}")
                    continue

                states[name] = state

                yaws[name] = math.radians(
                    yaw.world_yaw_deg
                )

            # Non-blocking terminal command input.
            if select.select([sys.stdin], [], [], 0)[0]:

                line = sys.stdin.readline()

                if not line:
                    break

                parts = line.strip().split()

                if parts:

                    if parts[0] == "quit":
                        break

                    elif parts[0] == "status":
                        next_report = 0.0

                    elif parts[0] == "set" and len(parts) == 5:

                        try:
                            controller.set_offset(
                                *map(float, parts[1:])
                            )

                            print("[ACK] Formation command accepted")
                            print("[PASS] Relative XYZ + Yaw updated")
                            next_report = 0.0

                        except ValueError as exc:
                            print("[REJECTED]", exc)
                            print("formation> ", end="", flush=True)

                    else:
                        print("Usage: set X Y Z YAW_DEG | status | quit")
                        print("formation> ", end="", flush=True)

            if time.monotonic() < next_report:
                continue

            next_report = float("inf")

            if reasons:
                print("[NOT READY]", "|".join(reasons))
                print("formation> ", end="", flush=True)
                continue

            leader = states[args.leader]
            follower = states[args.follower]

            p4 = leader.world.position
            p5 = follower.world.position

            yaw4 = yaws[args.leader]
            yaw5 = yaws[args.follower]

            target = controller.compute_target(p4, yaw4)

            relative = controller.relative_position(
                p4, yaw4, p5
            )

            relative_yaw = controller.relative_yaw(
                yaw4, yaw5
            )

            error = controller.formation_error(
                p4, yaw4, p5, yaw5
            )

            offset = controller.get_offset()

            target_check = guard.check_target(
                target.position,
                frame="WORLD_FLU",
            )

            distance = math.dist(
                p4.as_tuple(),
                p5.as_tuple(),
            )

            target_local = transforms[
                args.follower
            ].world_to_local_position(target.position)

            print(
                "\n"
                f"Leader:   {fmt(p4)} "
                f"Yaw={math.degrees(yaw4):+.2f} deg\n"

                f"Follower: {fmt(p5)} "
                f"Yaw={math.degrees(yaw5):+.2f} deg\n"

                f"Offset:   "
                f"({offset.x:+.3f}, {offset.y:+.3f}, "
                f"{offset.z:+.3f}) "
                f"dYaw={math.degrees(offset.yaw_rad):+.2f} deg\n"

                f"Target WORLD: {fmt(target.position)} "
                f"Yaw={math.degrees(target.yaw_rad):+.2f} deg\n"

                f"Target PX4:   {fmt(target_local)}\n"

                f"Relative: {fmt(relative)} "
                f"dYaw={math.degrees(relative_yaw):+.2f} deg\n"

                f"Error:    {fmt(error.position)} "
                f"dYaw={math.degrees(error.yaw_rad):+.2f} deg\n"

                f"Distance={distance:.3f} m | "
                f"ErrorNorm={error.position.norm():.3f} m | "
                f"TargetInBounds={target_check.accepted}",
                flush=True,
            )

            print("formation> ", end="", flush=True)

    except KeyboardInterrupt:
        print("\n[STOP] User interrupted")

    finally:

        for name in names:
            client = fleet.get_client(name)

            print(
                name,
                "Position targets sent:",
                client.stats["TX_LOCAL_POSITION_TARGET"],
            )

        fleet.close()

        print("[STOP] Formation preview stopped")


if __name__ == "__main__":
    main()
