"""Disarmed ground feedback inspection and optional static endpoint display.

No navigator, position sender, arming, mode change or flight authorization.
GCS heartbeat and telemetry interval requests are the only outgoing messages.
"""
import argparse
import json
import math
from pathlib import Path
import time

from pymavlink.dialects.v20 import common as mav
from communication.fleet_manager import FleetManager
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.yaw_state import read_yaw_feedback, yaw_error
from controller.flight_feedback import read_flight_feedback
from safety.safety_monitor import SafetyMonitor
from vehicles.legacy import migrate_legacy
from localization.models import MissionFrame
from localization.configuration import from_legacy_registry
from formation.relative_task import (
    RelativeTask, HorizontalOffset, RelativeWaypoint, RelativeWaypointTask,
)
from formation.relative_preview import IllustrativePose, illustrate, illustrate_waypoints

ROOT = Path(__file__).resolve().parents[1]
FRAME = "indoor-ground-review"
# Observation criteria only; not flight-approved limits.
POSITION_AGE_MS = 100.0
YAW_AGE_MS = 100.0
PAIR_SKEW_MS = 100.0


def validate_pair(names, leader, follower):
    if leader == follower or set(names) != {leader, follower} or len(names) != 2:
        raise ValueError("Select the two distinct enabled aircraft explicitly")


def snapshot(state, profile, transform, now_ns):
    if (state.name,state.sys_id,state.comp_id) != (profile.name,profile.sys_id,profile.comp_id):
        raise RuntimeError("IDENTITY_MISMATCH")
    f = read_flight_feedback(state,now_ns)
    if not (f.heartbeat_fresh and f.landed_state_fresh and f.armed is False
            and f.airborne is False and f.offboard is False):
        raise RuntimeError("GROUND_STATE_NOT_CONFIRMED")
    check = SafetyMonitor().check_state(state,now_ns)
    if not check.ready:
        raise RuntimeError("|".join(check.reasons))
    if not state.world.timestamp.is_fresh(POSITION_AGE_MS,now_ns):
        raise RuntimeError("GROUND_POSITION_STALE")
    yaw = read_yaw_feedback(state,transform,now_ns=now_ns,timeout_ms=YAW_AGE_MS)
    if abs(state.world.timestamp.receive_time_ns-yaw.receive_time_ns) > PAIR_SKEW_MS*1e6:
        raise RuntimeError("POSITION_YAW_RX_SKEW")
    return IllustrativePose(profile.vehicle_id,FRAME,state.world.position,yaw.world_yaw_rad)


def pair_snapshot(world, registry, leader, follower, now_ns):
    poses = []
    stamps = []
    for name in (leader,follower):
        if not world.is_active(name):
            raise RuntimeError(name+": TRANSFORM_INACTIVE")
        state = world.get_state(name)
        poses.append(snapshot(state,registry.get(name),world.transforms[name],now_ns))
        stamps.extend((state.world.timestamp.receive_time_ns,state.attitude.euler_timestamp.receive_time_ns))
    if max(stamps)-min(stamps) > PAIR_SKEW_MS*1e6:
        raise RuntimeError("PAIR_RX_SKEW")
    return tuple(poses)


def report(leader, follower, registry, world, now_ns, task=None, catalog=None):
    relative = leader.to_relative(follower.position_m)
    print("GROUND OBSERVATION ONLY | flight_authorized=False")
    for pose in (leader,follower):
        state = world.get_state(registry.get(pose.vehicle_id).name)
        print(pose.vehicle_id, "WORLD_XYZ=",pose.position_m.as_tuple(),
              "WORLD_YAW_DEG=",round(math.degrees(pose.yaw_rad),3),
              "position_age_ms=",round(state.world.timestamp.age_ms(now_ns),2),
              "yaw_age_ms=",round(state.attitude.euler_timestamp.age_ms(now_ns),2),
              "heading_valid=",state.estimator.heading_valid,
              "reset=",state.reset.odometry_reset_counter)
    print("FOLLOWER_RELATIVE_FLU_M:",relative.as_tuple())
    print("RELATIVE_YAW_DEG:",round(math.degrees(yaw_error(follower.yaw_rad,leader.yaw_rad)),3))
    if isinstance(task, RelativeWaypointTask):
        points = illustrate_waypoints(task, leader, follower, catalog, registry)
        print("STATIC RELATIVE WAYPOINT PREVIEW ONLY | clearance not checked")
        print("WAYPOINT_COUNT=", len(points))
        for point in points:
            print(f"P{point.index}", "RELATIVE_FLU_M=", point.relative_position_m.as_tuple(),
                  "WORLD_XYZ_M=", point.world_position_m.as_tuple(),
                  "RELATIVE_YAW_DEG=", task.waypoints[point.index-1].relative_yaw_deg,
                  "WORLD_YAW_DEG=", math.degrees(point.world_yaw_rad))
        print("[PASS] STATIC RELATIVE WAYPOINT PREVIEW")
    elif task is not None:
        print("STATIC ENDPOINT ILLUSTRATION ONLY | clearance not checked")
        for point in illustrate(task,leader,follower,catalog,registry):
            print(point.stage.value,point.relative_position_m.as_tuple(),
                  point.world_position_m.as_tuple(),math.degrees(point.world_yaw_rad))


def parse_task(argv=None):
    """Parse display-only declarations before any hardware connection."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--leader",required=True)
    parser.add_argument("--follower",required=True)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--preview",type=float,nargs=7,metavar="VALUE",
                       help="Legacy display only: yaw_deg upper_m first_forward first_left lower_m final_forward final_left")
    group.add_argument("--waypoint",type=float,nargs=4,action="append",
                       metavar=("X","Y","Z","YAW"),
                       help="Repeat for ordered static leader-relative FLU meters and yaw degrees")
    args = parser.parse_args(argv)
    task = None
    try:
        if args.waypoint is not None:
            task = RelativeWaypointTask(args.leader, args.follower, FRAME,
                                        tuple(RelativeWaypoint(*p) for p in args.waypoint))
        elif args.preview is not None:
            yaw,upper,fx,fy,lower,lx,ly = args.preview
            task = RelativeTask(args.leader,args.follower,FRAME,yaw,upper,
                                HorizontalOffset(fx,fy),lower,HorizontalOffset(lx,ly))
    except ValueError as exc:
        parser.error(str(exc))
    return args, task


def main():
    args, task = parse_task()
    fleet = FleetManager(str(ROOT/"config/vehicles.json"))
    validate_pair(fleet.vehicle_names,args.leader,args.follower)
    transforms = json.loads((ROOT/"config/transforms.json").read_text())
    if transforms["world_frame"] != "WORLD_FLU":
        raise ValueError("Expected WORLD_FLU")
    registry = migrate_legacy(fleet.config,transforms,environment="indoor_mocap")
    catalog = from_legacy_registry(registry,MissionFrame(
        FRAME,"indoor_mocap","WORLD_FLU","operator-confirmed-indoor-origin","SITE_RELATIVE"))
    if task is not None:
        task.validate_references(catalog, registry)
    manager = StateManager(fleet)
    world = WorldStateManager(manager,str(ROOT/"config/transforms.json"))
    for name in fleet.vehicle_names:
        if not world.has_calibration(name):
            raise RuntimeError(name+": CALIBRATION_UNAVAILABLE")
    requested = set()
    activated = set()
    last_reason = "WAITING"
    print("GROUND ONLY | no position setpoints, arming or mode commands")
    try:
        fleet.open()
        deadline = time.monotonic()+20
        next_report = 0.0
        while time.monotonic() < deadline:
            world.update_many(fleet.poll(.005))
            now_ns = time.monotonic_ns()
            for name in fleet.vehicle_names:
                state = world.get_state(name)
                feedback = read_flight_feedback(state,now_ns)
                if feedback.armed is True or feedback.airborne is True or feedback.offboard is True:
                    raise RuntimeError(name+": GROUND_INTERLOCK")
                if feedback.heartbeat_fresh and feedback.armed is False and name not in requested:
                    client = fleet.get_client(name)
                    for mid,hz in ((mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,5),
                                   (mav.MAVLINK_MSG_ID_ODOMETRY,20),
                                   (mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,5)):
                        if not client.set_message_interval(mid,hz):
                            raise RuntimeError(name+": TELEMETRY_REQUEST_TX_FAILED")
                    requested.add(name)
                if name in activated:
                    if not world.is_active(name):
                        raise RuntimeError(name+": TRANSFORM_INVALIDATED")
                elif (state.local.has_finite_position()
                      and state.position_fresh(timeout_ms=POSITION_AGE_MS,now_ns=now_ns)
                      and state.reset.odometry_reset_counter is not None
                      and state.reset.timestamp.is_fresh(3000,now_ns)):
                    world.activate(name,now_ns=now_ns)
                    activated.add(name)
            try:
                leader,follower = pair_snapshot(world,registry,args.leader,args.follower,now_ns)
            except (RuntimeError,ValueError) as exc:
                last_reason = str(exc)
                if time.monotonic() >= next_report:
                    print("[WAIT]",last_reason,flush=True)
                    next_report = time.monotonic()+1
                continue
            report(leader,follower,registry,world,now_ns,task,catalog)
            print("[PASS] DUAL GROUND SNAPSHOT")
            return 0
        raise RuntimeError("Ground snapshot timeout: "+last_reason)
    finally:
        fleet.close()
        for name in fleet.vehicle_names:
            print(name,"TX statistics:",dict(fleet.get_client(name).stats))


if __name__ == "__main__":
    raise SystemExit(main())
