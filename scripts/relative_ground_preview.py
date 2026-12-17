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
        try:
            poses.append(snapshot(state,registry.get(name),world.transforms[name],now_ns))
        except (RuntimeError, ValueError) as exc:
            raise type(exc)(f"{name}: {exc}") from exc
        stamps.extend((state.world.timestamp.receive_time_ns,state.attitude.euler_timestamp.receive_time_ns))
    if max(stamps)-min(stamps) > PAIR_SKEW_MS*1e6:
        raise RuntimeError("PAIR_RX_SKEW")
    return tuple(poses)


class ContinuousGroundObservation:
    """Bounded disarmed observation; receive-time metrics, not flight readiness.

    Call sample after each poll. No reuse of a failed sample, and no recovery
    within an observation. Duration is a test bound, not a flight policy.
    """

    def __init__(self, duration_s):
        if type(duration_s) is not int or not 1 <= duration_s <= 120:
            raise ValueError("Observation duration must be 1..120 integer seconds")
        self.duration_ns = duration_s * 1_000_000_000
        self.start_ns = None
        self.last_ns = None
        self.last_stamps = None
        self.identity = None
        self.resets = None
        self.check_count = 0
        self.update_counts = [0,0,0,0]
        self.max_age_ms = [0.0,0.0,0.0,0.0]
        self.max_skew_ms = 0.0
        self.max_check_gap_ms = 0.0
        self.failed = False
        self.complete = False
        self.failure_detail = None

    def sample(self, world, registry, leader, follower, now_ns):
        if self.failed or self.complete:
            raise RuntimeError("OBSERVATION_TERMINAL")
        try:
            if type(now_ns) is not int or now_ns < 0 or (
                    self.last_ns is not None and now_ns < self.last_ns):
                raise RuntimeError("OBSERVATION_CLOCK_INVALID")
            poses = pair_snapshot(world, registry, leader, follower, now_ns)
            states = tuple(world.get_state(n) for n in (leader, follower))
            stamps = tuple(v for state in states for v in (
                state.world.timestamp.receive_time_ns,
                state.attitude.euler_timestamp.receive_time_ns))
            identities = tuple((p.vehicle_id, p.frame_id) for p in poses)
            resets = tuple(state.reset.odometry_reset_counter for state in states)
            if self.start_ns is None:
                self.start_ns = now_ns
                self.identity = identities
                self.resets = resets
            else:
                if identities != self.identity:
                    raise RuntimeError("OBSERVATION_IDENTITY_CHANGED")
                if resets != self.resets:
                    raise RuntimeError("OBSERVATION_RESET_CHANGED")
                if any(new < old for new,old in zip(stamps,self.last_stamps)):
                    raise RuntimeError("OBSERVATION_TIMESTAMP_BACKWARD")
                for i,(new,old) in enumerate(zip(stamps,self.last_stamps)):
                    self.update_counts[i] += int(new > old)
                self.max_check_gap_ms = max(
                    self.max_check_gap_ms, (now_ns-self.last_ns)/1e6)
            self.last_ns = now_ns
            self.last_stamps = stamps
            self.check_count += 1
            for i, stamp in enumerate(stamps):
                self.max_age_ms[i] = max(self.max_age_ms[i], (now_ns-stamp)/1e6)
            self.max_skew_ms = max(self.max_skew_ms, (max(stamps)-min(stamps))/1e6)
            if now_ns-self.start_ns >= self.duration_ns:
                if not all(self.update_counts):
                    raise RuntimeError("OBSERVATION_STREAM_NOT_UPDATED")
                self.complete = True
            return poses
        except (RuntimeError, ValueError) as exc:
            self.failed = True
            self.failure_detail = {
                "reason": str(exc),
                "failed_check_ns": now_ns,
                "elapsed_at_failure_s": (
                    (now_ns-self.start_ns)/1e9
                    if type(now_ns) is int and self.start_ns is not None
                    and now_ns >= self.start_ns else None),
                "feedback": failure_feedback(world, leader, follower, now_ns),
            }
            raise

    def summary(self):
        return dict(
            elapsed_s=0.0 if self.start_ns is None else (self.last_ns-self.start_ns)/1e9,
            checks=self.check_count,
            observed_updates=dict(zip(("leader_position","leader_yaw",
                                       "follower_position","follower_yaw"),self.update_counts)),
            max_receive_age_ms=dict(zip(("leader_position","leader_yaw",
                                         "follower_position","follower_yaw"),self.max_age_ms)),
            max_pair_receive_skew_ms=self.max_skew_ms,
            max_check_gap_ms=self.max_check_gap_ms,
            complete=self.complete, failed=self.failed,
            failure_detail=self.failure_detail)


def failure_feedback(world, leader, follower, now_ns):
    """Read-only failure evidence, never used to accept or replace feedback."""
    result = {}
    for name in (leader, follower):
        state = world.get_state(name)
        streams = {}
        for label, ts in (
            ("LOCAL_POSITION_NED", state.local.timestamp),
            ("WORLD_POSITION", state.world.timestamp),
            ("ATTITUDE", state.attitude.euler_timestamp),
            ("ATTITUDE_QUATERNION", state.attitude.quaternion_timestamp),
        ):
            stamp = ts.receive_time_ns
            streams[label] = {
                "receive_time_ns": stamp,
                "age_ms": ((now_ns-stamp)/1e6
                           if type(now_ns) is int and type(stamp) is int else None),
                "time_boot_ms": ts.time_boot_ms,
            }
        result[name] = {
            "streams": streams,
            "transform_active": world.is_active(name),
            "reset": state.reset.odometry_reset_counter,
        }
    return result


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
    group.add_argument("--observe-seconds",type=int,choices=range(1,121),
                       metavar="SECONDS",
                       help="Bounded continuous disarmed observation (1..120 seconds)")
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
    observation = None
    print("GROUND ONLY | no position setpoints, arming or mode commands")
    try:
        fleet.open()
        deadline = time.monotonic()+20
        next_report = 0.0
        while observation is not None or time.monotonic() < deadline:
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
            if observation is None:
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
                if args.observe_seconds is None:
                    return 0
                observation = ContinuousGroundObservation(args.observe_seconds)
                print("CONTINUOUS GROUND OBSERVATION ONLY | flight_authorized=False",
                      flush=True)
                next_report = time.monotonic()+1

            leader,follower = observation.sample(
                world,registry,args.leader,args.follower,now_ns)
            if observation.complete:
                print("OBSERVATION_SUMMARY:",observation.summary())
                print("[PASS] CONTINUOUS DUAL GROUND OBSERVATION")
                return 0
            if time.monotonic() >= next_report:
                print("[OBSERVE]",observation.summary(),
                      "FOLLOWER_RELATIVE_FLU_M:",leader.to_relative(follower.position_m).as_tuple(),
                      "RELATIVE_YAW_DEG:",round(math.degrees(yaw_error(follower.yaw_rad,leader.yaw_rad)),3),
                      flush=True)
                next_report = time.monotonic()+1
        raise RuntimeError("Ground snapshot timeout: "+last_reason)
    except (RuntimeError, ValueError, KeyboardInterrupt):
        if observation is not None:
            observation.failed = True
            print("[FAIL] CONTINUOUS GROUND OBSERVATION",observation.summary(),flush=True)
        raise
    finally:
        fleet.close()
        for name in fleet.vehicle_names:
            print(name,"TX statistics:",dict(fleet.get_client(name).stats))


if __name__ == "__main__":
    raise SystemExit(main())
