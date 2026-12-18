"""Dual-aircraft relative navigation entry.

Default mode opens no sockets. General execution remains locked. Separate,
explicit operator-supervised ground and airborne leader trials use only the
follower session; neither flag certifies flight or handover validation.
"""
import argparse
import csv
import json
import math
import sys
import tempfile
import time
from pathlib import Path
from types import SimpleNamespace

from pymavlink.dialects.v20 import common as mav
from communication.fleet_manager import FleetManager
from controller.airborne_entry_readiness import AirborneEntryReadiness
from controller.flight_feedback import read_flight_feedback
from controller.hover_readiness import HoverReadiness
from controller.relative_navigator import RelativeNavigator, RelativeLimits, TARGET_UPDATE_HZ
from controller.relative_visual_yaw import RelativeVisualYawTrial
from formation.relative_preview import IllustrativePose, illustrate_reference
from formation.relative_task import MixedReviewPlan, HorizontalOffset, RelativeWaypoint
from safety.safety_monitor import SafetyMonitor
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from safety.relative_flight_authorization import evaluate_relative_flight_authorization
from scripts.relative_console import LineConsole, OperatorCommand
from scripts.relative_tui import TerminalConsole
from scripts.run_uav_target import HANDOVER_VERIFIED, RESET_INTERLOCK_TESTED
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.yaw_state import read_yaw_feedback, yaw_error

# Single-aircraft handover verification does not validate this new session.
RELATIVE_EXECUTION_VERIFIED = False


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--leader", required=True)
    p.add_argument("--follower", required=True)
    p.add_argument("--leader-on-ground", action="store_true",
                   help="Use a powered, disarmed ground leader as a pose reference")
    p.add_argument("--upper-height", required=True, type=float)
    p.add_argument("--first-xy", required=True, type=float, nargs=2, metavar=("FORWARD","LEFT"))
    p.add_argument("--lower-height", required=True, type=float)
    p.add_argument("--yaw-deg", type=float, default=0.0, help="Initial relative yaw")
    p.add_argument("--waypoint", action="append", type=float, nargs=4, default=[],
                   metavar=("FORWARD","LEFT","UP","YAW"))
    p.add_argument("--speed", type=float, help="Reference slew limit in m/s")
    p.add_argument("--yaw-rate", type=float, help="Reference yaw slew limit in deg/s")
    p.add_argument("--tolerance", type=float, nargs=3, metavar=("XY_M","Z_M","YAW_DEG"))
    p.add_argument("--feedback-age-ms", type=float)
    p.add_argument("--heading-confirmed", action="store_true")
    p.add_argument("--site-confirmed", action="store_true",
                   help="Operator confirms physical flight area and clearance; no software geofence")
    p.add_argument("--console", choices=("line", "tui"), default="line",
                   help="Operator interface: legacy lines or fixed TUI (N + Enter, Q)")
    p.add_argument("--visual-yaw",action="store_true",
                   help="Opt-in automatic visual yaw after measured final relative waypoint")
    p.add_argument("--tag-id",type=int,default=0)
    p.add_argument("--vision-sign",type=int,choices=(-1,1))
    p.add_argument("--gain-per-s",type=float)
    p.add_argument("--filter-tau-s",type=float)
    p.add_argument("--deadband-deg",type=float)
    p.add_argument("--max-yaw-rate-deg-s",type=float)
    p.add_argument("--max-offset-deg",type=float)
    p.add_argument("--duration-s",type=float)
    p.add_argument("--vision-recovery-confirmed",action="store_true")
    p.add_argument("--log",type=Path)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true")
    mode.add_argument("--flight-test", action="store_true",
                      help="Explicit first-flight test: disarmed ground leader, follower only")
    mode.add_argument("--airborne-flight-test", action="store_true",
                      help="Explicit narrow airborne leader trial; follower only")
    mode.add_argument("--check-ground", action="store_true",
                      help="Read actual disarmed poses and inspect planned endpoints; no setpoints")
    mode.add_argument("--check-airborne", action="store_true",
                      help="Review manually established dual Position hover; no setpoints")
    return p.parse_args(argv)


def make_plan(args):
    return MixedReviewPlan(args.leader,args.follower,"WORLD_FLU",args.yaw_deg,
        args.upper_height,HorizontalOffset(*args.first_xy),args.lower_height,
        tuple(RelativeWaypoint(*p) for p in args.waypoint))


def make_pair_config(path, plan, *, source_path="config/vehicles.json"):
    config = json.loads(Path(source_path).read_text(encoding="utf-8"))
    names = (plan.leader_vehicle_id,plan.follower_vehicle_id)
    selected = [v for v in config["vehicles"] if v["name"] in names]
    if (len(selected)!=2 or {v["name"] for v in selected}!=set(names)
            or any(v["enabled"] is not True for v in selected)):
        raise ValueError("Select two distinct enabled aircraft")
    config["vehicles"] = selected
    path.write_text(json.dumps(config),encoding="utf-8")
    return config


def read_pair(world, fleet, plan, monitor, now_ns, age_ms):
    """Independent latest samples; no cross-aircraft timestamp barrier."""
    result = []
    for name in (plan.leader_vehicle_id,plan.follower_vehicle_id):
        state = world.get_state(name)
        client = fleet.get_client(name)
        if (state.name,state.sys_id,state.comp_id)!=(name,client.target_system_id,client.target_component_id):
            raise RuntimeError(name+": IDENTITY_MISMATCH")
        if not world.is_active(name):
            raise RuntimeError(name+": TRANSFORM_INACTIVE")
        check = monitor.check_state(state,now_ns)
        if not check.ready:
            raise RuntimeError(name+": "+"|".join(check.reasons))
        if not state.world.timestamp.is_fresh(age_ms,now_ns):
            raise RuntimeError(name+": POSITION_STALE")
        yaw = read_yaw_feedback(state,world.transforms[name],now_ns=now_ns,timeout_ms=age_ms)
        feedback = read_flight_feedback(state,now_ns)
        result.append((IllustrativePose(name,plan.frame_id,state.world.position,yaw.world_yaw_rad),
                       state,feedback,check))
    return tuple(result)


def prepare_pair(world, fleet, plan, monitor, age_ms):
    requested,activated = set(),set()
    deadline = time.monotonic()+20
    last_error = "Waiting for pair"
    while time.monotonic()<deadline:
        world.update_many(fleet.poll(timeout=.005))
        now = time.monotonic_ns()
        for name in fleet.vehicle_names:
            state = world.get_state(name)
            fb = read_flight_feedback(state,now)
            if fb.armed is True or fb.offboard is True:
                raise RuntimeError("Start preparation with both aircraft disarmed")
            if not (fb.heartbeat_fresh and fb.landed_state_fresh
                    and fb.armed is False and fb.airborne is False and fb.offboard is False):
                continue
            if name not in requested:
                client = fleet.get_client(name)
                for msg,rate in ((mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,5),
                                 (mav.MAVLINK_MSG_ID_ODOMETRY,20),
                                 (mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,5)):
                    if not client.set_message_interval(msg,rate):
                        raise RuntimeError(name+": interval request failed")
                requested.add(name)
            if name not in activated:
                try:
                    world.activate(name,now_ns=now)
                    activated.add(name)
                except RuntimeError as exc:
                    last_error = str(exc)
            elif not world.is_active(name):
                raise RuntimeError(name+": transform invalidated")
        if len(activated)==2:
            try:
                return read_pair(world,fleet,plan,monitor,now,age_ms)
            except (RuntimeError,ValueError) as exc:
                last_error = str(exc)
    raise RuntimeError("Pair preparation timeout: "+last_error)


def leader_reference_ready(feedback, *, on_ground):
    """Check the explicitly selected leader operating state, not its flight authority."""
    if not (feedback.heartbeat_fresh and feedback.landed_state_fresh
            and feedback.offboard is False):
        return False
    if on_ground:
        return feedback.armed is False and feedback.airborne is False
    return (feedback.armed is True and feedback.airborne is True
            and feedback.main_mode == 3)


def execution_requested(args):
    return args.execute or args.flight_test or args.airborne_flight_test


def make_reference_limits(args):
    if (args.speed is None or args.yaw_rate is None or args.tolerance is None
            or args.feedback_age_ms is None or not math.isfinite(args.feedback_age_ms)
            or args.feedback_age_ms <= 0):
        raise ValueError("Explicit reference limits and feedback age required")
    xy,z,yaw = args.tolerance
    return RelativeLimits(args.speed,math.radians(args.yaw_rate),xy,z,math.radians(yaw))


def visual_trial_config(args):
    # Share the exact explicit limits of the tested single-aircraft candidate.
    if not args.visual_yaw:
        if (args.tag_id != 0 or args.vision_recovery_confirmed or any(
            getattr(args,name) is not None for name in
            ("vision_sign","gain_per_s","filter_tau_s","deadband_deg",
             "max_yaw_rate_deg_s","max_offset_deg","duration_s","log"))):
            raise ValueError("Vision parameters require --visual-yaw")
        return None
    if (args.leader,args.follower) != ("body_5","body_4"):
        raise RuntimeError("Vision candidate requires camera mother body_5 and Tag follower body_4")
    if execution_requested(args) and args.console != "tui":
        raise RuntimeError("Visual flight requires the TUI console")
    from scripts.run_uav_visual_yaw import parameters
    return parameters(SimpleNamespace(**{**vars(args),"flight_test":execution_requested(args)}))


def validate_execution_request(args):
    """Keep initial trials distinct from general verified execution."""
    if args.check_airborne:
        if args.leader_on_ground:
            raise ValueError("Airborne check requires airborne leader reference")
        if (args.feedback_age_ms is None or not math.isfinite(args.feedback_age_ms)
                or not 0 < args.feedback_age_ms <= 200):
            raise ValueError("Airborne check requires explicit feedback age in (0, 200] ms")
    if args.execute and not RELATIVE_EXECUTION_VERIFIED:
        raise RuntimeError("Relative flight transmission locked pending integration review")
    if args.flight_test:
        if not args.leader_on_ground or args.waypoint:
            raise RuntimeError("First flight test requires ground leader and initial four stages only")
    if args.airborne_flight_test:
        if args.leader_on_ground or args.waypoint:
            raise RuntimeError("Airborne flight test requires airborne leader and initial four stages only")
        # Scope the candidate to the pair and target reviewed by the operator.
        # These are mission parameters, not physical clearance checks.
        if ((args.leader,args.follower) != ("body_5","body_4")
                or tuple(args.first_xy) != (2.0,0.0)
                or (args.upper_height,args.lower_height,args.yaw_deg) != (1.3,.5,90.0)):
            raise RuntimeError("Airborne flight test requires body_5 -> body_4, (2, 0), heights 1.3 / .5 m, yaw 90 deg")
        if args.console != "tui":
            raise RuntimeError("Airborne flight test requires the TUI console")
        if (args.tolerance is None or len(args.tolerance)!=3
                or not all(math.isfinite(v) and 0 < v <= cap
                           for v,cap in zip(args.tolerance,(.05,.03,5)))):
            raise ValueError("Airborne flight test requires explicit tolerances <= .05 m, .03 m, 5 deg")
    if args.flight_test or args.airborne_flight_test:
        if not args.heading_confirmed:
            raise RuntimeError("Manual heading confirmation required for flight test")
        if (args.feedback_age_ms is None or not math.isfinite(args.feedback_age_ms)
                or not 0 < args.feedback_age_ms <= 200):
            raise ValueError("First flight test requires explicit feedback age in (0, 200] ms")
        yaw_cap = 20 if args.airborne_flight_test else 30
        if (args.speed is None or not math.isfinite(args.speed)
                or not 0 < args.speed <= .3
                or args.yaw_rate is None or not math.isfinite(args.yaw_rate)
                or not 0 < args.yaw_rate <= yaw_cap):
            raise ValueError(f"First flight test requires explicit speed <= 0.3 m/s and yaw rate <= {yaw_cap} deg/s")
    if execution_requested(args) and args.site_confirmed is not True:
        raise RuntimeError("Manual physical site confirmation required for flight")
    visual_trial_config(args)


def execute_session(fleet, world, plan, guard, args, limits):
    validate_execution_request(args)
    if not execution_requested(args):
        raise RuntimeError("Explicit execution request required")
    if args.airborne_flight_test:
        if plan != make_plan(args) or limits != make_reference_limits(args):
            raise RuntimeError("Airborne flight test plan or limits differ from reviewed request")
    if not (args.heading_confirmed and args.site_confirmed is True and sys.stdin.isatty()
            and all(HANDOVER_VERIFIED.get(n) is True for n in fleet.vehicle_names)):
        raise RuntimeError("Original flight authorization requirements not met")
    console = (TerminalConsole(plan.leader_vehicle_id, plan.follower_vehicle_id)
               if args.console == "tui" else LineConsole())
    if isinstance(console, TerminalConsole):
        console.validate_terminal()
    monitor = SafetyMonitor()
    hover = (HoverReadiness(position_rejection_reason="POSITION_COORDINATES_INVALID")
             if args.leader_on_ground else None)
    airborne_entry = (None if args.leader_on_ground
                      else AirborneEntryReadiness(guard))
    client = fleet.get_client(plan.follower_vehicle_id)
    params = visual_trial_config(args)
    trial = (None if params is None else RelativeVisualYawTrial(
        params,tag_id=args.tag_id,duration_s=args.duration_s))
    nav = RelativeNavigator(plan,world.transforms[plan.follower_vehicle_id],guard,
                            client.send_local_position_target,limits,
                            **({"visual_trial":trial} if trial is not None else {}))
    receiver = vision = log_stream = writer = None
    next_log_flush_ns = 0
    try:
        if trial is not None:
            from vision.read_only_receiver import ReadOnlyVisionReceiver
            from vision.target_stream import LatestVisionTarget
            # Exclusive local log, before authorizing or sending any setpoints.
            log_stream = args.log.open("x",newline="",encoding="utf-8")
            writer = csv.writer(log_stream)
            writer.writerow(["elapsed_s","stage","vision_phase","vision_reason",
                "leader_x","leader_y","leader_z","leader_yaw_world_deg",
                "follower_x","follower_y","follower_z","follower_yaw_world_deg",
                "follower_yaw_relative_deg","target_x","target_y","target_z",
                "reference_x","reference_y","reference_z","target_yaw_world_deg",
                "reference_yaw_world_deg","vision_error_deg","vision_age_ms",
                "visual_offset_deg","tx_count"])
            log_stream.flush()
            vision = LatestVisionTarget(max_age_ms=params.max_age_ms)
            receiver = ReadOnlyVisionReceiver(vision)
            receiver.start()
        fleet.open()
        prepared = prepare_pair(world,fleet,plan,monitor,args.feedback_age_ms)
        if args.flight_test or args.airborne_flight_test:
            # Recheck coordinates before asking for manual takeoff; actual
            # hover endpoints are checked again before follower authorization.
            leader_ground, follower_ground = prepared[0][0], prepared[1][0]
            check_trial_endpoints(plan,leader_ground,follower_ground,guard)
            print("[TEST] Unvalidated relative flight candidate; pilot retains RC control")
        if args.airborne_flight_test:
            print("[TEST] Airborne leader remains under manual Position control; follower only receives setpoints")
            print("[TEST] Keep the leader in a stable hover for this initial trial; no verified path clearance")
        if args.leader_on_ground:
            print("[ACTION] Keep leader powered and disarmed; establish follower Position hover")
        else:
            print("[ACTION] Manually establish Position hover on both aircraft")
        deadline = time.monotonic()+60
        while time.monotonic()<deadline:
            world.update_many(fleet.poll(timeout=.005))
            now = time.monotonic_ns()
            (leader,ls,lf,lc),(follower,fs,ff,fc) = read_pair(
                world,fleet,plan,monitor,now,args.feedback_age_ms)
            if not (ff.main_mode==3 and ff.offboard is False):
                raise RuntimeError("Follower must stay in Position before entry")
            if args.leader_on_ground:
                if not leader_reference_ready(lf,on_ground=True):
                    raise RuntimeError("Ground leader must remain disarmed and on ground")
                hover_ready = hover.update(
                    fs,ff,fc,guard.check_target(fs.world.position),now_ns=now)
            else:
                if not (lf.heartbeat_fresh and lf.landed_state_fresh and lf.main_mode==3
                        and lf.offboard is False):
                    raise RuntimeError("Leader must stay in Position before entry")
                hover_ready = airborne_entry.update(
                    leader_state=ls,leader_feedback=lf,leader_safety=lc,
                    follower_state=fs,follower_feedback=ff,follower_safety=fc,
                    now_ns=now)
            if leader_reference_ready(lf,on_ground=args.leader_on_ground) and hover_ready:
                if args.flight_test or not args.leader_on_ground:
                    check_hover_endpoints(plan,leader,follower,guard)
                auth = evaluate_relative_flight_authorization(fs,ff,fc,guard.check_target(fs.world.position),
                    site_confirmed=args.site_confirmed,heading_confirmed=args.heading_confirmed,
                    manual_authorized=execution_requested(args),
                    reset_monitor_verified=RESET_INTERLOCK_TESTED,
                    handover_verified=HANDOVER_VERIFIED[plan.follower_vehicle_id],stable_hover=True)
                nav.start(leader,follower,ff,auth,now_ns=now,
                          follower_sample_ns=fs.world.timestamp.receive_time_ns)
                break
        else:
            raise RuntimeError("Position hover timeout")
        if isinstance(console, TerminalConsole):
            console.open()
        origin_ns = now
        while not nav.terminated:
            # Poll feedback continuously, but do not sleep past the next
            # 50 ms target/send deadline if there is no incoming telemetry.
            until_send = max(0.0,(nav.streamer.next_send_ns-time.monotonic_ns())/1e9)
            world.update_many(fleet.poll(timeout=min(.005,until_send)))
            # Snapshot first; then use a shared monotonic tick no earlier than
            # the observed local receipt timestamp.
            observation = vision.observation() if vision is not None else None
            now = time.monotonic_ns()
            (leader,ls,lf,lc),(follower,fs,ff,fc) = read_pair(
                world,fleet,plan,monitor,now,args.feedback_age_ms)
            if not leader_reference_ready(lf,on_ground=args.leader_on_ground):
                raise RuntimeError("Ground leader state invalid" if args.leader_on_ground
                                   else "Leader Position feedback lost")
            command = console.poll_command()
            if command is OperatorCommand.STOP:
                nav.stop("OPERATOR_STOP",now_ns=now)
                break
            sent = nav.update(leader,follower,ff,now_ns=now,
                       follower_sample_ns=fs.world.timestamp.receive_time_ns,
                       next_requested=command is OperatorCommand.NEXT,
                       vision_observation=observation)
            if sent and writer is not None:
                writer.writerow([(now-origin_ns)/1e9,nav.sequence.active_stage,
                    trial.phase,trial.reason,*leader.position_m.as_tuple(),
                    math.degrees(leader.yaw_rad),*follower.position_m.as_tuple(),
                    math.degrees(follower.yaw_rad),
                    math.degrees(yaw_error(follower.yaw_rad,leader.yaw_rad)),
                    *nav.target.as_tuple(),*nav.reference.as_tuple(),
                    math.degrees(nav.target_yaw),math.degrees(nav.reference_yaw),
                    trial.error_deg,trial.age_ms,trial.offset_deg,nav.streamer.sent_count])
                if now>=next_log_flush_ns:
                    log_stream.flush()
                    next_log_flush_ns=now+1_000_000_000
            console.report(nav,follower,now_ns=now)
        if isinstance(console, TerminalConsole):
            console.close()
        print("Session result:",nav.reason)
        if trial is not None:
            print("Visual stage:",trial.phase,trial.reason,
                  "OffsetDeg:",round(trial.offset_deg,3),
                  "TX:",nav.streamer.get_statistics())
        if nav.reason not in ("MODE_EXIT","OPERATOR_STOP"):
            raise RuntimeError("Relative session ended: "+nav.reason)
    finally:
        try:
            nav.stop()
            fleet.close()
        finally:
            try:
                if receiver is not None:
                    receiver.stop()
            finally:
                try:
                    if log_stream is not None:
                        log_stream.close()
                finally:
                    if isinstance(console, TerminalConsole):
                        console.close()
                    print("[STOP] Position transmission stopped; use RC takeover / native failsafe")


def preview_ground_endpoints(plan, leader, follower):
    """Illustrative endpoints from supplied poses, not later Offboard capture."""
    common = dict(relative_yaw_deg=plan.relative_yaw_deg)
    result = [
        ("ASCEND", illustrate_reference(leader,follower,mode="ASCEND",
                                        relative_height_m=plan.upper_height_m,**common)),
        ("TRANSIT", illustrate_reference(leader,follower,mode="RELATIVE_XYZ",
                                         horizontal=plan.first_horizontal,
                                         relative_height_m=plan.upper_height_m,**common)),
        ("DESCEND", illustrate_reference(leader,follower,mode="RELATIVE_XYZ",
                                          horizontal=plan.first_horizontal,
                                          relative_height_m=plan.lower_height_m,**common)),
    ]
    for i, point in enumerate(plan.waypoints,1):
        result.append((f"P{i}",illustrate_reference(leader,follower,mode="RELATIVE_XYZ",
            relative_yaw_deg=point.relative_yaw_deg,
            horizontal=HorizontalOffset(point.forward_m,point.left_m),
            relative_height_m=point.up_m)))
    return tuple(result)


def check_trial_endpoints(plan, leader, follower, guard):
    for stage,target in preview_ground_endpoints(plan,leader,follower):
        result = guard.check_target(target.world_position_m)
        if not result.accepted:
            raise RuntimeError(stage+": "+"|".join(result.reasons))


def check_hover_endpoints(plan, leader, follower, guard):
    """Review coordinate integrity and the meaning of the ASCEND stage.

    No physical-space bounds are checked. The operator owns path/clearance
    assessment. The explicit execution lock remains independent.
    """
    check_trial_endpoints(plan,leader,follower,guard)
    if leader.position_m.z + plan.upper_height_m <= follower.position_m.z:
        raise RuntimeError("Requested ascent endpoint is not above current hover")


def check_ground(fleet, world, plan, guard, age_ms):
    """Use real current poses with no navigator/sender constructed."""
    fleet.open()
    try:
        (leader,ls,lf,lc),(follower,fs,ff,fc) = prepare_pair(
            world,fleet,plan,SafetyMonitor(),age_ms)
        if not all(leader_reference_ready(fb,on_ground=True) for fb in (lf,ff)):
            raise RuntimeError("Ground check requires both aircraft disarmed and landed")
        print("Leader WORLD:",leader.position_m.as_tuple(),
              "YawDeg:",math.degrees(leader.yaw_rad))
        print("Follower WORLD:",follower.position_m.as_tuple(),
              "YawDeg:",math.degrees(follower.yaw_rad))
        print("Preview only: actual Offboard entry XY and live leader height will vary")
        accepted = True
        for stage, target in preview_ground_endpoints(plan,leader,follower):
            check = guard.check_target(target.world_position_m)
            accepted = accepted and check.accepted
            print(stage,"WORLD:",target.world_position_m.as_tuple(),
                  "YawDeg:",math.degrees(target.world_yaw_rad),
                  "Coordinates:", "PASS" if check.accepted else "|".join(check.reasons))
        stats = fleet.get_statistics()
        print("Position targets sent:", {
            n:stats[n].get("TX_LOCAL_POSITION_TARGET",0) for n in fleet.vehicle_names})
        if not accepted:
            raise RuntimeError("One or more illustrative endpoints have invalid coordinates")
        print("[PASS] Actual ground poses and illustrative endpoints; no flight commands")
    finally:
        fleet.close()


def check_airborne(fleet, world, plan, guard, age_ms):
    """Inspect actual manual dual hover; never construct a navigator/sender.

    Communication is limited to the existing preparation and polling paths
    (heartbeat, telemetry interval requests and received feedback).
    Passing endpoint checks does not validate path clearance or authorize flight.
    """
    monitor = SafetyMonitor()
    entry = AirborneEntryReadiness(guard)
    fleet.open()
    try:
        prepare_pair(world,fleet,plan,monitor,age_ms)
        detector = entry.leader_hover
        print(f"Dual hover readiness: speed <= {detector.max_speed_mps:.2f} m/s; "
              f"displacement <= {detector.max_displacement_m:.2f} m; "
              f"dwell {detector.dwell_ns/1e9:g} s; "
              f"feedback gap <= {detector.max_gap_ns/1e6:g} ms")
        print("[ACTION] Dual manual Position hover review; no Offboard or setpoints")
        deadline = time.monotonic()+60
        next_report_ns = 0
        while time.monotonic()<deadline:
            world.update_many(fleet.poll(timeout=.005))
            now = time.monotonic_ns()
            (leader,ls,lf,lc),(follower,fs,ff,fc) = read_pair(
                world,fleet,plan,monitor,now,age_ms)
            for name,fb in ((plan.leader_vehicle_id,lf),(plan.follower_vehicle_id,ff)):
                if not (fb.heartbeat_fresh and fb.landed_state_fresh
                        and fb.main_mode==3 and fb.offboard is False):
                    raise RuntimeError(name+": must remain in Position during hover review")
            ready = entry.update(
                leader_state=ls,leader_feedback=lf,leader_safety=lc,
                follower_state=fs,follower_feedback=ff,follower_safety=fc,now_ns=now)
            if now >= next_report_ns or ready:
                for pose,state,fb,detector in ((leader,ls,lf,entry.leader_hover),
                                               (follower,fs,ff,entry.follower_hover)):
                    print(pose.vehicle_id,"Mode:",fb.mode_name,
                          "Armed:",fb.armed,"Airborne:",fb.airborne,
                          "WORLD:",pose.position_m.as_tuple(),
                          "Speed:",round(state.world.velocity.norm(),3),
                          "StableTime:",round(detector.stable_time_s,2),
                          "Ready:",detector.stable,
                          "LastRejection:",detector.last_rejection)
                next_report_ns = now+1_000_000_000
            if ready:
                break
        else:
            raise RuntimeError("Dual Position hover review timeout")
        print("Leader WORLD:",leader.position_m.as_tuple(),
              "YawDeg:",math.degrees(leader.yaw_rad))
        print("Follower WORLD:",follower.position_m.as_tuple(),
              "YawDeg:",math.degrees(follower.yaw_rad))
        print("Preview only: actual Offboard entry XY and live leader height may differ; no clearance assurance")
        alignment = illustrate_reference(leader,follower,mode="ALIGN_YAW",
                                         relative_yaw_deg=plan.relative_yaw_deg)
        for stage,target in (("ALIGN_YAW",alignment),*preview_ground_endpoints(plan,leader,follower)):
            result = guard.check_target(target.world_position_m)
            print(stage,"WORLD:",target.world_position_m.as_tuple(),
                  "YawDeg:",math.degrees(target.world_yaw_rad),
                  "Coordinates:","PASS" if result.accepted else "|".join(result.reasons))
        check_hover_endpoints(plan,leader,follower,guard)
    finally:
        # Report position transmission counts on both success and failure.
        try:
            stats = fleet.get_statistics()
            counts = {n:stats[n].get("TX_LOCAL_POSITION_TARGET",0) for n in fleet.vehicle_names}
            print("Position targets sent:",counts)
        finally:
            fleet.close()
    if any(counts.values()):
        raise RuntimeError("Unexpected position transmission during read-only hover review")
    print("[PASS] Dual Position hover and illustrative endpoints; zero position commands")
    print("[LOCKED] Real relative execution pending integration review")


def main(argv=None):
    args = parse_args(argv)
    plan = make_plan(args)
    validate_execution_request(args)
    guard = RelativeCoordinateValidator()
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/"vehicles.json"
        make_pair_config(path,plan)
        fleet = FleetManager(str(path))
        world = WorldStateManager(StateManager(fleet),"config/transforms.json")
        if world.world_frame!="WORLD_FLU" or any(not world.has_calibration(n) for n in fleet.vehicle_names):
            raise RuntimeError("Both calibrated WORLD_FLU transforms required")
        print("Mission: RELATIVE_MULTI_TARGET")
        print("Physical flight area: OPERATOR MANAGED; software XYZ geofence disabled")
        print(f"Pose sampling / setpoint stream: {TARGET_UPDATE_HZ:g} Hz nominal (50 ms)")
        print("Navigation: continuous straight-line reference; no intermediate arrival gates")
        print("Leader:",plan.leader_vehicle_id,"Follower:",plan.follower_vehicle_id)
        print("Leader reference mode:", "DISARMED_GROUND" if args.leader_on_ground else "AIRBORNE_POSITION")
        for name in fleet.vehicle_names:
            client = fleet.get_client(name)
            print(name,client.local_address,"->",client.remote_address)
        print("Plan:",plan)
        if args.visual_yaw:
            print("[VISION] Automatic final measured arrival; only relative yaw corrected")
            print("[VISION] Camera mother body_5 / Tag follower body_4")
            print("[VISION] Candidate parameters:",visual_trial_config(args))
        print("Stages: ALIGN_YAW ASCEND TRANSIT DESCEND",
              *("P"+str(i+1) for i in range(len(plan.waypoints))))
        if args.check_ground:
            if (args.feedback_age_ms is None or not math.isfinite(args.feedback_age_ms)
                    or args.feedback_age_ms<=0):
                raise ValueError("Explicit feedback age required for ground check")
            check_ground(fleet,world,plan,guard,args.feedback_age_ms)
            return
        if args.check_airborne:
            check_airborne(fleet,world,plan,guard,args.feedback_age_ms)
            return
        if not execution_requested(args):
            print("[PASS] Relative mission configuration loaded; no UDP opened")
            print("[LOCKED] Real relative execution pending integration review")
            return
        limits=make_reference_limits(args)
        if args.flight_test:
            print("[TEST] Ground leader only; relative flight not verified")
        if args.airborne_flight_test:
            print("[TEST] Airborne leader first trial; not flight-verified; general execution locked")
        execute_session(fleet,world,plan,guard,args,limits)


if __name__ == "__main__":
    main()
