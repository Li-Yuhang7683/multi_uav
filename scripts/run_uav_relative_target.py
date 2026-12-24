"""Dual-aircraft relative navigation entry.

Default mode opens no sockets. General execution remains locked. Separate,
explicit operator-supervised ground and airborne leader trials use only the
follower session; neither flag certifies flight or handover validation.
"""
import argparse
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
from controller.flight_feedback import hover_mode_allowed, read_flight_feedback
from controller.hover_readiness import HoverReadiness
from controller.offboard_state_machine import OffboardPhase
from controller.relative_navigator import RelativeNavigator, RelativeLimits, TARGET_UPDATE_HZ
from controller.relative_visual_yaw import VISION_WAIT_S, RelativeVisualYawTrial, VisualTrim
from formation.relative_preview import IllustrativePose, preview_mixed_route, preview_targets
from formation.relative_sequence import MixedSequenceReview
from formation.relative_task import (
    VISUAL_DOCKING_PLAN, MixedReviewPlan, HorizontalOffset, RelativeWaypoint,
    SavedRelativeRoute, mixed_route,
)
from safety.safety_monitor import SafetyConfig, SafetyMonitor
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from safety.relative_flight_authorization import evaluate_relative_flight_authorization
from scripts.relative_console import LineConsole, OperatorCommand
from scripts.relative_tui import TerminalConsole
from scripts.run_uav_target import HANDOVER_VERIFIED, RESET_INTERLOCK_TESTED
from state.state_manager import StateManager
from state.odometry_reset import FlightResetReview
from state.world_state_manager import WorldStateManager
from state.yaw_state import read_yaw_feedback

# Single-aircraft handover verification does not validate this new session.
RELATIVE_EXECUTION_VERIFIED = False
# Receipt age for both PX4 positions and headings. Vision and dwell gates are independent.
MAX_PAIR_FEEDBACK_AGE_MS = 1000


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--leader", required=True)
    p.add_argument("--follower", required=True)
    p.add_argument("--leader-on-ground", action="store_true",
                   help="Use a powered, disarmed ground leader as a pose reference")
    p.add_argument("--visual-docking", action="store_true",
                   help="Fixed body_5 -> body_4 four-stage route with diagonal descent. Requires --visual-yaw")
    p.add_argument("--upper-height", type=float)
    p.add_argument("--first-xy", type=float, nargs=2, metavar=("FORWARD","LEFT"))
    p.add_argument("--lower-height", type=float)
    p.add_argument("--yaw-deg", type=float, help="Initial relative yaw (default 0)")
    p.add_argument("--waypoint", action="append", type=float, nargs=4, default=[],
                   metavar=("FORWARD","LEFT","UP","YAW"))
    p.add_argument("--speed", type=float, help="Reference slew limit in m/s")
    p.add_argument("--yaw-rate", type=float, help="Reference yaw slew limit in deg/s")
    p.add_argument("--tolerance", type=float, nargs=3, metavar=("XY_M","Z_M","YAW_DEG"))
    p.add_argument("--feedback-age-ms", type=float,
                   help=f"Both PX4 position and yaw receive ages, in (0, {MAX_PAIR_FEEDBACK_AGE_MS}] ms")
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
    args = p.parse_args(argv)
    if not args.visual_docking:
        if any(v is None for v in (args.upper_height, args.first_xy, args.lower_height)):
            p.error("Specify --upper-height, --first-xy and --lower-height or select --visual-docking")
        if args.yaw_deg is None:
            args.yaw_deg = 0.0
    return args


def make_plan(args):
    if args.visual_docking:
        if (args.leader, args.follower) != ("body_5", "body_4") or not args.visual_yaw:
            raise ValueError("--visual-docking requires body_5 -> body_4 and --visual-yaw")
        if args.waypoint or any(v is not None for v in (
                args.upper_height, args.first_xy, args.lower_height, args.yaw_deg)):
            raise ValueError("--visual-docking does not accept waypoint or route overrides")
        return VISUAL_DOCKING_PLAN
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


def _pair_feedback(state, now_ns, monitor):
    return read_flight_feedback(state, now_ns,
                                heartbeat_timeout_ms=monitor.config.heartbeat_timeout_ms,
                                landed_timeout_ms=monitor.config.landed_timeout_ms)


def read_pair(world, fleet, plan, monitor, now_ns, age_ms, yaw_age_ms=None):
    """Independent latest samples; no cross-aircraft timestamp barrier."""
    result = []
    for name in (plan.leader_vehicle_id,plan.follower_vehicle_id):
        state = world.get_state(name)
        client = fleet.get_client(name)
        if (state.name,state.sys_id,state.comp_id)!=(name,client.target_system_id,client.target_component_id):
            raise RuntimeError(name+": IDENTITY_MISMATCH")
        if not world.is_active(name):
            review = getattr(world, "reset_review", None)
            event = review.latest.get(name) if review is not None else None
            if event is not None and not event.continued:
                raise RuntimeError(name + ": " + event.reason)
            raise RuntimeError(name+": TRANSFORM_INACTIVE")
        check = monitor.check_state(state,now_ns)
        if not check.ready:
            raise RuntimeError(name+": "+"|".join(check.reasons))
        if not state.world.timestamp.is_fresh(age_ms,now_ns):
            raise RuntimeError(name+": POSITION_STALE")
        try:
            yaw = read_yaw_feedback(state,world.transforms[name],now_ns=now_ns,
                                    timeout_ms=age_ms if yaw_age_ms is None else yaw_age_ms)
        except RuntimeError as exc:
            if str(exc) != "YAW_STALE":
                raise
            raise RuntimeError(name + ": YAW_STALE") from exc
        feedback = _pair_feedback(state, now_ns, monitor)
        result.append((IllustrativePose(name,plan.frame_id,state.world.position,yaw.world_yaw_rad),
                       state,feedback,check))
    return tuple(result)


def prepare_pair(world, fleet, plan, monitor, age_ms, *, yaw_age_ms=None, cancelled=None, timeout_s=20):
    requested,activated = set(),set()
    deadline = time.monotonic()+timeout_s
    last_error = "Waiting for pair"
    while time.monotonic()<deadline:
        if cancelled is not None and cancelled():
            raise RuntimeError("GROUND_CANCELLED")
        world.update_many(fleet.poll(timeout=.005))
        now = time.monotonic_ns()
        for name in fleet.vehicle_names:
            state = world.get_state(name)
            fb = _pair_feedback(state, now, monitor)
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
                    if yaw_age_ms is None:
                        world.activate(name, now_ns=now)
                    else:
                        world.activate(name, now_ns=now, position_timeout_ms=age_ms)
                    activated.add(name)
                except RuntimeError as exc:
                    last_error = str(exc)
            elif not world.is_active(name):
                raise RuntimeError(name+": transform invalidated")
        if len(activated)==2:
            try:
                return read_pair(world,fleet,plan,monitor,now,age_ms,yaw_age_ms)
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


def validate_feedback_age(age_ms):
    if age_ms is None or not math.isfinite(age_ms) or not 0 < age_ms <= MAX_PAIR_FEEDBACK_AGE_MS:
        raise ValueError(f"Dual mission requires explicit feedback age in (0, {MAX_PAIR_FEEDBACK_AGE_MS}] ms")


def make_reference_limits(args, *, web=False):
    if web:
        if not all(type(ms) in (int, float) and math.isfinite(ms) and ms > 0
                   for ms in (args.position_age_ms, args.yaw_age_ms)):
            raise ValueError("两机的位置和航向反馈门限须为有限正数")
    else:
        validate_feedback_age(args.feedback_age_ms)
    if args.speed is None or args.yaw_rate is None or args.tolerance is None:
        raise ValueError("Explicit reference limits and feedback age required")
    xy,z,yaw = args.tolerance
    if not web and yaw > 180:
        raise ValueError("Invalid relative reference limits")
    return RelativeLimits.from_degrees(args.speed, args.yaw_rate, xy, z, yaw)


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
    if args.visual_docking:
        make_plan(args)  # Check pair, explicit vision selection and absence of overrides.
    if args.check_airborne and args.leader_on_ground:
        raise ValueError("Airborne check requires airborne leader reference")
    if args.execute and not RELATIVE_EXECUTION_VERIFIED:
        raise RuntimeError("Relative flight transmission locked pending integration review")
    if args.check_ground or args.check_airborne or execution_requested(args) or args.feedback_age_ms is not None:
        validate_feedback_age(args.feedback_age_ms)
    if args.flight_test:
        if not args.leader_on_ground or args.waypoint:
            raise RuntimeError("First flight test requires ground leader and initial four stages only")
    if args.airborne_flight_test:
        if args.leader_on_ground or args.waypoint:
            raise RuntimeError("Airborne flight test requires airborne leader and initial four stages only")
        # Scope the candidate to the pair and target reviewed by the operator.
        # These are mission parameters, not physical clearance checks.
        if not args.visual_docking and ((args.leader,args.follower) != ("body_5","body_4")
                or tuple(args.first_xy) != (2.0,0.0)
                or (args.upper_height,args.lower_height,args.yaw_deg) != (1.3,.5,90.0)):
            raise RuntimeError("Airborne flight test requires the original body_5 -> body_4 2 m route or --visual-docking")
        if args.console != "tui":
            raise RuntimeError("Airborne flight test requires the TUI console")
        if (args.tolerance is None or len(args.tolerance)!=3
                or not all(math.isfinite(v) and 0 < v <= cap
                           for v,cap in zip(args.tolerance,(.05,.03,5)))):
            raise ValueError("Airborne flight test requires explicit tolerances <= .05 m, .03 m, 5 deg")
    if args.flight_test or args.airborne_flight_test:
        if not args.heading_confirmed:
            raise RuntimeError("Manual heading confirmation required for flight test")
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
    if args.airborne_flight_test or args.visual_docking:
        if plan != make_plan(args) or limits != make_reference_limits(args):
            raise RuntimeError("Flight test plan or limits differ from reviewed request")
    if not (args.heading_confirmed and args.site_confirmed is True and sys.stdin.isatty()
            and all(HANDOVER_VERIFIED.get(n) is True for n in fleet.vehicle_names)):
        raise RuntimeError("Original flight authorization requirements not met")
    console = (TerminalConsole(plan.leader_vehicle_id, plan.follower_vehicle_id)
               if args.console == "tui" else LineConsole())
    if isinstance(console, TerminalConsole):
        console.validate_terminal()
    _run_session(fleet, world, plan, guard, args, limits, visual_trial_config(args), console=console)


def _run_session(fleet, world, plan, guard, args, limits, params, *, console=None, web_session=None):
    """One owner of the PX4 poll loop and sender, independent of browser polling."""
    if (console is None) == (web_session is None):
        raise ValueError("Select one operator interface")
    if web_session is not None and not (
            isinstance(plan, SavedRelativeRoute) and params is not None
            and plan is web_session.plan and args is web_session.settings
            and type(args.leader_on_ground) is bool
            and web_session.summary["leader_mode"] == ("ground" if args.leader_on_ground else "airborne_position")
            and args.offboard_mode in ("manual", "auto")
            and web_session.summary["offboard_mode"] == args.offboard_mode
            and set(fleet.vehicle_names) == {plan.leader_vehicle_id, plan.follower_vehicle_id}
            and RESET_INTERLOCK_TESTED and all(web_session.handover_verified(n) for n in fleet.vehicle_names)):
        raise RuntimeError("Web session authorization requirements not met")
    if web_session is not None:
        position_age_ms, yaw_age_ms = args.position_age_ms, args.yaw_age_ms
        # The general monitor must not silently clamp the WebUI position limit to 3 s.
        # Heartbeat, reset and estimator timeouts stay independent.
        monitor = SafetyMonitor(SafetyConfig(
            position_timeout_ms=max(SafetyConfig.position_timeout_ms, position_age_ms),
            heartbeat_timeout_ms=args.heartbeat_timeout_ms, landed_timeout_ms=args.landed_timeout_ms,
            estimator_timeout_ms=args.estimator_timeout_ms, reset_timeout_ms=args.reset_timeout_ms))
        # Transform activation and updates must use the very same odometry age.
        world.reset_timeout_ms = args.reset_timeout_ms
    else:
        position_age_ms = yaw_age_ms = args.feedback_age_ms
        monitor = SafetyMonitor()
    allow_takeoff = web_session is not None and args.leader_on_ground
    auto_switch = web_session is not None and args.offboard_mode == "auto"
    hover_limits = args.limits() if web_session is not None else {}
    hover = (HoverReadiness(position_rejection_reason="POSITION_COORDINATES_INVALID",
                            allow_takeoff=allow_takeoff, **hover_limits)
             if args.leader_on_ground else None)
    airborne_entry = (None if args.leader_on_ground else AirborneEntryReadiness(
        guard, hover_limits=hover_limits if web_session is not None else None))

    def check_entry_hover(ls, lf, lc, fs, ff, fc, now):
        # Reuse the original dwell and displacement anchors through prestream,
        # manual waiting and the poll that first observes follower Offboard.
        handover = ff.offboard is True
        if args.leader_on_ground:
            if web_session is not None and not web_session.takeoff_height_ok:
                return hover.reject("TAKEOFF_HEIGHT")
            ready = hover.update(fs, ff, fc, guard.check_target(fs.world.position),
                                 now_ns=now, handover=handover,
                                 waiting_offboard=nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD)
        else:
            ready = airborne_entry.update(
                leader_state=ls, leader_feedback=lf, leader_safety=lc,
                follower_state=fs, follower_feedback=ff, follower_safety=fc,
                now_ns=now, follower_handover=handover,
                waiting_offboard=web_session is not None and nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD)
        # Even during dwell or on a duplicate position poll, stale yaw must
        # invalidate the affected anchor before it can qualify for handover.
        if web_session is not None:
            ready = web_session.check_entry_yaw(nav, ls, fs, now, hover, airborne_entry) and ready
        return ready

    client = fleet.get_client(plan.follower_vehicle_id)
    unload_enabled = web_session is not None and web_session.unload.enabled
    xyz = web_session.position_alignment if web_session is not None else None
    visual_limits = (dict(tracking_limit_m=args.tracking_limit_m, takeover_timeout_s=args.takeover_timeout_s,
                          yaw_no_progress_s=args.yaw_no_progress_s, integration_gap_ms=args.integration_gap_ms,
                          recover_stream_loss=True, limit_wait=args.limit_wait, limit_duration=args.limit_duration)
                     if web_session is not None else {})
    trial = (None if params is None else RelativeVisualYawTrial(
        params,tag_id=args.tag_id,duration_s=args.duration_s, position=xyz,
        wait_s=args.wait_s if web_session is not None else VISION_WAIT_S,
        yaw_enabled=web_session.yaw_enabled if web_session else True,
        yaw_target_deg=web_session.yaw_target_deg if web_session else 0., **visual_limits))
    stream_limits = {} if web_session is None else dict(
        final_yaw_limits=args.final_yaw_limits(),
        prestream_timeout_s=args.prestream_timeout_s, unload_protection=args,
        stream_options=dict(frequency_hz=args.setpoint_hz, max_gap_ms=args.send_gap_ms,
                            prestream_duration_s=args.prestream_duration_s,
                            min_prestream_count=args.prestream_count))
    nav = RelativeNavigator(plan,world.transforms[plan.follower_vehicle_id],guard,
                            client.send_local_position_target,limits,
                            visual_trial=trial,
                            unload_sender=client.send_unload_target if unload_enabled else None,
                            unload_frame=web_session.unload_frame if unload_enabled else None,
                            allow_takeoff=allow_takeoff,
                            point_arrivals=web_session.point_rules if web_session is not None else None,
                            mode_timeout_s=args.offboard_wait_s if web_session is not None else None,
                            **stream_limits)
    receiver = vision = flight_log = None
    try:
        if web_session is not None and web_session.cancelled():
            return "GROUND_CANCELLED"
        if trial is not None:
            from vision.read_only_receiver import ReadOnlyVisionReceiver
            from vision.target_stream import LatestVisionTarget
            if web_session is None:
                from scripts.relative_flight_log import RelativeFlightLog
                flight_log = RelativeFlightLog(args.log)
            frame_limits = args.frame_limits() if web_session is not None else dict(max_age_ms=params.max_age_ms)
            if unload_enabled and web_session.unload_mode == "auto":
                frame_limits["power_timeout_ms"] = args.unload_request_ms
            vision = LatestVisionTarget(**frame_limits, require_positive_depth=xyz is not None)
            receiver = (ReadOnlyVisionReceiver(vision, timeout_s=args.sse_timeout_s,
                                               reconnect_s=args.sse_reconnect_s)
                        if web_session is not None else ReadOnlyVisionReceiver(vision))
            receiver.start()
        fleet.open()
        if web_session is not None:
            prepared = prepare_pair(world, fleet, plan, monitor, position_age_ms,
                                    yaw_age_ms=yaw_age_ms, cancelled=web_session.cancelled,
                                    timeout_s=args.prepare_timeout_s)
            if unload_enabled and not web_session.cancelled():
                if not client.set_message_interval(mav.MAVLINK_MSG_ID_ATTITUDE_TARGET, 20):
                    raise RuntimeError("UNLOAD_TELEMETRY_REQUEST_FAILED")
            web_session.review_ground(world, fleet, monitor, guard, prepared, vision)
            flight_log = web_session.open_log()
            # A reset still needs two closely spaced odometry samples.
            world.reset_review = FlightResetReview(args.reset_pair_gap_ms, position_m=args.reset_position_m,
                                                    yaw_deg=args.reset_yaw_deg)
        else:
            prepared = prepare_pair(world,fleet,plan,monitor,args.feedback_age_ms)
        if web_session is None and (args.flight_test or args.airborne_flight_test):
            # Recheck coordinates before asking for manual takeoff; actual
            # hover endpoints are checked again before follower authorization.
            leader_ground, follower_ground = prepared[0][0], prepared[1][0]
            check_trial_endpoints(plan,leader_ground,follower_ground,guard)
            print("[TEST] Unvalidated relative flight candidate; pilot retains RC control")
        if web_session is None and args.airborne_flight_test:
            print("[TEST] Airborne leader remains under manual Position control; follower only receives setpoints")
            print("[TEST] Keep the leader in a stable hover for this initial trial; no verified path clearance")
        if args.leader_on_ground:
            modes = "Position or Takeoff" if allow_takeoff else "Position"
            print(f"[ACTION] Keep leader powered and disarmed; establish follower {modes} hover")
        else:
            print("[ACTION] Manually establish Position hover on both aircraft")
        deadline = time.monotonic() + (args.hover_timeout_s if web_session is not None else 60)
        while time.monotonic()<deadline:
            if web_session is not None and web_session.cancelled():
                return "GROUND_CANCELLED"
            world.update_many(fleet.poll(timeout=.005))
            hover_obs = vision.observation() if web_session is not None else None
            now = time.monotonic_ns()
            (leader,ls,lf,lc),(follower,fs,ff,fc) = read_pair(
                world,fleet,plan,monitor,now,position_age_ms,yaw_age_ms)
            if not (hover_mode_allowed(ff, allow_takeoff=allow_takeoff) and ff.offboard is False):
                raise RuntimeError("Unexpected follower mode before entry")
            if allow_takeoff:
                ff = web_session.entry_feedback(fs, ff, now)
            if args.leader_on_ground:
                if not leader_reference_ready(lf,on_ground=True):
                    raise RuntimeError("Ground leader must remain disarmed and on ground")
            else:
                if not (lf.heartbeat_fresh and lf.landed_state_fresh and lf.main_mode==3
                        and lf.offboard is False):
                    raise RuntimeError("Leader must stay in Position before entry")
            hover_ready = check_entry_hover(ls, lf, lc, fs, ff, fc, now)
            if web_session is not None:
                web_session.report_hover(now, deadline, leader, follower, ls, fs, lf, ff,
                                         hover, hover_obs, entry=airborne_entry)
            if leader_reference_ready(lf,on_ground=args.leader_on_ground) and hover_ready:
                if web_session is not None or args.flight_test or not args.leader_on_ground:
                    check_hover_endpoints(plan, leader, follower, guard)
                auth = evaluate_relative_flight_authorization(fs,ff,fc,guard.check_target(fs.world.position),
                    allow_takeoff=allow_takeoff,
                    site_confirmed=("site" in web_session.confirmations if web_session is not None
                                    else args.site_confirmed),
                    heading_confirmed=("heading" in web_session.confirmations if web_session is not None
                                       else args.heading_confirmed),
                    manual_authorized=(web_session.authorized if web_session is not None
                                       else execution_requested(args)),
                    reset_monitor_verified=RESET_INTERLOCK_TESTED,
                    handover_verified=(web_session.handover_verified(plan.follower_vehicle_id)
                                       if web_session is not None else HANDOVER_VERIFIED[plan.follower_vehicle_id]),
                    stable_hover=hover_ready)
                nav.start(leader,follower,ff,auth,now_ns=now,
                          follower_sample_ns=fs.world.timestamp.receive_time_ns)
                break
        else:
            raise RuntimeError("Follower hover timeout" if args.leader_on_ground else "Dual Position hover timeout")
        if isinstance(console, TerminalConsole):
            console.open()
        origin_ns = now
        # A handover between ticks can change the trajectory origin before
        # the next transmission. CSV prior tracking still uses the last TX.
        prior_reference = nav.reference
        while not nav.terminated:
            # Poll feedback continuously, but do not sleep past the next
            # scheduled target/send deadline if there is no incoming telemetry.
            until_send = max(0.0,(nav.streamer.next_send_ns-time.monotonic_ns())/1e9)
            messages = fleet.poll(timeout=min(.005,until_send))
            world.update_many(messages)
            if unload_enabled and nav.unload is None:
                web_session.thrust.receive(messages)
            # Snapshot first; then use a shared monotonic tick no earlier than
            # the observed local receipt timestamp.
            observation = vision.observation() if vision is not None else None
            now = time.monotonic_ns()
            (leader,ls,lf,lc),(follower,fs,ff,fc) = read_pair(
                world,fleet,plan,monitor,now,position_age_ms,yaw_age_ms)
            if not leader_reference_ready(lf,on_ground=args.leader_on_ground):
                raise RuntimeError("Ground leader state invalid" if args.leader_on_ground
                                   else "Leader Position feedback lost")
            if web_session is not None:
                if allow_takeoff and (nav.entry is None or web_session.awaiting_in_air):
                    ff = web_session.entry_feedback(fs, ff, now)
                command = web_session.command(nav, ls, fs, ff, now)
            else:
                command = console.poll_command()
            if command is OperatorCommand.STOP:
                nav.stop("OPERATOR_STOP",now_ns=now)
                break
            hover_ready = None
            if nav.entry is None:
                hover_ready = check_entry_hover(ls, lf, lc, fs, ff, fc, now)
                if auto_switch:
                    web_session.check_offboard_reply(client, messages, fs, ff, hover_ready, now)
                if (ff.offboard and hover_ready
                        and (web_session is not None or args.flight_test or not args.leader_on_ground)):
                    check_hover_endpoints(plan, leader, follower, guard)
            trim = web_session.take_trim(nav, ff, now) if web_session is not None else None
            trim_count = nav.trim_count
            def update(*, capture=None):
                return nav.update(leader, follower, ff, now_ns=now, trim=trim, capture=capture,
                           follower_sample_ns=fs.world.timestamp.receive_time_ns,
                           leader_sample_ns=ls.world.timestamp.receive_time_ns,
                           follower_yaw_ns=fs.attitude.euler_timestamp.receive_time_ns,
                           leader_yaw_ns=ls.attitude.euler_timestamp.receive_time_ns,
                           follower_velocity=fs.world.velocity,
                           hover_ready=hover_ready,
                           next_requested=command is OperatorCommand.NEXT,
                           vision_observation=observation)
            sent = (web_session.update_navigation(nav, fs, ff, now, update, observation)
                    if unload_enabled or (web_session is not None and trial.recovery is not None)
                    else update())
            if sent and flight_log is not None:
                flight_log.record(now=now, origin=origin_ns, tx_ns=time.monotonic_ns(),
                                  nav=nav, prior=prior_reference, leader=leader, follower=follower,
                                  ls=ls, fs=fs, obs=observation,
                                  auto_unload_state=web_session.auto_unload_state if unload_enabled else None,
                                  reset_review=world.reset_review if web_session is not None else None)
                prior_reference = nav.reference
            if web_session is not None:
                if auto_switch and sent and nav.entry is None:
                    web_session.request_offboard_if_ready(nav, client, leader, follower, ls, fs, ff, now)
                # The logged TX used the previous goal. Commit only after a
                # successful tick so faults and manual takeover always win.
                if (sent and isinstance(trim, VisualTrim) and web_session.authorized
                        and trim.index == nav.sequence.active_index and not nav.terminated
                        and trial.trim_reading(trim, observation)):
                    nav.trim_count += 1
                web_session.report_navigation(now, leader, follower, ls, fs, lf, ff, nav, observation,
                                              entry=airborne_entry, hover=hover)
                if trim is not None:
                    web_session.finish_trim(nav.trim_count != trim_count)
            else:
                console.report(nav,follower,now_ns=now)
        if isinstance(console, TerminalConsole):
            console.close()
        print("Session result:",nav.reason)
        if trial is not None:
            print("Visual stage:",trial.phase,trial.reason,
                  "OffsetDeg:",round(trial.offset_deg,3),
                  "TX:",nav.streamer.get_statistics())
        if nav.reason not in ("MODE_EXIT","OPERATOR_STOP","UNLOAD_DISARMED"):
            raise RuntimeError("Relative session ended: "+nav.reason)
        return nav.reason
    finally:
        if web_session is not None:
            web_session.stopped_ns = time.monotonic_ns()
        try:
            nav.stop()
            fleet.close()
        finally:
            try:
                if receiver is not None:
                    receiver.stop()
            finally:
                try:
                    if flight_log is not None:
                        flight_log.close()
                        if web_session is not None:
                            web_session.log_closed(flight_log)
                finally:
                    if isinstance(console, TerminalConsole):
                        console.close()
                    print("[STOP] Position transmission stopped; use RC takeover / native failsafe")


def preview_ground_endpoints(plan, leader, follower):
    """Illustrative endpoints from supplied poses, not later Offboard capture."""
    return preview_mixed_route(plan, leader, follower)[1:]


def check_trial_endpoints(plan, leader, follower, guard):
    if isinstance(plan, SavedRelativeRoute):
        for i, target in enumerate(preview_targets(leader, follower, plan.points), 1):
            result = guard.check_target(target.position_m)
            if not result.accepted:
                raise RuntimeError(f"P{i}: " + "|".join(result.reasons))
        return
    for stage,target in preview_ground_endpoints(plan,leader,follower):
        result = guard.check_target(target.world_position_m)
        if not result.accepted:
            raise RuntimeError(stage+": "+"|".join(result.reasons))


def check_hover_endpoints(plan, leader, follower, guard):
    """Check every endpoint. Only the fixed CLI trial declares an ASCEND stage.

    A WebUI waypoint specifies a relative Z or an entry hold. Its name,
    heading and index never impose a direction of vertical travel.
    """
    check_trial_endpoints(plan, leader, follower, guard)
    if isinstance(plan, SavedRelativeRoute):
        return
    if leader.position_m.z + plan.upper_height_m <= follower.position_m.z:
        raise RuntimeError("Requested ascent endpoint is not above current hover")


def position_target_counts(fleet):
    """Only a missing counter in a valid message_counts snapshot means zero."""
    stats = fleet.get_statistics()
    counts = {}
    for name in fleet.vehicle_names:
        try:
            messages = stats[name]["message_counts"]
        except (KeyError, TypeError) as exc:
            raise RuntimeError(f"{name}: missing message_counts") from exc
        if not isinstance(messages, dict):
            raise RuntimeError(f"{name}: invalid message_counts")
        count = messages.get("TX_LOCAL_POSITION_TARGET", 0)
        if type(count) is not int or count < 0:
            raise RuntimeError(f"{name}: invalid TX_LOCAL_POSITION_TARGET count")
        counts[name] = count
    return counts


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
        counts = position_target_counts(fleet)
        print("Position targets sent:", counts)
        if any(counts.values()):
            raise RuntimeError("Unexpected position transmission during ground check")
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
        print("Preview only: actual stage entry XY/yaw and live leader height may differ; no clearance assurance")
        for stage, target in preview_mixed_route(plan, leader, follower):
            result = guard.check_target(target.world_position_m)
            print(stage,"WORLD:",target.world_position_m.as_tuple(),
                  "YawDeg:",math.degrees(target.world_yaw_rad),
                  "Coordinates:","PASS" if result.accepted else "|".join(result.reasons))
        check_hover_endpoints(plan,leader,follower,guard)
    finally:
        # Report position transmission counts on both success and failure.
        try:
            counts = position_target_counts(fleet)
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
        if args.feedback_age_ms is not None:
            print(f"Both aircraft: maximum PX4 position and yaw receive age {args.feedback_age_ms:g} ms")
        for name in fleet.vehicle_names:
            client = fleet.get_client(name)
            print(name,client.local_address,"->",client.remote_address)
        print("Plan:",plan)
        if args.visual_docking:
            print("VISUAL DOCKING: relative FLU (m), yaw (deg), diagonal final descent")
            for stage, point in zip(MixedSequenceReview(0).labels, mixed_route(plan)):
                print(stage, point)
        if args.visual_yaw:
            print("[VISION] Automatic final measured arrival; only relative yaw corrected")
            print("[VISION] Camera mother body_5 / Tag follower body_4")
            print("[VISION] Candidate parameters:",visual_trial_config(args))
        print("Stages:", *MixedSequenceReview(len(plan.waypoints)).labels)
        if args.check_ground:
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
