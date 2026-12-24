"""Explicit body_4 only visual-yaw hover first-flight candidate.

Default preview is offline. --check-ground reads disarmed flight feedback and
vision only; --flight-test requires separate operator confirmations. Never
arms, changes mode, or connects to a mother aircraft.
"""
import argparse
import csv
import math
from pathlib import Path
import tempfile
import sys
import time

from communication.fleet_manager import FleetManager
from controller.flight_feedback import read_flight_feedback
from controller.hover_readiness import HoverReadiness
from controller.relative_visual_yaw import visual_timing_ns
from controller.visual_yaw_hover import HoverSample, VisualYawHoverSession
from safety.safety_monitor import SafetyConfig, SafetyMonitor
from safety.target_guard import TargetGuard
from scripts.run_body_4 import load_flight_bounds, evaluate_flight_authorization
from scripts.run_uav_target import (HANDOVER_VERIFIED, RESET_INTERLOCK_TESTED,
                                    load_transform, make_single_config,
                                    verify_vehicle_endpoint, wait_ready)
from state.state_manager import StateManager
from state.world_state_manager import WorldStateManager
from state.yaw_state import read_yaw_feedback
from vision.read_only_receiver import ReadOnlyVisionReceiver
from vision.target_stream import LatestVisionTarget
from vision.yaw_alignment_preview import VisualYawParameters, VisualYawPreview

NAME="body_4"
FEEDBACK_AGE_MS=200
CANDIDATE_PARAMS=dict(sign=-1,gain_per_s=1.0,filter_tau_s=.25,deadband_deg=.5,
                      max_rate_deg_s=5.0,max_offset_deg=15.0)


def parse_args(argv=None, *, absolute_target=False):
    p=argparse.ArgumentParser(description=(
        "Absolute body_4 target then visual yaw" if absolute_target else __doc__))
    if absolute_target:
        p.add_argument("--vehicle",choices=(NAME,),required=True)
        p.add_argument("--x",type=float,required=True)
        p.add_argument("--y",type=float,required=True)
        p.add_argument("--z",type=float,required=True)
        p.add_argument("--yaw-deg",type=float,required=True)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument("--check-ground",action="store_true")
    mode.add_argument("--flight-test",action="store_true")
    p.add_argument("--tag-id",type=int,default=0)
    p.add_argument("--vision-sign",type=int,choices=(-1,1))
    p.add_argument("--gain-per-s",type=float)
    p.add_argument("--filter-tau-s",type=float)
    p.add_argument("--deadband-deg",type=float)
    p.add_argument("--max-yaw-rate-deg-s",type=float)
    p.add_argument("--max-offset-deg",type=float)
    p.add_argument("--duration-s",type=float)
    p.add_argument("--heading-confirmed",action="store_true")
    p.add_argument("--site-confirmed",action="store_true")
    p.add_argument("--vision-recovery-confirmed",action="store_true")
    p.add_argument("--log",type=Path)
    return p.parse_args(argv)


def parameters(args, *, verified_web_sign=None, web_flight=False):
    values=dict(sign=args.vision_sign,gain_per_s=args.gain_per_s,
                filter_tau_s=args.filter_tau_s,deadband_deg=args.deadband_deg,
                max_rate_deg_s=args.max_yaw_rate_deg_s,max_offset_deg=args.max_offset_deg)
    if args.tag_id<0:
        raise ValueError("Tag ID must be nonnegative")
    if args.flight_test:
        if not (args.heading_confirmed and args.site_confirmed and args.vision_recovery_confirmed
                and args.duration_s is not None and args.log is not None
                and all(v is not None for v in values.values())):
            raise RuntimeError("First flight requires explicit direction, gains, limits, duration, new log path and confirmations")
        if values["sign"] != -1 and not (verified_web_sign == 1 and values["sign"] == 1):
            raise ValueError("This candidate is limited to the measured body_4 direction -1")
    params=VisualYawParameters(**{k:CANDIDATE_PARAMS[k] if v is None else v for k,v in values.items()},
                               max_age_ms=getattr(args, "vision_age_ms", FEEDBACK_AGE_MS))
    if not web_flight and (params.max_offset_deg >= 180 or params.deadband_deg >= 180):
        raise ValueError("Invalid visual yaw parameter")
    if args.flight_test:
        if (params.filter_tau_s < .25 or params.deadband_deg < .5
                or not web_flight and (params.gain_per_s > 1 or params.max_rate_deg_s > 5
                                       or params.max_offset_deg > 15)):
            raise ValueError("First-flight parameters exceed the existing shadow calculation envelope")
        # Only the WebUI uses the saved relative mission's independent visual timers.
        if web_flight:
            visual_timing_ns(args.wait_s, args.duration_s)
        elif not math.isfinite(args.duration_s) or not 0 < args.duration_s <= 30:
            raise ValueError("First-flight duration must be in (0, 30] seconds")
    return params


def ground_recovery(poll,client,params,tag_id):
    """Require observed valid -> invalid -> fresh valid; no position sender."""
    print("[ACTION] Keep body_4 disarmed. Show Tag, obscure it, then show it again.")
    deadline=time.monotonic()+60
    next_tick=0
    preview=None
    seen_valid=False
    seen_invalid=False
    frozen=None
    continuity=None
    next_report=0
    while time.monotonic()<deadline:
        state,fb,sample,obs,check,yaw=poll()
        if not (fb.armed is False and fb.airborne is False and fb.offboard is False
                and fb.heartbeat_fresh and fb.landed_state_fresh and check.ready):
            raise RuntimeError("Ground state invalid")
        if sample.now_ns<next_tick:
            continue
        next_tick=sample.now_ns+50_000_000
        if preview is None:
            preview=VisualYawPreview(math.degrees(sample.yaw_world_rad),params)
        if continuity is not None and continuity!=obs.continuity:
            preview.pause("SOURCE_DISCONTINUITY")
        continuity=obs.continuity
        issue=obs.yaw_rejection(sample.now_ns,params.max_age_ms,tag_id)
        if not issue:
            result=preview.update(valid=True,error_deg=obs.sample.yaw_error_deg,
                                  receipt_ns=obs.receipt_ns,now_ns=sample.now_ns)
            if not seen_valid:
                print("[PASS] Real valid vision sample; now obscure the Tag")
                seen_valid=True
            if seen_invalid:
                if result["reason"]!="PRIMED_NO_INTEGRATION" or result["offset_deg"]!=frozen:
                    raise RuntimeError("Invalid visual recovery behavior")
                if client.stats["TX_LOCAL_POSITION_TARGET"]!=0:
                    raise RuntimeError("Unexpected position transmission")
                print("[PASS] Fresh recovery primed without catch-up")
                print("[PASS] Ground recovery; position targets sent: 0")
                return
        else:
            preview.pause(issue)
            if seen_valid and not seen_invalid and obs.reason=="INVALID_TARGET":
                seen_invalid=True
                frozen=preview.offset_deg
                print("[PASS] Board invalid target; correction frozen; show Tag again")
        if sample.now_ns>=next_report:
            print("WORLD yaw:",round(yaw.world_yaw_deg,3),"PX4 yaw:",round(yaw.local_yaw_deg,3),
                  "timing:",obs.timing_mode,"rx_ms:",obs.rx_age_at_ms(sample.now_ns),
                  "vision:",issue or "VALID","error:",None if issue else obs.sample.yaw_error_deg,
                  "offset:",round(preview.offset_deg,3),flush=True)
            next_report=sample.now_ns+1_000_000_000
    raise RuntimeError("Ground recovery incomplete: need observed valid -> INVALID_TARGET -> valid Tag")


def fly(poll,client,params,args,guard,transform,verified):
    hover=HoverReadiness()
    print("[ACTION] Manual Position hover within verified single-aircraft area")
    deadline=time.monotonic()+60
    next_report=0
    while time.monotonic()<deadline:
        state,fb,sample,obs,check,yaw=poll()
        if not (fb.heartbeat_fresh and fb.landed_state_fresh and fb.main_mode==3 and fb.offboard is False):
            raise RuntimeError("Position mode and fresh flight feedback required")
        position_check=guard.check_target(state.world.position,frame=state.world.frame)
        stable=hover.update(state,fb,check,position_check,now_ns=sample.now_ns)
        issue=obs.yaw_rejection(sample.now_ns,params.max_age_ms,args.tag_id)
        if issue:
            hover.reject("VISION_NOT_READY")
            stable=False
        if sample.now_ns>=next_report:
            print("Position:",sample.position.as_tuple(),"Hover stable:",round(hover.stable_time_s,2),
                  "Vision:",issue or "VALID","Ready:",check.ready,flush=True)
            next_report=sample.now_ns+1_000_000_000
        if stable:
            break
    else:
        raise RuntimeError("Position hover with valid vision timeout")
    authorization=evaluate_flight_authorization(
        state=state,feedback=fb,safety_result=check,position_check=position_check,
        bounds_verified=verified,heading_confirmed=args.heading_confirmed,
        manual_authorized=args.flight_test,reset_monitor_verified=RESET_INTERLOCK_TESTED,
        handover_verified=HANDOVER_VERIFIED[NAME],stable_hover=stable)
    if not authorization.authorized:
        raise RuntimeError("Authorization denied: "+str(authorization.reasons))
    session=VisualYawHoverSession(transform,guard,client.send_local_position_target,params,
                                  tag_id=args.tag_id,control_duration_s=args.duration_s)
    # Exclusive create: never overwrite a prior flight's log.
    with args.log.open("x",newline="",encoding="utf-8") as stream:
        cols=["elapsed_s","phase","reason","actual_x","actual_y","actual_z",
              "hold_x","hold_y","hold_z","actual_world_yaw_deg","actual_px4_yaw_deg",
              "command_world_yaw_deg","vision_error_deg","vision_age_ms","offset_deg","tx_count",
              "vision_timing_mode","vision_rx_age_ms","vision_backlog_ms"]
        writer=csv.writer(stream)
        writer.writerow(cols)
        session.start(sample,obs,authorized=authorization.authorized)
        origin=sample.now_ns
        previous_phase=None
        try:
            while session.phase!="ABORTED":
                state,fb,sample,obs,check,yaw=poll()
                sent=session.update(sample,obs)
                if session.phase!=previous_phase:
                    print("[PHASE]",session.phase,session.reason,flush=True)
                    if session.phase=="WAIT_OFFBOARD":
                        print("[ACTION] Manually switch RC to Offboard",flush=True)
                    elif session.phase=="VISUAL_YAW":
                        print("[LOCKED XYZ]",session.anchor.as_tuple(),flush=True)
                    elif session.phase=="TAKEOVER_HOLD":
                        print("[ACTION] Switch RC back to Position now",flush=True)
                    previous_phase=session.phase
                if sent:
                    writer.writerow([(sample.now_ns-origin)/1e9,session.phase,session.reason,
                                     *sample.position.as_tuple(),*session.anchor.as_tuple(),
                                     yaw.world_yaw_deg,yaw.local_yaw_deg,math.degrees(session.yaw_world_rad),
                                     None if obs.sample is None else obs.sample.yaw_error_deg,obs.age_at_ms(sample.now_ns),
                                     None if session.preview is None else session.preview.offset_deg,
                                     session.streamer.sent_count,obs.timing_mode,
                                     obs.rx_age_at_ms(sample.now_ns),obs.backlog_ms])
                if sample.now_ns>=next_report:
                    print("Yaw actual:",round(yaw.world_yaw_deg,2),
                          "Yaw target:",round(math.degrees(session.yaw_world_rad),2),
                          "Vision error:",None if obs.sample is None else round(obs.sample.yaw_error_deg,2),
                          "TX:",session.streamer.sent_count,flush=True)
                    stream.flush()
                    next_report=sample.now_ns+1_000_000_000
        finally:
            session.streamer.stop()
            print("[STOP]",session.reason or "OPERATOR_OR_RUNTIME_EXIT",
                  session.streamer.get_statistics(),flush=True)
            print("[ACTION] Pilot retains RC control; native Offboard-loss behavior unchanged")
        if session.reason!="MODE_EXIT":
            raise RuntimeError("Trial ended: "+session.reason)


def main(argv=None):
    args=parse_args(argv)
    params=parameters(args)
    print("Mission: SINGLE_BODY4_VISUAL_YAW_HOVER")
    print("Mother aircraft: NOT CONNECTED")
    print("Only yaw is vision-controlled; WORLD_FLU XYZ captured at observed Offboard handover")
    print("Candidate parameters:",params)
    if not (args.check_ground or args.flight_test):
        print("[PASS] Offline preview; no vision sockets, MAVLink or setpoints")
        return
    if args.flight_test and not sys.stdin.isatty():
        raise RuntimeError("Interactive pilot terminal required for first flight")
    transform=load_transform(NAME)
    bounds,verified=load_flight_bounds()
    if args.flight_test and verified is not True:
        raise RuntimeError("Existing absolute single-aircraft flight bounds unverified")
    guard=TargetGuard(bounds)
    monitor=SafetyMonitor(SafetyConfig(position_timeout_ms=FEEDBACK_AGE_MS))
    vision=LatestVisionTarget(max_age_ms=FEEDBACK_AGE_MS)
    receiver=ReadOnlyVisionReceiver(vision)
    with tempfile.TemporaryDirectory() as directory:
        cfgpath=Path(directory)/"vehicles.json"
        cfg=make_single_config(cfgpath,NAME)
        fleet=FleetManager(str(cfgpath))
        client=verify_vehicle_endpoint(fleet,NAME,cfg)
        world=WorldStateManager(StateManager(fleet),"config/transforms.json")
        print("Endpoint:",client.local_address,"->",client.remote_address)
        try:
            fleet.open()
            receiver.start()
            initial,_,_=wait_ready(NAME,fleet,world,monitor)
            reset=initial.reset.odometry_reset_counter
            def poll():
                world.update_many(fleet.poll(timeout=.005))
                state=world.get_state(NAME)
                obs=vision.observation()
                now=time.monotonic_ns()
                fb=read_flight_feedback(state,now)
                if not world.is_active(NAME) or state.reset.odometry_reset_counter!=reset:
                    raise RuntimeError("World transform or reset baseline lost")
                check=monitor.check_state(state,now)
                yaw=read_yaw_feedback(state,transform,now_ns=now,timeout_ms=FEEDBACK_AGE_MS)
                sample=HoverSample(now,state.world.position,yaw.world_yaw_rad,
                                   fb.main_mode,fb.armed is True,fb.airborne is True,
                                   check.ready and fb.heartbeat_fresh and fb.landed_state_fresh)
                return state,fb,sample,obs,check,yaw
            if args.check_ground:
                ground_recovery(poll,client,params,args.tag_id)
            else:
                fly(poll,client,params,args,guard,transform,verified)
        finally:
            try:
                fleet.close()
            finally:
                receiver.stop()
            print("[STOP] Position transmission stopped")
            print("Position targets sent:",client.stats["TX_LOCAL_POSITION_TARGET"])


if __name__=="__main__":
    main()
