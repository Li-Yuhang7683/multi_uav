"""Opt-in body_4 absolute navigation followed by visual yaw at the exact target."""
import csv
import math
import sys
import time

from controller.visual_yaw_at_target import VisualYawAtTarget
from controller.visual_yaw_hover import HoverSample
from safety.safety_monitor import SafetyConfig, SafetyMonitor
from state.yaw_state import read_yaw_feedback
from vision.read_only_receiver import ReadOnlyVisionReceiver
from vision.target_stream import LatestVisionTarget
from scripts import run_uav_target
from scripts.run_uav_visual_yaw import parse_args, parameters, FEEDBACK_AGE_MS


def after_arrival(nav, state, feedback, now_ns, poll_once, vision, args, params, writer, stream):
    # Strict feedback for this new candidate; do not replay stale nav references.
    monitor = SafetyMonitor(SafetyConfig(position_timeout_ms=FEEDBACK_AGE_MS))
    if not (feedback.offboard is True and feedback.armed is True
            and feedback.airborne is True and feedback.heartbeat_fresh
            and feedback.landed_state_fresh and monitor.check_state(state, now_ns).ready):
        raise RuntimeError("Post-arrival state not ready")
    session = VisualYawAtTarget(nav, now_ns, params, tag_id=args.tag_id,
                                control_duration_s=args.duration_s)
    print("[LOCKED XYZ]", session.anchor.as_tuple(), flush=True)
    print("[PHASE] WAIT_VISUAL_TARGET; fresh post-arrival Tag required", flush=True)
    previous_phase = session.phase
    next_report = now_ns
    try:
        while not session.ended:
            state, fb, _ = poll_once()
            obs = vision.observation()
            now = time.monotonic_ns()
            # Preserve pilot mode-exit priority even if yaw telemetry has stopped.
            if fb.heartbeat_fresh and fb.offboard is False:
                session.stop("MODE_EXIT")
                break
            check = monitor.check_state(state, now)
            yaw = read_yaw_feedback(state, nav.transform, now_ns=now, timeout_ms=FEEDBACK_AGE_MS)
            sample = HoverSample(now, state.world.position, yaw.world_yaw_rad,
                                 fb.main_mode, fb.armed is True, fb.airborne is True,
                                 check.ready and fb.heartbeat_fresh and fb.landed_state_fresh
                                 and fb.offboard is True)
            sent = session.update(sample, obs)
            if session.phase != previous_phase:
                print("[PHASE]", session.phase, session.reason, flush=True)
                if session.phase == "TAKEOVER_HOLD":
                    print("[ACTION] Switch RC back to Position now", flush=True)
                previous_phase = session.phase
            if sent:
                writer.writerow([(now-now_ns)/1e9, session.phase, session.reason,
                                 *sample.position.as_tuple(), *session.anchor.as_tuple(),
                                 yaw.world_yaw_deg, yaw.local_yaw_deg,
                                 math.degrees(session.yaw_world_rad),
                                 None if obs.sample is None else obs.sample.yaw_error_deg,
                                 obs.age_at_ms(sample.now_ns), session.preview.offset_deg, session.streamer.sent_count,
                                 obs.timing_mode, obs.rx_age_at_ms(sample.now_ns), obs.backlog_ms])
            if now >= next_report:
                print("Yaw actual:", round(yaw.world_yaw_deg,2),
                      "Yaw target:", round(math.degrees(session.yaw_world_rad),2),
                      "Vision timing:", obs.rejection(now, params.max_age_ms,
                                                       not_before_ns=session.arrival_ns) or "OK",
                      "Vision error:", None if obs.sample is None else round(obs.sample.yaw_error_deg,2),
                      "TX:", session.streamer.sent_count, flush=True)
                stream.flush()
                next_report = now + 1_000_000_000
            time.sleep(.001)
    finally:
        print("[STOP] Visual target stage:", session.reason or "OPERATOR_OR_RUNTIME_EXIT",
              session.streamer.get_statistics(), flush=True)
    if session.reason != "MODE_EXIT":
        raise RuntimeError("Visual target stage ended: " + session.reason)
    return ("VISUAL_TRIAL_MODE_EXIT" if session.active_ns is not None
            else "MODE_EXIT_BEFORE_VISUAL_ACTIVATION")


def main(argv=None):
    args = parse_args(argv, absolute_target=True)
    params = parameters(args)
    target_args = ["--vehicle", args.vehicle, "--x", str(args.x),
                   "--y", str(args.y), "--z", str(args.z), "--yaw-deg", str(args.yaw_deg)]
    print("Mission: SINGLE_BODY4_ABSOLUTE_TARGET_THEN_VISUAL_YAW")
    print("Mother aircraft: NOT CONNECTED")
    print("Vision inactive until measured arrival; XYZ remains the specified target")
    print("Candidate parameters:", params)
    if args.check_ground:
        # The standalone visual-yaw ground entry validates real Tag loss/recovery.
        # This stage checks the absolute target and disarmed flight feedback only.
        return run_uav_target.main(target_args + ["--check-ground"])
    if not args.flight_test:
        return run_uav_target.main(target_args)
    if not sys.stdin.isatty():
        raise RuntimeError("Interactive pilot terminal required")

    vision = LatestVisionTarget(max_age_ms=FEEDBACK_AGE_MS)
    receiver = ReadOnlyVisionReceiver(vision)
    # Exclusive log creation before flight. Never overwrite a previous test.
    with args.log.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["elapsed_s","phase","reason","actual_x","actual_y","actual_z",
                         "hold_x","hold_y","hold_z","actual_world_yaw_deg","actual_px4_yaw_deg",
                         "command_world_yaw_deg","vision_error_deg","vision_age_ms","offset_deg","tx_count",
                         "vision_timing_mode","vision_rx_age_ms","vision_backlog_ms"])
        stream.flush()
        try:
            receiver.start()
            def extension(nav, state, fb, now_ns, poll_once):
                return after_arrival(nav, state, fb, now_ns, poll_once, vision,
                                     args, params, writer, stream)
            return run_uav_target.main(
                target_args + ["--heading-confirmed", "--execute"],
                arrival_extension=extension,
            )
        finally:
            receiver.stop()


if __name__ == "__main__":
    main()
