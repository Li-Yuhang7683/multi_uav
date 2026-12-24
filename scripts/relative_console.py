"""Operator-facing relative-navigation interface; no transport or flight authority."""
from dataclasses import dataclass
from enum import Enum
import math
import select
import sys


class OperatorCommand(Enum):
    NEXT = "next"
    STOP = "stop"


def parse_command(line):
    """Preserve the original line-console semantics (including blank/EOF stop)."""
    command = line.strip().lower()
    if command == "next":
        return OperatorCommand.NEXT
    if command in ("stop", ""):
        return OperatorCommand.STOP
    return None


def display_phase(navigator):
    """Reflect prompt changes immediately without changing the Offboard FSM."""
    phase = navigator.fsm.phase.value
    if phase in ("PRESTREAM", "WAIT_OFFBOARD") and not navigator.hover_ready:
        return "HOVER_RECHECK"
    if phase == "HOLD" and getattr(navigator, "takeover_pose", None) is not None:
        return "TAKEOVER_HOLD"
    if phase == "HOLD" and getattr(getattr(navigator, "visual", None), "recovery", None) is not None:
        return "WAIT_VISUAL_RECOVERY"
    return phase


@dataclass(frozen=True)
class RelativeStatus:
    """Display-only snapshot; never pass it back as navigation feedback."""
    phase: str
    active_stage: str | None
    next_stage: str | None
    within: bool
    destination: tuple | None
    reference: tuple | None
    target_error_m: float | None
    tracking_error_m: float | None
    sent: int
    max_send_gap_ms: float
    vision_phase: str | None = None
    vision_reason: str = ""
    vision_error_deg: float | None = None
    vision_offset_deg: float | None = None
    hold_yaw_deg: float | None = None
    takeover_remaining_s: float | None = None
    final_progress: str = ""
    yaw_limit_progress: str = ""

    @classmethod
    def capture(cls, navigator, follower):
        destination = (navigator.target.as_tuple()
                       if navigator.target is not None else None)
        reference = (navigator.reference.as_tuple()
                     if navigator.reference is not None else None)
        actual = follower.position_m.as_tuple()
        vision = getattr(navigator, "visual", None)
        hold = getattr(navigator, "takeover_pose", None)
        gate = navigator.final_arrival if getattr(navigator, "checking_final_arrival", False) else None
        progress = ""
        if gate and gate.reason != "STABLE":
            progress = (f"Final stable {gate.stable_s:.2f}/{gate.limits.dwell_s:.2f} s"
                        f" | {gate.samples} pairs | {gate.reason}")
        yaw_progress = ""
        if vision and vision.phase == "VISUAL_YAW" and vision.preview.limit:
            window = vision.preview.limit.snapshot()
            yaw_progress = (f"Yaw limit | No progress {window['no_progress_s']:.2f}/"
                            f"{window['required_s']:.2f} s | {window['samples']} frames")
        return cls(
            phase=display_phase(navigator),
            active_stage=navigator.sequence.active_stage,
            next_stage=navigator.sequence.next_stage,
            within=navigator.within,
            destination=destination,
            reference=reference,
            target_error_m=math.dist(actual, destination) if destination is not None else None,
            tracking_error_m=math.dist(actual, reference) if reference is not None else None,
            sent=navigator.streamer.sent_count,
            max_send_gap_ms=navigator.streamer.get_statistics()["max_gap_ms"],
            vision_phase=vision.phase if vision is not None else None,
            vision_reason=vision.reason if vision is not None else "",
            vision_error_deg=vision.error_deg if vision is not None and hold is None else None,
            vision_offset_deg=vision.offset_deg if vision is not None else None,
            hold_yaw_deg=math.degrees(hold.yaw_rad) if hold is not None else None,
            takeover_remaining_s=navigator.takeover_remaining_s if hold is not None else None,
            final_progress=progress,
            yaw_limit_progress=yaw_progress,
        )


def _point_text(point):
    if point is None:
        return "None"
    x, y, z = point
    return f"Vector3(x={x}, y={y}, z={z})"


class LineConsole:
    """Legacy, canonical-TTY adapter. Full-screen/key input is a later phase.

    The caller continues to own polling deadlines, safety and stage acceptance.
    This adapter reads only after a zero-timeout readiness check and does not
    queue commands or perform any navigation action.
    """

    def __init__(self, *, stdin=None, output=None, select_fn=None):
        self.stdin = sys.stdin if stdin is None else stdin
        self.output = sys.stdout if output is None else output
        self.select_fn = select.select if select_fn is None else select_fn
        self.last_phase = None
        self.next_report_ns = 0

    def poll_command(self):
        if not self.select_fn([self.stdin], [], [], 0)[0]:
            return None
        return parse_command(self.stdin.readline())

    def report(self, navigator, follower, *, now_ns):
        phase = display_phase(navigator)
        if phase != self.last_phase:
            print("[PHASE]", phase, file=self.output)
            if phase == "HOVER_RECHECK":
                print("[ACTION] Stay in Position. Waiting for stable hover",
                      file=self.output, flush=True)
            if phase == "WAIT_OFFBOARD":
                print("[ACTION] Manually switch follower to Offboard",
                      file=self.output, flush=True)
            if phase == "TAKEOVER_HOLD":
                self.next_report_ns = now_ns
                print("[ACTION] WORLD_FLU XYZ and yaw fixed. RC takeover now.",
                      file=self.output, flush=True)
            if (phase == "HOLD" and navigator.entry is not None
                    and self.last_phase is not None):
                print("[ACTION] 'next' confirms the next stage when target is reached",
                      file=self.output)
            self.last_phase = phase

        if now_ns < self.next_report_ns:
            return
        status = RelativeStatus.capture(navigator, follower)
        print("Stage:", status.active_stage, "Next:", status.next_stage,
              "Within:", status.within, "Destination:", _point_text(status.destination),
              "Reference:", _point_text(status.reference),
              "TargetErrorM:", (round(status.target_error_m, 3)
                               if status.target_error_m is not None else None),
              "TrackingErrorM:", (round(status.tracking_error_m, 3)
                                 if status.tracking_error_m is not None else None),
              "Sent:", status.sent,
              "MaxSendGapMs:", round(status.max_send_gap_ms, 3),
              file=self.output, flush=True)
        if status.vision_phase is not None:
            print("Visual:",status.vision_phase,status.vision_reason,
                  "ErrorDeg:",status.vision_error_deg,"OffsetDeg:",status.vision_offset_deg,
                  file=self.output,flush=True)
        if status.final_progress:
            print(status.final_progress, file=self.output, flush=True)
        if status.yaw_limit_progress:
            print(status.yaw_limit_progress, file=self.output, flush=True)
        if status.takeover_remaining_s is not None:
            print("WORLD_FLU hold:", _point_text(status.destination),
                  f"Yaw: {status.hold_yaw_deg:+.2f} deg",
                  f"Hold left: {status.takeover_remaining_s:.2f} s",
                  file=self.output, flush=True)
        self.next_report_ns = now_ns + 1_000_000_000
