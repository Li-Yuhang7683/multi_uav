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

    @classmethod
    def capture(cls, navigator, follower):
        destination = (navigator.target.as_tuple()
                       if navigator.target is not None else None)
        reference = (navigator.reference.as_tuple()
                     if navigator.reference is not None else None)
        actual = follower.position_m.as_tuple()
        vision = getattr(navigator, "visual", None)
        return cls(
            phase=navigator.fsm.phase.value,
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
            vision_error_deg=vision.error_deg if vision is not None else None,
            vision_offset_deg=vision.offset_deg if vision is not None else None,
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
        phase = navigator.fsm.phase.value
        if phase != self.last_phase:
            print("[PHASE]", phase, file=self.output)
            if phase == "WAIT_OFFBOARD":
                print("[ACTION] Manually switch follower to Offboard",
                      file=self.output)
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
        self.next_report_ns = now_ns + 1_000_000_000
