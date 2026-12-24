"""Fixed terminal panel with bounded, nonblocking terminal I/O (Linux/WSL).

This adapter has no aircraft/transport imports. Its only outputs to the
session are the existing NEXT and STOP operator events.
"""
import os
import sys
import termios
import tty

from scripts.relative_console import OperatorCommand, RelativeStatus, display_phase

REFRESH_NS = 200_000_000
MAX_INPUT_BYTES = 128


class KeyCommands:
    """N arms a confirmation for the currently displayed ready stage.

    Enter consumes it once. Repeating N or Enter alone cannot advance stages.
    Q and Ctrl-D always stop. Unknown input cancels a pending confirmation.
    """

    def __init__(self):
        self.ready_stage = None
        self.armed_stage = None

    def update_ready(self, stage):
        if stage != self.ready_stage:
            self.armed_stage = None
            self.ready_stage = stage

    def feed(self, data):
        if not data:
            return OperatorCommand.STOP
        if any(key in data for key in (b"q", b"Q", b"\x04", b"\x03")):
            self.armed_stage = None
            return OperatorCommand.STOP
        if any(key not in b"nN\r\n" for key in data):
            self.armed_stage = None
            return None
        for key in data:
            if key in b"nN":
                self.armed_stage = self.ready_stage
            elif (self.armed_stage is not None
                  and self.armed_stage == self.ready_stage):
                self.armed_stage = None
                self.ready_stage = None
                return OperatorCommand.NEXT
        return None


def ready_stage(navigator):
    if (navigator.fsm.phase.value == "HOLD" and navigator.entry is not None
            and navigator.within and not navigator.terminated
            and not getattr(getattr(navigator,"visual",None),"takeover_required",False)):
        return navigator.sequence.next_stage
    return None


def _xyz(point):
    if point is None:
        return "--"
    return " ".join(f"{x:+.3f}" for x in point)


def panel_lines(status, *, leader_id, follower_id, follower_xyz,
                ready, armed):
    if status.phase == "PRESTREAM":
        action = "Prestream: keep follower in Position"
    elif status.phase == "HOVER_RECHECK":
        action = "Stay in Position. Waiting for stable hover"
    elif status.phase == "WAIT_OFFBOARD":
        action = "RC: manually switch follower to Offboard"
    elif status.phase == "ABORTED":
        action = "Session ended; use RC / native failsafe"
    elif status.vision_phase == "TAKEOVER_HOLD":
        action = "RC: switch follower to Position now"
    elif status.final_progress:
        action = status.final_progress
    elif status.vision_phase == "WAIT_VISUAL_TARGET":
        action = "Final arrival: waiting for fresh Tag"
    elif status.vision_phase == "VISUAL_YAW":
        action = status.yaw_limit_progress or "Visual Yaw active; relative XYZ tracking only"
    elif ready and armed:
        action = f"CONFIRM {ready}: press Enter (Esc cancels)"
    elif ready:
        action = f"READY FOR {ready}: press N then Enter"
    elif status.within and status.next_stage is None:
        action = "Final target reached: hold; RC takeover when ready"
    else:
        action = "Waiting for measured arrival"
    target_error = ("--" if status.target_error_m is None
                    else f"{status.target_error_m:.3f} m")
    tracking_error = ("--" if status.tracking_error_m is None
                      else f"{status.tracking_error_m:.3f} m")
    lines = [
        "RELATIVE NAV | N + Enter: NEXT | Q: STOP TX",
        f"Leader: {leader_id}  Follower: {follower_id}",
        f"Phase: {status.phase}  Stage: {status.active_stage or '--'}"
        f"  Next: {status.next_stage or '--'}",
        action,
        "",
        f"Within tolerance: {'YES' if status.within else 'NO'}",
        f"Follower XYZ (m): {_xyz(follower_xyz)}",
        f"Destination (m): {_xyz(status.destination)}",
        f"Reference (m): {_xyz(status.reference)}",
        f"Target error: {target_error} | Tracking: {tracking_error}",
        f"TX count: {status.sent}  Max TX gap: {status.max_send_gap_ms:.1f} ms",
        "",
        "Q stops setpoints only. RC remains in pilot control.",
    ]
    if status.vision_phase is not None:
        error = "--" if status.vision_error_deg is None else f"{status.vision_error_deg:+.2f}"
        offset = "--" if status.vision_offset_deg is None else f"{status.vision_offset_deg:+.2f}"
        lines[4:4] = [f"Vision: {status.vision_phase} {status.vision_reason}",
                      f"Vision error: {error} deg | Relative yaw offset: {offset} deg"]
    if status.takeover_remaining_s is not None:
        lines[0] = "RELATIVE NAV | RC TAKEOVER | Q: STOP TX"
        lines[4:4] = [f"WORLD_FLU hold: {_xyz(status.destination)} m",
                      f"Yaw: {status.hold_yaw_deg:+.2f} deg | Hold left: {status.takeover_remaining_s:.2f} s"]
    return lines


def encode_panel(lines, columns, rows):
    # Leave a column and a row unused to avoid wrapping/scrolling on resize.
    width = max(1, columns - 1)
    height = max(1, rows - 1)
    return ("\x1b[H\x1b[J" + "\r\n".join(
        line[:width] for line in lines[:height]) + "\r\n").encode("ascii", "replace")


class TerminalConsole:
    """Owns terminal settings, not the session clock.

    A separate nonblocking terminal descriptor avoids modifying stdin/stdout
    file status flags. Frame output is bounded and never waits for a slow TTY.
    At most one partly written frame can be pending; new frames are discarded
    until it drains. No thread, input queue, or blocking readline is used.
    """

    def __init__(self, leader_id, follower_id, *, stdin=None, output=None):
        self.leader_id = leader_id
        self.follower_id = follower_id
        self.stdin = sys.stdin if stdin is None else stdin
        self.output = sys.stdout if output is None else output
        self.keys = KeyCommands()
        self.fd = None
        self.saved = None
        self.pending = b""
        self.pending_stage = None
        self.shown_stage = None
        self.last_phase = None
        self.next_report_ns = 0

    def validate_terminal(self):
        if (not self.stdin.isatty() or not self.output.isatty()
                or os.environ.get("TERM") == "dumb"
                or os.fstat(self.stdin.fileno()).st_rdev
                != os.fstat(self.output.fileno()).st_rdev):
            raise RuntimeError("TUI requires stdin/stdout on the same interactive terminal; use --console line")

    def open(self):
        self.validate_terminal()
        name = os.ttyname(self.stdin.fileno())
        fd = os.open(name, os.O_RDWR | os.O_NONBLOCK | os.O_NOCTTY)
        self.fd = fd
        try:
            self.saved = termios.tcgetattr(fd)
            tty.setcbreak(fd, termios.TCSANOW)
            termios.tcflush(fd, termios.TCIFLUSH)
        except BaseException:
            self.close()
            raise
        return self

    def close(self):
        if self.fd is None:
            return
        fd, self.fd = self.fd, None
        try:
            if self.saved is not None:
                termios.tcsetattr(fd, termios.TCSANOW, self.saved)
                termios.tcflush(fd, termios.TCIFLUSH)
        finally:
            os.close(fd)

    def poll_command(self):
        try:
            data = os.read(self.fd, MAX_INPUT_BYTES)
        except (BlockingIOError, InterruptedError):
            return None
        # Only arm when the current ready stage is also visible in a fully
        # written frame. The navigator still checks fresh arrival at execution.
        return self.keys.feed(data)

    def _flush(self):
        if not self.pending:
            return
        try:
            count = os.write(self.fd, self.pending)
        except (BlockingIOError, InterruptedError):
            return
        self.pending = self.pending[count:]
        if not self.pending:
            self.shown_stage = self.pending_stage

    def report(self, navigator, follower, *, now_ns):
        ready = ready_stage(navigator)
        self._flush()
        self.keys.update_ready(ready if ready == self.shown_stage else None)
        # Withdraw a stale switch prompt on the first writable poll.
        if self.pending or (now_ns < self.next_report_ns
                            and display_phase(navigator) == self.last_phase):
            return
        status = RelativeStatus.capture(navigator, follower)
        self.last_phase = status.phase
        size = os.get_terminal_size(self.fd)
        lines = panel_lines(
            status, leader_id=self.leader_id, follower_id=self.follower_id,
            follower_xyz=follower.position_m.as_tuple(),
            ready=ready, armed=self.keys.armed_stage)
        # A tiny terminal cannot display the stage/action lines, so do not
        # accept next until the operator enlarges it. STOP stays available.
        fits = size.lines >= 5 and size.columns >= 48
        if not fits:
            lines = ["Q: stop TX | resize terminal", "Need >=48 columns x 5 rows"]
        self.pending = encode_panel(lines, size.columns, size.lines)
        self.pending_stage = ready if fits else None
        self.next_report_ns = now_ns + REFRESH_NS
        self._flush()
        self.keys.update_ready(ready if ready == self.shown_stage else None)
