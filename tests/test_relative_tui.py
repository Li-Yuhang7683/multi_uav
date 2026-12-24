"""Offline key, render, and real pseudo-terminal checks (no network)."""
import fcntl
import os
import pty
import select
import struct
import termios
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from scripts.relative_console import OperatorCommand, RelativeStatus
from scripts.relative_tui import KeyCommands, TerminalConsole, encode_panel, panel_lines


def vector(*xyz):
    return SimpleNamespace(as_tuple=lambda: xyz)


def fake_nav():
    return SimpleNamespace(
        fsm=SimpleNamespace(phase=SimpleNamespace(value="HOLD")),
        sequence=SimpleNamespace(active_stage="ALIGN_YAW", next_stage="ASCEND"),
        within=True, entry=object(), terminated=False,
        target=vector(1, 2, 3), reference=vector(1, 2, 3),
        streamer=SimpleNamespace(
            sent_count=40, get_statistics=lambda: {"max_gap_ms": 51.1}))


class KeyTests(unittest.TestCase):
    def test_next_needs_two_distinct_keys_and_consumes_once(self):
        keys = KeyCommands()
        keys.update_ready("ASCEND")
        self.assertIsNone(keys.feed(b"\r\r"))
        self.assertIsNone(keys.feed(b"nnNN"))
        self.assertIs(keys.feed(b"\r\r"), OperatorCommand.NEXT)
        self.assertIsNone(keys.feed(b"\r"))
        self.assertIsNone(keys.feed(b"nn"))

    def test_early_request_and_stage_change_not_queued(self):
        keys = KeyCommands()
        self.assertIsNone(keys.feed(b"n\r"))
        keys.update_ready("ASCEND")
        self.assertIsNone(keys.feed(b"\r"))
        self.assertIsNone(keys.feed(b"n"))
        keys.update_ready(None)
        keys.update_ready("TRANSIT")
        self.assertIsNone(keys.feed(b"\r"))
        self.assertIs(keys.feed(b"N\n"), OperatorCommand.NEXT)

    def test_cancel_and_stop_priority(self):
        for cancel in (b"\x1b", b"x", b"next\r", b"\x1b[A"):
            keys = KeyCommands()
            keys.update_ready("ASCEND")
            keys.feed(b"n")
            self.assertIsNone(keys.feed(cancel))
            self.assertIsNone(keys.feed(b"\r"))
        for data in (b"q", b"Q", b"n\rq", b"\x04", b"\x03", b""):
            keys = KeyCommands()
            keys.update_ready("ASCEND")
            self.assertIs(keys.feed(data), OperatorCommand.STOP)

    def test_render_explicit_prompt_and_bounded_dimensions(self):
        nav = fake_nav()
        status = RelativeStatus.capture(nav, SimpleNamespace(position_m=vector(1, 2, 3)))
        lines = panel_lines(status, leader_id="body_5", follower_id="body_4",
                            follower_xyz=(1, 2, 3), ready="ASCEND", armed=None)
        self.assertIn("READY FOR ASCEND", lines[3])
        self.assertTrue(any("Reference (m)" in line for line in lines))
        self.assertTrue(any("Target error: 0.000 m | Tracking: 0.000 m" in line for line in lines))
        self.assertFalse(any("Short point" in line for line in lines))
        self.assertTrue(any("Max TX gap: 51.1 ms" in line for line in lines))
        small = encode_panel(lines, 30, 4).decode()
        self.assertTrue(small.startswith("\x1b[H\x1b[J"))
        rendered = small.removeprefix("\x1b[H\x1b[J").splitlines()
        self.assertEqual(len(rendered), 3)
        self.assertTrue(all(len(line) <= 29 for line in rendered))

    def test_nonblocking_partial_frame_keeps_only_remainder(self):
        console = TerminalConsole("leader", "follower")
        console.fd = 123
        console.pending = b"abcdef"
        console.pending_stage = "ASCEND"
        with patch("scripts.relative_tui.os.write",
                   side_effect=[BlockingIOError(), 2, 4]) as write:
            console._flush()
            self.assertEqual(console.pending, b"abcdef")
            console._flush()
            self.assertEqual(console.pending, b"cdef")
            self.assertIsNone(console.shown_stage)
            console._flush()
            self.assertEqual(console.pending, b"")
            self.assertEqual(console.shown_stage, "ASCEND")
            self.assertEqual(write.call_count, 3)


class TerminalTests(unittest.TestCase):
    def setUp(self):
        self.master, self.slave = pty.openpty()
        self.addCleanup(os.close, self.master)
        self.addCleanup(os.close, self.slave)
        fcntl.ioctl(self.slave, termios.TIOCSWINSZ, struct.pack("HHHH", 24, 100, 0, 0))
        self.before = termios.tcgetattr(self.slave)
        self.stdin = os.fdopen(os.dup(self.slave), "r")
        self.output = os.fdopen(os.dup(self.slave), "w")
        self.addCleanup(self.stdin.close)
        self.addCleanup(self.output.close)
        self.console = TerminalConsole("body_5", "body_4",
                                       stdin=self.stdin, output=self.output)
        self.addCleanup(self.console.close)
        with patch.dict(os.environ, {"TERM": "xterm-256color"}):
            self.console.open()
        self.nav = fake_nav()
        self.follower = SimpleNamespace(position_m=vector(1, 2, 3))

    def send(self, data):
        os.write(self.master, data)
        self.assertTrue(select.select([self.console.fd], [], [], 1)[0])
        return self.console.poll_command()

    def test_actual_cbreak_nonblocking_input_and_restore(self):
        flags = termios.tcgetattr(self.slave)[3]
        self.assertFalse(flags & termios.ICANON)
        self.assertFalse(flags & termios.ECHO)
        self.assertTrue(flags & termios.ISIG)
        self.assertIsNone(self.console.poll_command())
        self.assertIsNone(self.send(b"n\r"))  # before any ready panel was shown
        self.console.report(self.nav, self.follower, now_ns=0)
        self.assertTrue(select.select([self.master], [], [], 1)[0])
        panel = os.read(self.master, 4096)
        self.assertIn(b"READY FOR ASCEND", panel)
        self.assertIsNone(self.send(b"N"))  # no Enter needed to read N
        self.assertIs(self.send(b"\r"), OperatorCommand.NEXT)
        self.assertIsNone(self.send(b"\r"))
        self.assertIs(self.send(b"Q"), OperatorCommand.STOP)
        self.console.close()
        self.console.close()
        self.assertEqual(termios.tcgetattr(self.slave), self.before)

    def test_arrival_loss_cancels_confirmation(self):
        self.console.report(self.nav, self.follower, now_ns=0)
        self.assertIsNone(self.send(b"n"))
        self.nav.within = False
        self.console.report(self.nav, self.follower, now_ns=10_000_000)
        self.nav.within = True
        self.nav.sequence.next_stage = "TRANSIT"
        self.console.report(self.nav, self.follower, now_ns=20_000_000)
        self.assertIsNone(self.send(b"\r"))

    def test_unstable_hover_withdraws_switch_prompt_before_refresh_deadline(self):
        self.nav.fsm.phase.value = "WAIT_OFFBOARD"
        self.nav.entry = None
        self.nav.within = False
        for i, ready in enumerate((True, False, True)):
            self.nav.hover_ready = ready
            self.console.report(self.nav, self.follower, now_ns=i*5_000_000)
            self.assertTrue(select.select([self.master], [], [], 1)[0])
            panel = os.read(self.master, 4096)
            self.assertEqual(b"manually switch follower to Offboard" in panel, ready)
            self.assertEqual(b"Stay in Position" in panel, not ready)
            self.assertIsNone(self.send(b"n\r"))

    def test_small_terminal_cannot_arm_but_can_stop(self):
        fcntl.ioctl(self.slave, termios.TIOCSWINSZ, struct.pack("HHHH", 3, 30, 0, 0))
        self.console.report(self.nav, self.follower, now_ns=0)
        self.assertIsNone(self.send(b"n\r"))
        self.assertIs(self.send(b"q"), OperatorCommand.STOP)

    def test_takeover_immediately_replaces_advance_prompt_and_allows_stop(self):
        self.console.report(self.nav, self.follower, now_ns=0)
        self.assertTrue(select.select([self.master], [], [], 1)[0])
        self.assertIn(b"READY FOR ASCEND", os.read(self.master, 4096))
        self.assertIsNone(self.send(b"n"))
        self.nav.takeover_pose = SimpleNamespace(yaw_rad=0.)
        self.nav.takeover_remaining_s = 10.
        self.nav.within = False
        self.nav.sequence.next_stage = None
        self.nav.visual = SimpleNamespace(phase="TAKEOVER_HOLD", reason="VISION_LOST_TAKEOVER",
                                           takeover_required=True, error_deg=8, offset_deg=1)
        self.console.report(self.nav, self.follower, now_ns=5_000_000)
        self.assertTrue(select.select([self.master], [], [], 1)[0])
        panel = os.read(self.master, 4096)
        self.assertIn(b"WORLD_FLU hold: +1.000 +2.000 +3.000 m", panel)
        self.assertIn(b"Hold left: 10.00 s", panel)
        self.assertIn(b"RC: switch follower to Position now", panel)
        self.assertNotIn(b"NEXT", panel)
        self.assertNotIn(b"Vision error: +8", panel)
        self.assertIsNone(self.send(b"\r"))
        self.assertIsNone(self.send(b"n\r"))
        self.assertIs(self.send(b"q"), OperatorCommand.STOP)


if __name__ == "__main__":
    unittest.main()
