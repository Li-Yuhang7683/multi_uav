"""Offline console tests using fake input and display-only navigation data."""
from dataclasses import FrozenInstanceError
from io import StringIO
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from scripts.relative_console import LineConsole, OperatorCommand, RelativeStatus, parse_command


def vector(*xyz):
    return SimpleNamespace(as_tuple=lambda: xyz)


def fake_navigator():
    return SimpleNamespace(
        fsm=SimpleNamespace(phase=SimpleNamespace(value="PRESTREAM")),
        sequence=SimpleNamespace(active_stage=None, next_stage="ALIGN_YAW"),
        within=False, hover_ready=True,
        target=vector(1, 2, 3),
        reference=vector(1, 2, 2.9),
        streamer=SimpleNamespace(
            sent_count=20, get_statistics=Mock(return_value={"max_gap_ms": 51.1234})),
        entry=None,
    )


class RelativeConsoleTests(unittest.TestCase):
    def test_parse_legacy_input(self):
        for line in ("next", " NEXT  \n"):
            self.assertIs(parse_command(line), OperatorCommand.NEXT)
        for line in ("stop", "", "  ", "\n"):
            self.assertIs(parse_command(line), OperatorCommand.STOP)
        for line in ("n", "nextnext", "unknown", "next stop"):
            self.assertIsNone(parse_command(line))

    def test_no_read_when_not_ready(self):
        stdin = Mock()
        ready = Mock(return_value=([], [], []))
        console = LineConsole(stdin=stdin, output=StringIO(), select_fn=ready)
        self.assertIsNone(console.poll_command())
        ready.assert_called_once_with([stdin], [], [], 0)
        stdin.readline.assert_not_called()

    def test_commands_not_replayed_or_combined(self):
        stdin = StringIO("next\nunknown\nstop\n")
        ready = Mock(side_effect=[([stdin], [], []), ([], [], []),
                                  ([stdin], [], []), ([stdin], [], [])])
        console = LineConsole(stdin=stdin, output=StringIO(), select_fn=ready)
        self.assertIs(console.poll_command(), OperatorCommand.NEXT)
        self.assertIsNone(console.poll_command())
        self.assertIsNone(console.poll_command())
        self.assertIs(console.poll_command(), OperatorCommand.STOP)

    def test_eof_is_stop(self):
        stdin = StringIO("")
        console = LineConsole(stdin=stdin, output=StringIO(),
                              select_fn=lambda *_: ([stdin], [], []))
        self.assertIs(console.poll_command(), OperatorCommand.STOP)

    def test_snapshot_is_frozen_and_detached(self):
        nav = fake_navigator()
        follower = SimpleNamespace(position_m=vector(1, 2, 3.02))
        status = RelativeStatus.capture(nav, follower)
        self.assertEqual(status.next_stage, "ALIGN_YAW")
        self.assertAlmostEqual(status.target_error_m, .02)
        self.assertAlmostEqual(status.tracking_error_m, .12)
        self.assertEqual(status.reference, (1, 2, 2.9))
        self.assertEqual(status.sent, 20)
        nav.sequence.next_stage = "ASCEND"
        nav.target = vector(4, 5, 6)
        self.assertEqual(status.next_stage, "ALIGN_YAW")
        self.assertEqual(status.destination, (1, 2, 3))
        with self.assertRaises(FrozenInstanceError):
            status.within = True

    def test_status_rate_and_handover_hints(self):
        nav = fake_navigator()
        follower = SimpleNamespace(position_m=vector(1, 2, 3))
        output = StringIO()
        console = LineConsole(stdin=StringIO(), output=output)
        console.report(nav, follower, now_ns=0)
        console.report(nav, follower, now_ns=50_000_000)
        self.assertEqual(output.getvalue().count("Stage:"), 1)
        nav.streamer.get_statistics.assert_called_once()
        nav.fsm.phase.value = "WAIT_OFFBOARD"
        console.report(nav, follower, now_ns=100_000_000)
        self.assertIn("Manually switch follower to Offboard", output.getvalue())
        nav.hover_ready = False
        console.report(nav, follower, now_ns=110_000_000)
        self.assertIn("Stay in Position", output.getvalue().splitlines()[-1])
        self.assertEqual(nav.fsm.phase.value, "WAIT_OFFBOARD")
        nav.hover_ready = True
        console.report(nav, follower, now_ns=120_000_000)
        self.assertEqual(output.getvalue().count("Manually switch follower to Offboard"), 2)
        nav.fsm.phase.value = "HOLD"
        nav.entry = object()
        console.report(nav, follower, now_ns=1_000_000_000)
        self.assertEqual(output.getvalue().count("Stage:"), 2)
        self.assertIn("'next' confirms", output.getvalue())
        before = output.getvalue().count("'next' confirms")
        nav.fsm.phase.value = "ABORTED"
        console.report(nav, follower, now_ns=1_050_000_000)
        self.assertIn("[PHASE] ABORTED", output.getvalue())
        self.assertEqual(output.getvalue().count("'next' confirms"), before)
        self.assertEqual(nav.streamer.sent_count, 20)


if __name__ == "__main__":
    unittest.main()
