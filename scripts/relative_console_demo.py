"""Optional local TUI demo; synthetic state only, no MAVLink or network imports."""
from types import SimpleNamespace
import time

from scripts.relative_console import OperatorCommand
from scripts.relative_tui import TerminalConsole


def vector(*xyz):
    return SimpleNamespace(as_tuple=lambda: xyz)


def main():
    labels = ("ALIGN_YAW", "ASCEND", "TRANSIT", "DESCEND")
    phase = SimpleNamespace(value="HOLD")
    sequence = SimpleNamespace(active_stage=None, next_stage=labels[0])
    nav = SimpleNamespace(
        fsm=SimpleNamespace(phase=phase), sequence=sequence, entry=object(),
        within=True, terminated=False, target=vector(.5, 0, 1.3),
        navigation_point=vector(.5, 0, 1.3), point_generation=0,
        streamer=SimpleNamespace(sent_count=0,
                                 get_statistics=lambda: {"max_gap_ms": 0.0}),
    )
    follower = SimpleNamespace(position_m=vector(.5, 0, 1.3))
    console = TerminalConsole("OFFLINE DEMO", "SIMULATED (no UDP)")
    index = 0
    arrival_ns = None
    try:
        console.open()
        while True:
            now = time.monotonic_ns()
            if arrival_ns is not None and now >= arrival_ns:
                nav.within = True
                sequence.next_stage = labels[index] if index < len(labels) else None
                arrival_ns = None
            command = console.poll_command()
            if command is OperatorCommand.STOP:
                break
            if command is OperatorCommand.NEXT and nav.within and sequence.next_stage:
                sequence.active_stage = sequence.next_stage
                sequence.next_stage = None
                nav.within = False
                nav.point_generation += 1
                index += 1
                arrival_ns = now + 1_000_000_000
            console.report(nav, follower, now_ns=now)
            time.sleep(.02)
    except KeyboardInterrupt:
        pass
    finally:
        console.close()
    print("[PASS] Offline console demo closed; no UDP opened")


if __name__ == "__main__":
    main()
