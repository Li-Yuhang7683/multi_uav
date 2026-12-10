"""Read-only hover check with MAVLink timing diagnostics."""

import time
import sys
from collections import Counter, deque

from scripts import run_body_4_live as live


last_rx_ns = None
last_position_ns = None
last_position_boot_ms = None
last_poll_ns = None

max_rx_gap_ms = 0.0
max_position_gap_ms = 0.0
max_poll_gap_ms = 0.0

counts = Counter()
recent = deque(maxlen=4096)


def age_ms(timestamp, now_ns):
    if timestamp is None:
        return float("inf")
    return (now_ns - timestamp) / 1e6


class DiagnosticFleet(live.FleetManager):

    def poll(self, *args, **kwargs):

        global last_rx_ns
        global last_position_ns
        global last_position_boot_ms
        global last_poll_ns

        global max_rx_gap_ms
        global max_position_gap_ms
        global max_poll_gap_ms

        now_ns = time.monotonic_ns()

        if last_poll_ns is not None:
            gap = age_ms(last_poll_ns, now_ns)
            max_poll_gap_ms = max(max_poll_gap_ms, gap)

        last_poll_ns = now_ns

        messages = super().poll(*args, **kwargs)

        for received in messages:

            msg = received.message
            kind = msg.get_type()
            rx_ns = received.receive_time_ns

            counts[kind] += 1
            recent.append((rx_ns, kind))

            if last_rx_ns is not None:
                gap = age_ms(last_rx_ns, rx_ns)
                max_rx_gap_ms = max(max_rx_gap_ms, gap)

            last_rx_ns = rx_ns

            if kind == "LOCAL_POSITION_NED":

                boot_ms = int(msg.time_boot_ms)

                if last_position_ns is not None:

                    gap = age_ms(last_position_ns, rx_ns)

                    boot_gap = (
                        boot_ms - last_position_boot_ms
                    ) & 0xFFFFFFFF

                    max_position_gap_ms = max(
                        max_position_gap_ms, gap
                    )

                    if gap > 70 or boot_gap > 70:

                        print(
                            f"[POSITION GAP] "
                            f"RX={gap:.2f} ms | "
                            f"PX4={boot_gap} ms",
                            flush=True,
                        )

                last_position_ns = rx_ns
                last_position_boot_ms = boot_ms

        return messages


class DiagnosticMonitor(live.SafetyMonitor):

    def check_state(self, state, now_ns):

        result = super().check_state(state, now_ns)

        if any(
            reason in result.reasons
            for reason in (
                "LOCAL_POSITION_STALE",
                "WORLD_POSITION_STALE",
            )
        ):

            print("\n========== STALE DIAGNOSTIC ==========")

            print(
                "Raw position age:",
                round(age_ms(last_position_ns, now_ns), 3),
                "ms",
            )

            print(
                "Any MAVLink age:",
                round(age_ms(last_rx_ns, now_ns), 3),
                "ms",
            )

            print(
                "Local state age:",
                round(age_ms(
                    state.local.timestamp.receive_time_ns,
                    now_ns,
                ), 3),
                "ms",
            )

            print(
                "World state age:",
                round(age_ms(
                    state.world.timestamp.receive_time_ns,
                    now_ns,
                ), 3),
                "ms",
            )

            last_second = Counter(
                kind for ts, kind in recent
                if 0 <= now_ns - ts <= 1_000_000_000
            )

            print("Messages in last second:")
            for kind, count in last_second.most_common():
                print(f"  {kind}: {count}")

            print("Last PX4 boot time:", last_position_boot_ms)
            print("Reset:", state.reset.odometry_reset_counter)
            print("Reasons:", result.reasons)

        return result


if __name__ == "__main__":

    # Restrict this wrapper to read-only hover checking.
    if "--execute" in sys.argv:
        raise RuntimeError("Live execution forbidden")

    if "--check-hover" not in sys.argv:
        raise RuntimeError("--check-hover required")

    live.FleetManager = DiagnosticFleet
    live.SafetyMonitor = DiagnosticMonitor

    try:

        live.main()

    finally:

        print("\n========== COMMUNICATION SUMMARY ==========")
        print(f"Max MAVLink RX gap: {max_rx_gap_ms:.3f} ms")
        print(f"Max position RX gap: {max_position_gap_ms:.3f} ms")
        print(f"Max poll gap: {max_poll_gap_ms:.3f} ms")

        print("\nMessage totals:")
        for kind, count in counts.most_common():
            print(f"  {kind}: {count}")
