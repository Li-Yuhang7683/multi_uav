import math
import socket
import time
import selectors
import statistics

from collections import Counter
from pymavlink.dialects.v20 import common as mavlink


# ========================================
# 全局配置
# ========================================

LOCAL_IP = "192.168.31.23"

SOURCE_SYS_ID = 245
SOURCE_COMP_ID = 190

TEST_DURATION = 120

STALE_MS = 100.0
NS_PER_SECOND = 1_000_000_000

VEHICLES = [
    {
        "name": "body_4",
        "ip": "192.168.31.216",
        "remote_port": 14550,
        "local_port": 14551,
        "sys_id": 4,
        "comp_id": 1,
    },
    {
        "name": "body_5",
        "ip": "192.168.31.207",
        "remote_port": 14550,
        "local_port": 14552,
        "sys_id": 5,
        "comp_id": 1,
    },
]


# ========================================
# 单架飞机的独立通信对象
# ========================================

class VehicleLink:

    def __init__(self, config):
        self.config = config
        self.name = config["name"]

        self.counts = Counter()
        self.rejected = Counter()

        self.position = None
        self.first_position_ns = None
        self.last_position_ns = None
        self.last_boot_ms = None
        self.last_heartbeat_ns = None

        self.position_gaps_ms = []
        self.repeated_timestamps = 0
        self.backward_timestamps = 0

        self.armed = None

        self.tx = mavlink.MAVLink(
            None,
            srcSystem=SOURCE_SYS_ID,
            srcComponent=SOURCE_COMP_ID
        )

        self.rx = mavlink.MAVLink(None)
        self.rx.robust_parsing = True

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        try:
            self.sock.bind(
                (LOCAL_IP, config["local_port"])
            )

            self.sock.connect(
                (config["ip"], config["remote_port"])
            )

            self.sock.setblocking(False)

        except Exception:
            self.sock.close()
            raise

    def send_heartbeat(self):

        heartbeat = self.tx.heartbeat_encode(
            mavlink.MAV_TYPE_GCS,
            mavlink.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavlink.MAV_STATE_ACTIVE,
            3
        )

        try:
            self.sock.send(heartbeat.pack(self.tx))
        except OSError:
            self.counts["TX_ERROR"] += 1
            return

        self.tx.seq = (self.tx.seq + 1) % 256

        self.counts["TX_HEARTBEAT"] += 1

    def receive(self):

        try:
            data = self.sock.recv(65535)

        except BlockingIOError:
            return

        except OSError:
            self.counts["RX_ERROR"] += 1
            return

        now_ns = time.monotonic_ns()

        self.counts["UDP_DATAGRAM"] += 1

        messages = self.rx.parse_buffer(data) or []

        for msg in messages:

            msg_type = msg.get_type()

            if msg_type == "BAD_DATA":
                self.counts["BAD_DATA"] += 1
                continue

            sys_id = msg.get_srcSystem()
            comp_id = msg.get_srcComponent()

            # 严格过滤 MAVLink 消息来源
            if (
                sys_id != self.config["sys_id"]
                or comp_id != self.config["comp_id"]
            ):
                self.rejected[
                    (sys_id, comp_id)
                ] += 1
                continue

            self.counts[msg_type] += 1

            if msg_type == "HEARTBEAT":

                self.last_heartbeat_ns = now_ns

                self.armed = bool(
                    msg.base_mode
                    & mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                )

                if self.counts["HEARTBEAT"] == 1:
                    print(
                        f"[CONNECTED] {self.name} "
                        f"SYS={sys_id} COMP={comp_id} "
                        f"armed={self.armed}"
                    )

            elif msg_type == "LOCAL_POSITION_NED":

                values = (
                    msg.x, msg.y, msg.z,
                    msg.vx, msg.vy, msg.vz
                )

                if not all(
                    math.isfinite(v) for v in values
                ):
                    self.counts["INVALID_POSITION"] += 1
                    continue

                boot_ms = msg.time_boot_ms

                if self.last_boot_ms is not None:

                    if boot_ms == self.last_boot_ms:
                        self.repeated_timestamps += 1
                        continue

                    # 兼容 uint32 时间戳正常回绕
                    delta = (
                        boot_ms - self.last_boot_ms
                    ) & 0xFFFFFFFF

                    if delta >= 0x80000000:
                        self.backward_timestamps += 1
                        continue

                if self.first_position_ns is None:

                    self.first_position_ns = now_ns

                if self.last_position_ns is not None:

                    gap_ms = (
                        now_ns - self.last_position_ns
                    ) / 1_000_000

                    self.position_gaps_ms.append(gap_ms)

                self.last_position_ns = now_ns
                self.last_boot_ms = boot_ms
                self.position = msg

                self.counts["FRESH_POSITION"] += 1

    def print_state(self, now_ns):

        if self.position is None:
            print(f"[{self.name}] WAITING")
            return

        age_ms = (
            now_ns - self.last_position_ns
        ) / 1_000_000

        status = (
            "STALE" if age_ms > STALE_MS else "FRESH"
        )

        p = self.position

        print(
            f"[{self.name}] "
            f"x={p.x:+.4f} "
            f"y={p.y:+.4f} "
            f"z={p.z:+.4f} m | "
            f"age={age_ms:7.1f} ms | "
            f"{status} | armed={self.armed}"
        )

    def summary(self, end_ns):

        print("\n" + "=" * 60)
        print(f"{self.name} TEST SUMMARY")
        print("=" * 60)

        print("UDP packets:", self.counts["UDP_DATAGRAM"])
        print("Heartbeat:", self.counts["HEARTBEAT"])
        print("Armed:", self.armed)

        print(
            "Position messages:",
            self.counts["LOCAL_POSITION_NED"]
        )

        print(
            "Fresh position messages:",
            self.counts["FRESH_POSITION"]
        )

        print("Bad data:", self.counts["BAD_DATA"])
        print("TX errors:", self.counts["TX_ERROR"])
        print("RX errors:", self.counts["RX_ERROR"])

        print(
            "Invalid position:",
            self.counts["INVALID_POSITION"]
        )

        print("Rejected sources:", dict(self.rejected))

        print(
            "Repeated timestamps:",
            self.repeated_timestamps
        )

        print(
            "Backward timestamps:",
            self.backward_timestamps
        )

        gaps = sorted(self.position_gaps_ms)

        if not gaps:
            print("[FAIL] Insufficient position data")
            return False

        elapsed = (
            self.last_position_ns
            - self.first_position_ns
        ) / NS_PER_SECOND

        rate = len(gaps) / elapsed if elapsed > 0 else 0

        def percentile(p):
            return gaps[int(p * (len(gaps) - 1))]

        print(f"Fresh position rate: {rate:.2f} Hz")
        print(f"Mean gap: {statistics.mean(gaps):.3f} ms")
        print(f"P50 gap: {percentile(0.50):.3f} ms")
        print(f"P95 gap: {percentile(0.95):.3f} ms")
        print(f"P99 gap: {percentile(0.99):.3f} ms")
        print(f"Max gap: {max(gaps):.3f} ms")

        for threshold in [100, 200, 500, 1000]:

            count = sum(g > threshold for g in gaps)

            print(f"Gaps > {threshold} ms: {count}")

        final_age_ms = (
            end_ns - self.last_position_ns
        ) / 1_000_000

        print(f"Final position age: {final_age_ms:.3f} ms")

        heartbeat_age_ms = (
            (end_ns - self.last_heartbeat_ns) / 1_000_000
            if self.last_heartbeat_ns is not None
            else math.inf
        )

        print(f"Final heartbeat age: {heartbeat_age_ms:.3f} ms")

        wrong_vehicle = sum(
            count
            for (sys_id, comp_id), count
            in self.rejected.items()
            if sys_id not in (0, self.config["sys_id"])
        )

        print("Unexpected nonzero SYS_ID:", wrong_vehicle)

        basic_ok = (
            self.counts["HEARTBEAT"] > 0
            and self.armed is False
            and self.counts["FRESH_POSITION"] > 1
        )

        timing_ok = (
            max(gaps) <= STALE_MS
            and final_age_ms <= STALE_MS
            and heartbeat_age_ms <= 3000
        )

        integrity_ok = (
            self.counts["BAD_DATA"] == 0
            and self.counts["TX_ERROR"] == 0
            and self.counts["RX_ERROR"] == 0
            and self.counts["INVALID_POSITION"] == 0
            and self.backward_timestamps == 0
            and wrong_vehicle == 0
        )

        if basic_ok and timing_ok and integrity_ok:
            print("[PASS] Communication checks passed")
            return True

        print("[CHECK] Communication requires review")
        return False


# ========================================
# 双机非阻塞事件循环
# ========================================

def main():

    selector = selectors.DefaultSelector()
    links = []

    completed = False

    try:

        for config in VEHICLES:

            link = VehicleLink(config)
            links.append(link)

            selector.register(
                link.sock,
                selectors.EVENT_READ,
                data=link
            )

            print(
                f"[INIT] {link.name}: "
                f"{link.sock.getsockname()} "
                f"<-> {link.sock.getpeername()}"
            )

        start_ns = time.monotonic_ns()

        next_heartbeat_ns = start_ns
        next_print_ns = start_ns + NS_PER_SECOND

        print(f"\nDual UAV test: {TEST_DURATION} seconds\n")

        while True:

            now_ns = time.monotonic_ns()

            if (
                now_ns - start_ns
                >= TEST_DURATION * NS_PER_SECOND
            ):
                completed = True
                break

            if now_ns >= next_heartbeat_ns:

                for link in links:
                    link.send_heartbeat()

                next_heartbeat_ns = (
                    now_ns + NS_PER_SECOND
                )

            events = selector.select(timeout=0.05)

            for key, mask in events:
                key.data.receive()

            if any(link.armed is True for link in links):

                print("[ABORT] Armed vehicle detected.")
                break

            now_ns = time.monotonic_ns()

            if now_ns >= next_print_ns:

                print(
                    f"\n--- "
                    f"t={(now_ns-start_ns)/NS_PER_SECOND:.1f}s "
                    f"---"
                )

                for link in links:
                    link.print_state(now_ns)

                next_print_ns = (
                    now_ns + NS_PER_SECOND
                )

    except KeyboardInterrupt:

        print("\n[STOP] User interrupted")

    finally:

        end_ns = time.monotonic_ns()

        selector.close()

        for link in links:
            link.sock.close()

        results = [
            link.summary(end_ns)
            for link in links
        ]

        print("\n" + "=" * 60)

        if completed and len(results) == len(VEHICLES) and all(results):

            print("[PASS] Dual UAV communication test")

        else:

            print("[CHECK] Review individual vehicle results")


if __name__ == "__main__":
    main()
