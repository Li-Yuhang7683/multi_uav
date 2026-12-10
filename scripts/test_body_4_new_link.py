import socket
import time
from collections import Counter

from pymavlink.dialects.v20 import common as mavlink


# ==============================
# 通信配置
# ==============================

LOCAL_IP = "192.168.31.23"
LOCAL_PORT = 14551

REMOTE_IP = "192.168.31.216"
REMOTE_PORT = 14550

TARGET_SYS_ID = 4
TARGET_COMP_ID = 1

SOURCE_SYS_ID = 245
SOURCE_COMP_ID = 190

TEST_DURATION = 120

NS_PER_SECOND = 1_000_000_000


def main():
    tx = mavlink.MAVLink(
        None,
        srcSystem=SOURCE_SYS_ID,
        srcComponent=SOURCE_COMP_ID
    )

    rx = mavlink.MAVLink(None)
    rx.robust_parsing = True

    counts = Counter()
    rejected = Counter()

    first_position_ns = None
    last_position_ns = None
    latest_position = None

    aborted = False

    with socket.socket(
        socket.AF_INET,
        socket.SOCK_DGRAM
    ) as sock:

        sock.bind((LOCAL_IP, LOCAL_PORT))
        sock.connect((REMOTE_IP, REMOTE_PORT))
        sock.settimeout(0.1)

        print("=" * 60)
        print("body_4 UDP communication test")
        print("Local :", sock.getsockname())
        print("Remote:", sock.getpeername())
        print("Expected SYS_ID:", TARGET_SYS_ID)
        print("Expected COMP_ID:", TARGET_COMP_ID)
        print("Test duration:", TEST_DURATION, "seconds")
        print("=" * 60)

        start_ns = time.monotonic_ns()
        next_heartbeat_ns = start_ns
        next_print_ns = start_ns + NS_PER_SECOND

        try:
            while True:
                now_ns = time.monotonic_ns()

                if now_ns - start_ns >= TEST_DURATION * NS_PER_SECOND:
                    break

                # 主动发送地面端心跳
                if now_ns >= next_heartbeat_ns:
                    heartbeat = tx.heartbeat_encode(
                        mavlink.MAV_TYPE_GCS,
                        mavlink.MAV_AUTOPILOT_INVALID,
                        0,
                        0,
                        mavlink.MAV_STATE_ACTIVE,
                        3
                    )

                    sock.send(heartbeat.pack(tx))
                    tx.seq = (tx.seq + 1) % 256

                    counts["TX_HEARTBEAT"] += 1
                    next_heartbeat_ns = now_ns + NS_PER_SECOND

                # 接收来自指定 ESP32 的 UDP 数据
                try:
                    data = sock.recv(65535)
                    receive_ns = time.monotonic_ns()

                except socket.timeout:
                    data = None

                if data:
                    counts["UDP_DATAGRAM"] += 1

                    # 解析数据包内的所有 MAVLink 消息
                    messages = rx.parse_buffer(data) or []

                    for msg in messages:
                        msg_type = msg.get_type()

                        if msg_type == "BAD_DATA":
                            counts["BAD_DATA"] += 1
                            continue

                        sys_id = msg.get_srcSystem()
                        comp_id = msg.get_srcComponent()

                        # 严格校验飞机身份
                        if (
                            sys_id != TARGET_SYS_ID
                            or comp_id != TARGET_COMP_ID
                        ):
                            rejected[(sys_id, comp_id)] += 1
                            continue

                        counts[msg_type] += 1

                        if msg_type == "HEARTBEAT":
                            armed = bool(
                                msg.base_mode
                                & mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                            )

                            if counts["HEARTBEAT"] == 1:
                                print("\n[HEARTBEAT RECEIVED]")
                                print("SYS_ID:", sys_id)
                                print("COMP_ID:", comp_id)
                                print("Autopilot:", msg.autopilot)
                                print("Armed:", armed)
                                print("Custom mode:", msg.custom_mode)

                            if armed:
                                print("[ABORT] Vehicle is armed.")
                                aborted = True
                                break

                        elif msg_type == "LOCAL_POSITION_NED":

                            if first_position_ns is None:
                                first_position_ns = receive_ns
                                print("\n[LOCAL_POSITION_NED RECEIVED]")

                            last_position_ns = receive_ns
                            latest_position = msg

                    if aborted:
                        break

                # 每秒显示一次最新位置
                now_ns = time.monotonic_ns()

                if now_ns >= next_print_ns:

                    if latest_position is not None:
                        p = latest_position

                        age_ms = (
                            now_ns - last_position_ns
                        ) / 1_000_000

                        print(
                            f"[NED] "
                            f"x={p.x:+.4f} "
                            f"y={p.y:+.4f} "
                            f"z={p.z:+.4f} m | "
                            f"vx={p.vx:+.3f} "
                            f"vy={p.vy:+.3f} "
                            f"vz={p.vz:+.3f} m/s | "
                            f"age={age_ms:.1f} ms"
                        )
                    else:
                        print("[WAIT] No position data yet")

                    next_print_ns = now_ns + NS_PER_SECOND

        except KeyboardInterrupt:
            print("\nTest stopped by user")
            aborted = True

    # ==============================
    # 测试结果统计
    # ==============================

    print("\n" + "=" * 60)
    print("TEST SUMMARY")
    print("=" * 60)

    print("Sent heartbeat:", counts["TX_HEARTBEAT"])
    print("Received UDP datagrams:", counts["UDP_DATAGRAM"])
    print("Received heartbeat:", counts["HEARTBEAT"])
    print("Received local position:", counts["LOCAL_POSITION_NED"])
    print("Bad data:", counts["BAD_DATA"])
    print("Rejected sources:", dict(rejected))

    if (
        counts["LOCAL_POSITION_NED"] > 1
        and last_position_ns > first_position_ns
    ):
        elapsed = (
            last_position_ns - first_position_ns
        ) / NS_PER_SECOND

        rate = (
            counts["LOCAL_POSITION_NED"] - 1
        ) / elapsed

        print(f"Local position receive rate: {rate:.2f} Hz")

    print("\nAccepted message counts:")

    for name, count in counts.most_common():
        print(f"{name:30s}: {count}")

    if aborted:
        print("\n[ABORTED] Test did not complete.")

    elif counts["HEARTBEAT"] and counts["LOCAL_POSITION_NED"]:
        print("\n[PASS] Heartbeat and position received.")

    elif counts["HEARTBEAT"]:
        print("\n[PARTIAL] Heartbeat OK, position missing.")

    else:
        print("\n[FAIL] No valid heartbeat received.")


if __name__ == "__main__":
    main()
