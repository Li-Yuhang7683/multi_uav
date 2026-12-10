"""
仅用于本机 PX4 SITL 的模拟遥控器。
不支持真实飞机，不发送解锁或模式切换命令。
"""

import socket
import time

from pymavlink.dialects.v20 import common as mav


LOCAL = ("127.0.0.1", 14550)
REMOTE = ("127.0.0.1", 18570)

TARGET_SYS_ID = 1
TARGET_COMP_ID = 1

FREQUENCY_HZ = 20
PERIOD = 1.0 / FREQUENCY_HZ


class UDPWriter:

    def __init__(self, sock):
        self.sock = sock

    def write(self, data):
        return self.sock.send(data)


def main():

    with socket.socket(
        socket.AF_INET,
        socket.SOCK_DGRAM,
    ) as sock:

        sock.bind(LOCAL)
        sock.connect(REMOTE)
        sock.setblocking(False)

        tx = mav.MAVLink(
            UDPWriter(sock),
            srcSystem=255,
            srcComponent=190,
        )

        rx = mav.MAVLink(None)
        rx.robust_parsing = True

        print("========== SITL MANUAL CONTROL ==========")
        print("Local:", LOCAL)
        print("Remote:", REMOTE)
        print("Frequency:", FREQUENCY_HZ, "Hz")

        def send_heartbeat():
            tx.heartbeat_send(
                mav.MAV_TYPE_GCS,
                mav.MAV_AUTOPILOT_INVALID,
                0,
                0,
                mav.MAV_STATE_ACTIVE,
            )

        # 首先确认仿真飞控身份及未解锁状态
        deadline = time.monotonic() + 5.0
        verified = False

        send_heartbeat()

        while time.monotonic() < deadline:

            try:
                data = sock.recv(65535)
            except BlockingIOError:
                time.sleep(0.01)
                continue

            for msg in rx.parse_buffer(data) or []:

                if msg.get_type() != "HEARTBEAT":
                    continue

                if (
                    msg.get_srcSystem() != TARGET_SYS_ID
                    or msg.get_srcComponent() != TARGET_COMP_ID
                ):
                    continue

                if (
                    msg.autopilot
                    != mav.MAV_AUTOPILOT_PX4
                ):
                    continue

                if (
                    msg.base_mode
                    & mav.MAV_MODE_FLAG_SAFETY_ARMED
                ):
                    raise RuntimeError(
                        "SITL already armed at startup"
                    )

                verified = True
                break

            if verified:
                break

        if not verified:
            raise RuntimeError(
                "SITL identity verification failed"
            )

        print("[PASS] SITL identity verified")
        print("[PASS] SITL disarmed at startup")
        print("Sending neutral manual control...")
        print("Press Ctrl+C to stop")

        sent_count = 0
        next_heartbeat = 0.0
        next_report = time.monotonic() + 1.0

        try:

            while True:

                now = time.monotonic()

                if now >= next_heartbeat:
                    send_heartbeat()
                    next_heartbeat = now + 1.0

                tx.manual_control_send(
                    TARGET_SYS_ID,
                    0,    # pitch
                    0,    # roll
                    500,  # throttle
                    0,    # yaw
                    0,    # buttons
                )

                sent_count += 1

                # 清理接收缓冲区
                for _ in range(64):
                    try:
                        sock.recv(65535)
                    except BlockingIOError:
                        break

                if now >= next_report:
                    print(
                        f"Manual packets: {sent_count}",
                        flush=True,
                    )
                    next_report = now + 1.0

                time.sleep(PERIOD)

        except KeyboardInterrupt:
            print("\nManual control stopped")


if __name__ == "__main__":
    main()
