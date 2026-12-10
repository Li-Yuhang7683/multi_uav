"""仅用于本机 SIH 仿真的 Offboard 接管测试。"""

import math
import time

from pymavlink.dialects.v20 import common as mav
from communication.mavlink_client import MAVLinkClient


def main():

    client = MAVLinkClient(
        vehicle_config={
            "name": "sim_1",
            "sys_id": 1,
            "comp_id": 1,
            "ip": "127.0.0.1",
            "remote_port": 14580,
            "local_port": 14540,
        },
        ground_ip="127.0.0.1",
        source_system_id=245,
        source_component_id=190,
    )

    heartbeat = None
    position = None
    heartbeat_time = 0.0
    position_time = 0.0

    try:
        client.open()

        # 获取仿真飞机实时状态
        deadline = time.monotonic() + 5.0

        while time.monotonic() < deadline:

            client.send_heartbeat()

            for received in client.receive():
                msg = received.message

                if (
                    msg.get_srcSystem() != 1
                    or msg.get_srcComponent() != 1
                ):
                    continue

                if msg.get_type() == "HEARTBEAT":
                    heartbeat = msg
                    heartbeat_time = time.monotonic()

                elif msg.get_type() == "LOCAL_POSITION_NED":
                    position = msg
                    position_time = time.monotonic()

            if heartbeat is not None and position is not None:
                break

            time.sleep(0.002)

        if heartbeat is None or position is None:
            raise RuntimeError("SITL connection failed")

        assert heartbeat.autopilot == mav.MAV_AUTOPILOT_PX4

        armed = bool(
            heartbeat.base_mode
            & mav.MAV_MODE_FLAG_SAFETY_ARMED
        )

        assert armed, "SITL is not armed"

        main_mode = (heartbeat.custom_mode >> 16) & 0xFF
        sub_mode = (heartbeat.custom_mode >> 24) & 0xFF

        assert (main_mode, sub_mode) == (4, 3), \
            "SITL must be in AUTO.LOITER (Hold)"

        target = (
            float(position.x),
            float(position.y),
            float(position.z),
        )

        assert all(math.isfinite(v) for v in target)
        assert -4.0 < target[2] < -1.5, \
            "Unexpected SITL altitude"

        print("========== SITL OFFBOARD TEST ==========")
        print("[PASS] Simulation identity verified")
        print("[PASS] Armed in Hold mode")
        print("Fixed NED target:", target)

        start = time.monotonic()
        next_send = start
        next_heartbeat = start
        next_report = start + 1.0

        ready_reported = False
        sent_count = 0

        while True:

            now = time.monotonic()

            for received in client.receive():

                msg = received.message

                if (
                    msg.get_srcSystem() != 1
                    or msg.get_srcComponent() != 1
                ):
                    continue

                if msg.get_type() == "HEARTBEAT":
                    heartbeat = msg
                    heartbeat_time = time.monotonic()

                elif msg.get_type() == "LOCAL_POSITION_NED":
                    position = msg
                    position_time = time.monotonic()

            now = time.monotonic()

            if now - heartbeat_time > 3.0:
                raise RuntimeError("Heartbeat timeout")

            if now - position_time > 0.5:
                raise RuntimeError("Position feedback timeout")

            armed = bool(
                heartbeat.base_mode
                & mav.MAV_MODE_FLAG_SAFETY_ARMED
            )

            if not armed:
                raise RuntimeError("Vehicle disarmed")

            main_mode = (heartbeat.custom_mode >> 16) & 0xFF
            sub_mode = (heartbeat.custom_mode >> 24) & 0xFF

            if main_mode != 6 and (main_mode, sub_mode) != (4, 3):
                raise RuntimeError("Unexpected flight mode")

            if now >= next_heartbeat:
                client.send_heartbeat()
                next_heartbeat = now + 1.0

            if now >= next_send:

                if not client.send_local_position_target(*target):
                    raise RuntimeError("Setpoint TX failed")

                sent_count += 1
                next_send = now + 0.05

            if (
                not ready_reported
                and now - start >= 2.0
                and sent_count >= 30
            ):
                print(
                    "[READY] Switch SITL to OFFBOARD now",
                    flush=True,
                )
                ready_reported = True

            if now >= next_report:

                mode = "OFFBOARD" if main_mode == 6 else "HOLD"

                error = math.dist(
                    target,
                    (position.x, position.y, position.z),
                )

                print(
                    f"Mode={mode} | "
                    f"TX={sent_count} | "
                    f"Position error={error:.3f} m",
                    flush=True,
                )

                next_report = now + 1.0

            time.sleep(0.002)

    except KeyboardInterrupt:
        print("\nSetpoint streaming stopped")

    finally:
        client.close()


if __name__ == "__main__":
    main()
