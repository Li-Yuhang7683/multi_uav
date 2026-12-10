import math
import socket
import select
import time

from pymavlink.dialects.v20 import common as mav

from communication.fleet_manager import FleetManager
from controller.setpoint_streamer import SetpointStreamer
from state.vehicle_state import Vector3

LOCAL_IP = "192.168.31.23"

VEHICLES = {
    "body_4": (4, "192.168.31.216", 14551),
    "body_5": (5, "192.168.31.207", 14552),
}

fleet = FleetManager("config/vehicles.json")
links = {}
targets = {}
last_hb = 0.0

assert not fleet.is_open

def poll():
    global last_hb

    now = time.monotonic()

    if now - last_hb >= 1.0:

        for c in links.values():

            enc = c["encoder"]

            msg = enc.heartbeat_encode(
                mav.MAV_TYPE_GCS,
                mav.MAV_AUTOPILOT_INVALID,
                0, 0,
                mav.MAV_STATE_ACTIVE,
            )

            c["sock"].send(msg.pack(enc))
            enc.seq = (enc.seq + 1) % 256

        last_hb = now

    readable, _, _ = select.select(
        [c["sock"] for c in links.values()],
        [], [], 0.005
    )

    for name, c in links.items():

        if c["sock"] not in readable:
            continue

        for _ in range(64):

            try:
                raw = c["sock"].recv(65535)
            except BlockingIOError:
                break

            messages = c["decoder"].parse_buffer(raw) or []

            for msg in messages:

                if (
                    msg.get_srcSystem() != c["sysid"]
                    or msg.get_srcComponent() != 1
                ):
                    continue

                ts = time.monotonic()
                kind = msg.get_type()

                if kind == "HEARTBEAT":

                    armed = bool(
                        msg.base_mode
                        & mav.MAV_MODE_FLAG_SAFETY_ARMED
                    )

                    mode = (msg.custom_mode >> 16) & 0xff

                    if armed or mode == 6:
                        raise RuntimeError(
                            name + ":ARMED_OR_OFFBOARD"
                        )

                    c["hb_time"] = ts

                elif kind == "LOCAL_POSITION_NED":

                    c["position"] = Vector3(
                        msg.x, msg.y, msg.z
                    )
                    c["pos_time"] = ts

                elif kind == "ATTITUDE":

                    c["yaw"] = msg.yaw
                    c["yaw_time"] = ts

                elif kind == "ATTITUDE_QUATERNION":

                    w, x, y, z = (
                        msg.q1, msg.q2,
                        msg.q3, msg.q4
                    )

                    c["yaw"] = math.atan2(
                        2 * (w*z + x*y),
                        1 - 2 * (y*y + z*z)
                    )

                    c["yaw_time"] = ts


def ready(c, now):

    return (
        c.get("position") is not None
        and c.get("yaw") is not None
        and 0 <= now - c.get("hb_time", 0) <= 2.0
        and 0 <= now - c.get("pos_time", 0) <= 0.1
        and 0 <= now - c.get("yaw_time", 0) <= 0.1
        and all(
            math.isfinite(v)
            for v in c["position"].as_tuple()
        )
        and math.isfinite(c["yaw"])
    )


try:

    for name, (sysid, ip, port) in VEHICLES.items():

        client = fleet.get_client(name)
        assert client.sock is None

        sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_DGRAM
        )

        sock.bind((LOCAL_IP, port))
        sock.connect((ip, 14550))
        sock.setblocking(False)

        client.sock = sock

        decoder = mav.MAVLink(None)
        decoder.robust_parsing = True

        links[name] = {
            "sysid": sysid,
            "sock": sock,
            "client": client,
            "encoder": mav.MAVLink(
                None,
                srcSystem=245,
                srcComponent=190,
            ),
            "decoder": decoder,
            "streamer": SetpointStreamer(
                client.send_local_position_target
            ),
            "sent": 0,
        }

        print("[OPEN]", name, sock.getsockname())

    print("[WAIT] Checking both vehicles")

    deadline = time.monotonic() + 15.0

    while True:

        poll()
        now = time.monotonic()

        if all(ready(c, now) for c in links.values()):
            break

        if now > deadline:
            raise RuntimeError("INITIAL_FEEDBACK_TIMEOUT")

    for name, c in links.items():

        targets[name] = (
            c["position"],
            c["yaw"]
        )

        print(
            "[LOCK]", name,
            "XYZ:", c["position"].as_tuple(),
            "Yaw(deg):", math.degrees(c["yaw"]),
        )

    input(
        "\nConfirm both vehicles disarmed, "
        "propellers removed. Press Enter: "
    )

    # Drain queued feedback, then require fresh feedback.
    for c in links.values():

        c.pop("hb_time", None)
        c.pop("pos_time", None)
        c.pop("yaw_time", None)

        while True:
            try:
                c["sock"].recv(65535)
            except BlockingIOError:
                break

    deadline = time.monotonic() + 5.0

    while True:

        poll()
        now = time.monotonic()

        if all(ready(c, now) for c in links.values()):
            break

        if now > deadline:
            raise RuntimeError("FEEDBACK_RECHECK_FAILED")

    # Refresh the ground target after confirmation.
    for name, c in links.items():
        targets[name] = (c["position"], c["yaw"])

    start_ns = time.monotonic_ns()

    for c in links.values():
        c["streamer"].start(start_ns)

    print("[START] 20-second ground reception test")

    deadline = time.monotonic() + 20.0

    while time.monotonic() < deadline:

        poll()

        now = time.monotonic()
        now_ns = time.monotonic_ns()

        for name, c in links.items():

            if not ready(c, now):
                raise RuntimeError(
                    name + ":FEEDBACK_INVALID"
                )

            position, yaw = targets[name]

            drift = math.dist(
                c["position"].as_tuple(),
                position.as_tuple()
            )

            yaw_error = abs(math.atan2(
                math.sin(c["yaw"] - yaw),
                math.cos(c["yaw"] - yaw),
            ))

            if drift > 0.05:
                raise RuntimeError(
                    name + ":GROUND_POSITION_CHANGED"
                )

            if yaw_error > math.radians(5):
                raise RuntimeError(
                    name + ":GROUND_YAW_CHANGED"
                )

        for name, c in links.items():

            position, yaw = targets[name]

            sent = c["streamer"].tick(
                position,
                now_ns=now_ns,
                yaw=yaw,
            )

            if sent:
                c["sent"] += 1

            if c["streamer"].failed:
                raise RuntimeError(
                    name + ":" + c["streamer"].reason
                )

    print("[PASS] GROUND TRANSMISSION COMPLETE")

except (Exception, KeyboardInterrupt) as exc:

    print("[ABORTED]", exc)

finally:

    print("\n========== FINAL RESULT ==========")

    for name, c in links.items():

        c["streamer"].stop()
        c["client"].sock = None
        c["sock"].close()

        print(
            name,
            "Position targets sent:",
            c["sent"]
        )

    print("Position transmission: STOPPED")
