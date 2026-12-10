import socket
import time
import select

from pymavlink.dialects.v20 import common as mav

LOCAL_IP = "192.168.31.23"

VEHICLES = {
    "body_4": ("192.168.31.216", 14550, 14551),
    "body_5": ("192.168.31.207", 14550, 14552),
}

clients = {}

try:
    for name, (ip, port, local_port) in VEHICLES.items():

        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind((LOCAL_IP, local_port))
        sock.setblocking(False)

        encoder = mav.MAVLink(
            None,
            srcSystem=245,
            srcComponent=190,
        )

        clients[sock] = {
            "name": name,
            "remote": (ip, port),
            "encoder": encoder,
            "rx": 0,
            "tx": 0,
            "bytes": 0,
            "last_rx": None,
            "max_gap": 0.0,
            "gaps_100": 0,
        }

        print(f"[OPEN] {name}: {LOCAL_IP}:{local_port} -> {ip}:{port}")

    last_heartbeat = 0.0
    last_report = time.monotonic()

    print("[START] UDP telemetry monitor")
    print("[INFO] No position targets or flight commands")

    while True:

        now = time.monotonic()

        if now - last_heartbeat >= 1.0:

            for sock, c in clients.items():

                encoder = c["encoder"]

                msg = encoder.heartbeat_encode(
                    mav.MAV_TYPE_GCS,
                    mav.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    mav.MAV_STATE_ACTIVE,
                )

                sock.sendto(
                    msg.pack(encoder),
                    c["remote"],
                )

                encoder.seq = (encoder.seq + 1) % 256
                c["tx"] += 1

            last_heartbeat = now

        readable, _, _ = select.select(
            list(clients), [], [], 0.01
        )

        for sock in readable:

            c = clients[sock]

            for _ in range(64):
                try:
                    data, addr = sock.recvfrom(65535)
                except BlockingIOError:
                    break

                if addr != c["remote"]:
                    continue

                received = time.monotonic()

                c["rx"] += 1
                c["bytes"] += len(data)

                if c["last_rx"] is not None:

                    gap = (received - c["last_rx"]) * 1000

                    c["max_gap"] = max(c["max_gap"], gap)

                    if gap > 100:
                        c["gaps_100"] += 1
                        print(
                            f"[GAP] {c['name']}: {gap:.3f} ms",
                            flush=True,
                        )

                c["last_rx"] = received

        now = time.monotonic()

        if now - last_report >= 5.0:

            dt = now - last_report

            print("\n========== UDP STATUS ==========")

            for c in clients.values():

                age = (
                    (now - c["last_rx"]) * 1000
                    if c["last_rx"] is not None
                    else float("inf")
                )

                print(
                    f"{c['name']} | "
                    f"RX={c['rx']/dt:.2f} Hz | "
                    f"TX={c['tx']/dt:.2f} Hz | "
                    f"RX={c['bytes']/dt/1000:.2f} KB/s | "
                    f"Age={age:.2f} ms | "
                    f"MaxGap={c['max_gap']:.2f} ms | "
                    f"Gap>100ms={c['gaps_100']}",
                    flush=True,
                )

                c["rx"] = 0
                c["tx"] = 0
                c["bytes"] = 0
                c["max_gap"] = 0.0
                c["gaps_100"] = 0

            last_report = now

except KeyboardInterrupt:
    print("\n[STOP] User stopped test")

finally:
    for sock in clients:
        sock.close()

    print("[CLOSED] All UDP sockets")
