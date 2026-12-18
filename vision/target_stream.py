"""Read-only camera-relative target SSE contract, no flight control authority."""
from dataclasses import asdict, dataclass
import json
import math
from threading import Lock
import time

TARGET_STREAM_URL = "http://192.168.32.100:5001/api/arm/target/stream"
DEFAULT_MAX_AGE_MS = 200.0
MAX_EVENT_BYTES = 16384


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ValueError("Non-finite or nonnumeric vision field")
    return float(value)


def _integer(value):
    if type(value) is not int or value < 0:
        raise ValueError("Invalid vision integer")
    return value


@dataclass(frozen=True)
class VisionTarget:
    frame_id: int
    stamp_ns: int
    tag_id: int
    tag_xyz_mm: tuple
    arm_yaw_deg: float
    aircraft_yaw_deg: float
    yaw_error_deg: float
    yaw_ok: bool

    @classmethod
    def from_payload(cls, payload):
        return cls.from_document(json.loads(payload))

    @classmethod
    def from_document(cls, data):
        if not isinstance(data, dict) or type(data.get("valid")) is not bool:
            raise ValueError("Invalid target validity flag")
        # Invalid events may omit pose fields. Never carry forward a valid pose.
        if data["valid"] is False:
            return None
        xyz = data.get("tag_xyz_mm")
        if not isinstance(xyz, list) or len(xyz) != 3:
            raise ValueError("Invalid tag coordinates")
        if type(data.get("yaw_ok")) is not bool:
            raise ValueError("Invalid yaw_ok")
        yaw_error = _number(data.get("yaw_error_deg"))
        if not -180 <= yaw_error <= 180:
            raise ValueError("Invalid yaw error range")
        return cls(_integer(data.get("frame_id")), _integer(data.get("stamp_ns")),
                   _integer(data.get("tag_id")), tuple(_number(v) for v in xyz),
                   _number(data.get("arm_yaw_deg")), _number(data.get("aircraft_yaw_deg")),
                   yaw_error, data["yaw_ok"])


def iter_target_payloads(lines):
    """SSE event framing: blank line terminates event, comments are ignored."""
    event, data, size = None, [], 0
    for raw in lines:
        if isinstance(raw, bytes):
            raw = raw.decode("utf-8", errors="strict")
        size += len(raw.encode("utf-8"))
        if size > MAX_EVENT_BYTES:
            raise ValueError("SSE event too large")
        line = raw.rstrip("\r\n")
        if line == "":
            if event == "target" and data:
                yield "\n".join(data)
            event, data, size = None, [], 0
            continue
        if line.startswith(":"):
            # A lone keepalive must not accumulate bytes indefinitely.
            if not data and event is None:
                size = 0
            continue
        field, _, value = line.partition(":")
        if value.startswith(" "):
            value = value[1:]
        if field == "event":
            event = value
        elif field == "data":
            data.append(value)
    # Do not emit an incomplete event when the connection closes.


@dataclass(frozen=True)
class VisionObservation:
    now_ns: int
    connected: bool
    sample: VisionTarget | None
    receipt_ns: int | None
    continuity: int
    reason: str

    @property
    def age_ms(self):
        return None if self.receipt_ns is None else (self.now_ns-self.receipt_ns)/1e6


class LatestVisionTarget:
    """Thread-safe latest-only snapshot; never compare remote and local clocks."""
    def __init__(self, *, max_age_ms=DEFAULT_MAX_AGE_MS):
        self._max_age_ns = int(_number(max_age_ms) * 1e6)
        if self._max_age_ns <= 0:
            raise ValueError("Invalid vision feedback age")
        self._lock = Lock()
        self._connected = False
        self._last_stamp = None
        self._sample = None
        self._receipt_ns = None
        self._reason = "NOT_CONNECTED"
        self._continuity = 0

    def begin_connection(self):
        with self._lock:
            self._connected = True
            self._continuity += 1
            self._last_stamp = self._sample = self._receipt_ns = None
            self._reason = "WAITING_TARGET"

    def end_connection(self):
        with self._lock:
            self._connected = False
            self._continuity += 1
            self._sample = self._receipt_ns = None
            self._reason = "DISCONNECTED"

    def accept(self, payload, *, receipt_ns=None):
        now = time.monotonic_ns() if receipt_ns is None else receipt_ns
        if type(now) is not int or now < 0:
            raise ValueError("Invalid local receipt timestamp")
        stamp = None
        try:
            data = json.loads(payload)
            target = VisionTarget.from_document(data)
            if target is not None:
                stamp = target.stamp_ns
            elif type(data.get("stamp_ns")) is int and data["stamp_ns"] >= 0:
                stamp = data["stamp_ns"]
            reason = "INVALID_TARGET" if target is None else ""
        except (ValueError, TypeError, OverflowError, RecursionError):
            target, reason = None, "INVALID_PAYLOAD"
        with self._lock:
            if not self._connected:
                return
            if stamp is not None:
                if self._last_stamp is not None and stamp <= self._last_stamp:
                    target, reason = None, "NON_MONOTONIC_SOURCE_STAMP"
                else:
                    self._last_stamp = stamp
            # Preserve discontinuities even when invalid/reconnected/tag-change
            # events arrive and recover entirely between two consumer ticks.
            if (target is None
                    or (self._receipt_ns is not None
                        and not 0 <= now-self._receipt_ns <= self._max_age_ns)
                    or (target is not None and self._sample is not None
                        and target.tag_id != self._sample.tag_id)):
                self._continuity += 1
            self._sample, self._receipt_ns, self._reason = target, now, reason

    def observation(self, *, now_ns=None):
        """Atomic read with local timestamp and continuity marker."""
        with self._lock:
            now = time.monotonic_ns() if now_ns is None else now_ns
            age = None if self._receipt_ns is None else now - self._receipt_ns
            sample = self._sample
            reason = self._reason
            if sample is not None and (age is None or not 0 <= age <= self._max_age_ns):
                sample, reason = None, "STALE_TARGET"
            return VisionObservation(now,self._connected,sample,self._receipt_ns,
                                     self._continuity,reason)

    def snapshot(self, *, now_ns=None):
        obs=self.observation(now_ns=now_ns)
        return {"connected": obs.connected, "usable": obs.sample is not None,
                "age_ms": None if obs.age_ms is None else round(obs.age_ms,3),
                "reason": obs.reason, "target": None if obs.sample is None else asdict(obs.sample),
                "control_enabled": False}
