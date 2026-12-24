"""Read-only camera-relative target SSE contract, no flight control authority."""
from dataclasses import asdict, dataclass
import json
import math
from threading import Lock
import time

from vision.frame_timing import CaptureClock, FrameTiming, ReceiptClock, ReceiptTiming, timing_issue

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
class ChildPowerSignal:
    """One unbroken run of board events. A missing pose is not a missing switch."""
    value: bool
    receipt_ns: int
    low_ns: int | None
    high_since_ns: int | None
    expires_ns: int

    @property
    def high_ns(self):
        return self.receipt_ns - self.high_since_ns if self.value else 0

    def fresh(self, now_ns):
        return self.receipt_ns <= now_ns <= self.expires_ns

    @classmethod
    def advance(cls, previous, value, now, *, max_gap_ns, timeout_ns, timing):
        if type(value) is not bool:
            return None
        if previous is not None:
            if now <= previous.receipt_ns:
                return None
            if not previous.fresh(now) or now - previous.receipt_ns > max_gap_ns:
                previous = None
        # Use local event times for the dwell. Known image delay can only
        # shorten eligibility. Invalid-pose events may have no image clock.
        earliest = now
        if isinstance(timing, FrameTiming):
            earliest = timing.earliest_ns
        elif isinstance(timing, ReceiptTiming):
            earliest -= timing.backlog_ns
        if now - earliest > timeout_ns:
            return None
        if not value:
            return cls(False, now, earliest, None, earliest + timeout_ns)
        low = previous.low_ns if previous else None
        start = previous.high_since_ns if previous and previous.value else now
        return cls(True, now, low, start, earliest + timeout_ns)


@dataclass(frozen=True)
class VisionObservation:
    now_ns: int
    connected: bool
    sample: VisionTarget | None
    receipt_ns: int | None
    continuity: int
    reason: str
    # A changed continuity marker can expose a break hidden between control ticks.
    # Its reason distinguishes a stream interruption from a latched fault.
    last_break_reason: str = ""
    timing: FrameTiming | ReceiptTiming | None = None
    # Retain the parsed event for diagnostics without exposing a rejected pose
    # as a control sample. This never carries a pose from an earlier event.
    raw_sample: VisionTarget | None = None
    receiver_max_age_ms: float | None = None
    receiver_max_rx_ms: float | None = None
    receipt_gap_ms: float | None = None
    power: ChildPowerSignal | None = None

    def power_at(self, now_ns):
        if self.connected and self.power is not None and self.power.fresh(now_ns):
            return self.power
        return None

    def rejection(self, now_ns, max_age_ms, *, not_before_ns=None):
        """Consumers check again at the actual control tick, after the atomic read."""
        if not self.connected or self.sample is None or self.reason:
            return self.reason or ("DISCONNECTED" if not self.connected else "INVALID_TARGET")
        if self.receiver_max_age_ms is not None:
            max_age_ms = min(max_age_ms, self.receiver_max_age_ms)
        return timing_issue(self.timing, self.receipt_ns, now_ns, max_age_ms, max_rx_ms=self.receiver_max_rx_ms,
                            not_before_ns=not_before_ns)

    def position_rejection(self, now_ns, max_age_ms, tag_id, *, not_before_ns=None):
        issue = self.rejection(now_ns, max_age_ms, not_before_ns=not_before_ns)
        if issue:
            return issue
        if self.sample.tag_id != tag_id:
            return "WRONG_TAG"
        xyz = self.sample.tag_xyz_mm
        if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
            return "INVALID_TAG_XYZ"
        return "" if xyz[2] > 0 else "NONPOSITIVE_DEPTH"

    def yaw_rejection(self, now_ns, max_age_ms, tag_id, *, not_before_ns=None):
        issue = self.rejection(now_ns, max_age_ms, not_before_ns=not_before_ns)
        if issue:
            return issue
        if self.sample.tag_id != tag_id:
            return "WRONG_TAG"
        if not -180 < self.sample.yaw_error_deg < 180:
            return "INVALID_YAW"
        return ""

    def age_at_ms(self, now_ns):
        return self.timing.age_ms(now_ns) if isinstance(self.timing, FrameTiming) else None

    @property
    def timing_mode(self):
        if isinstance(self.timing, ReceiptTiming):
            return "RECEIPT"
        if isinstance(self.timing, FrameTiming):
            return "CAPTURE"
        return None

    @property
    def backlog_ms(self):
        return self.timing.backlog_ns/1e6 if isinstance(self.timing, ReceiptTiming) else None

    @property
    def capture_timing(self):
        return self.timing if isinstance(self.timing, FrameTiming) else None

    def rx_age_at_ms(self, now_ns):
        return None if self.receipt_ns is None else (now_ns-self.receipt_ns)/1e6

    @property
    def age_ms(self):
        return self.age_at_ms(self.now_ns)

    @property
    def rx_age_ms(self):
        return self.rx_age_at_ms(self.now_ns)


class LatestVisionTarget:
    """Thread-safe latest-only snapshot; never compare remote and local clocks."""
    def __init__(self, *, max_age_ms=DEFAULT_MAX_AGE_MS, max_rx_ms=None, max_gap_ms=None,
                 require_positive_depth=False, power_timeout_ms=None):
        self._require_positive_depth = require_positive_depth
        self._max_age_ms = _number(max_age_ms)
        self._max_rx_ms = self._max_age_ms if max_rx_ms is None else _number(max_rx_ms)
        gap_ms = self._max_age_ms if max_gap_ms is None else _number(max_gap_ms)
        if not all(1 <= ms * 1e6 < math.inf for ms in (self._max_age_ms, self._max_rx_ms, gap_ms)):
            raise ValueError("Invalid vision feedback age")
        self._max_gap_ns = int(gap_ms * 1e6)
        power_ms = min(self._max_rx_ms, self._max_age_ms)
        if power_timeout_ms is not None:
            power_ms = min(power_ms, _number(power_timeout_ms))
        if power_ms * 1e6 < 1:
            raise ValueError("Invalid power signal timeout")
        self._power_timeout_ns = round(power_ms * 1e6)
        self._power = None
        self._gap_ms = None
        self._lock = Lock()
        self._connected = False
        self._clock = self._timing = self._raw_sample = None
        self._last_stamp = None
        self._sample = None
        self._receipt_ns = None
        self._reason = "NOT_CONNECTED"
        self._continuity = 0
        self._last_break_reason = ""

    def begin_connection(self, *, clock=None):
        if clock is not None and not isinstance(clock, CaptureClock):
            raise ValueError("Invalid stream clock")
        with self._lock:
            # A plain SSE connection uses only local receipts and intervals
            # between board stamps. A reconnect must reset that baseline.
            self._clock = ReceiptClock() if clock is None else clock
            self._power = None
            self._timing = self._raw_sample = None
            self._connected = True
            if self._continuity:
                self._last_break_reason = "RECONNECTED"
            self._continuity += 1
            self._last_stamp = self._sample = self._receipt_ns = None
            self._gap_ms = None
            self._reason = "WAITING_TARGET"

    def end_connection(self):
        with self._lock:
            self._connected = False
            self._power = None
            self._clock = self._timing = self._raw_sample = None
            self._last_break_reason = "DISCONNECTED"
            self._continuity += 1
            self._sample = self._receipt_ns = None
            self._gap_ms = None
            self._reason = "DISCONNECTED"

    def accept(self, payload, *, receipt_ns=None):
        now = time.monotonic_ns() if receipt_ns is None else receipt_ns
        if type(now) is not int or now < 0:
            raise ValueError("Invalid local receipt timestamp")
        stamp = None
        power = None
        try:
            data = json.loads(payload)
            target = VisionTarget.from_document(data)
            # Tag 0 is fixed for the live pair. A no-pose event may omit the ID.
            tag, source = data.get("tag_id"), data.get("stamp_ns")
            if ((tag is None or (type(tag) is int and tag == 0))
                    and (source is None or (type(source) is int and 0 <= source < 2**63))):
                power = data.get("child_power_off")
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
            self._raw_sample = target
            self._timing = None
            replay = (stamp is not None and self._last_stamp is not None and stamp <= self._last_stamp)
            # Replays cannot update the receipt baseline. An explicit
            # capture clock is stateless and can still diagnose their age.
            if target is not None and (not replay or isinstance(self._clock, CaptureClock)):
                if self._receipt_ns is not None and now < self._receipt_ns:
                    reason = "INVALID_RECEIPT_TIME"
                else:
                    try:
                        self._timing = self._clock.frame(stamp, now, data)
                        reason = timing_issue(self._timing, now, now, self._max_age_ms, max_rx_ms=self._max_rx_ms)
                    except ValueError:
                        reason = "INVALID_FRAME_TIMING"
            if replay:
                if reason != "STALE_CAPTURE":
                    reason = "NON_MONOTONIC_SOURCE_STAMP"
            elif stamp is not None:
                self._last_stamp = stamp
            if not reason and self._require_positive_depth and target.tag_xyz_mm[2] <= 0:
                reason = "NONPOSITIVE_DEPTH"
            # Count every SSE event, including changes hidden between TX ticks.
            # Only an explicit valid=false may supply a signal without a pose.
            self._power = ChildPowerSignal.advance(
                self._power, power if reason in ("", "INVALID_TARGET") else None, now,
                max_gap_ns=self._max_gap_ns, timeout_ns=self._power_timeout_ns, timing=self._timing)
            if reason:
                target = None
            # Preserve discontinuities even when invalid/reconnected/tag-change
            # events arrive and recover entirely between two consumer ticks.
            gap = None if self._receipt_ns is None else now - self._receipt_ns
            self._gap_ms = None if gap is None else gap / 1e6
            if (target is None
                    or (gap is not None and not 0 <= gap <= self._max_gap_ns)
                    or (target is not None and self._sample is not None
                        and target.tag_id != self._sample.tag_id)):
                self._continuity += 1
                if target is None:
                    self._last_break_reason = reason
                elif self._sample is not None and target.tag_id != self._sample.tag_id:
                    self._last_break_reason = "TAG_CHANGED"
                else:
                    self._last_break_reason = "RECEIPT_GAP"
            self._sample, self._receipt_ns, self._reason = target, now, reason

    def observation(self, *, now_ns=None):
        """Atomic read with local timestamp and continuity marker."""
        with self._lock:
            now = time.monotonic_ns() if now_ns is None else now_ns
            sample = self._sample
            reason = self._reason
            if sample is not None:
                reason = timing_issue(self._timing, self._receipt_ns, now, self._max_age_ms,
                                      max_rx_ms=self._max_rx_ms)
                if reason:
                    sample = None
            return VisionObservation(now, self._connected, sample, self._receipt_ns,
                                     self._continuity, reason, self._last_break_reason,
                                     timing=self._timing, raw_sample=self._raw_sample,
                                     receiver_max_age_ms=self._max_age_ms,
                                     receiver_max_rx_ms=self._max_rx_ms, receipt_gap_ms=self._gap_ms,
                                     power=self._power if self._power and self._power.fresh(now) else None)

    def snapshot(self, *, now_ns=None):
        obs=self.observation(now_ns=now_ns)
        diagnostic = (obs.raw_sample if obs.reason == "UNVERIFIED_CAPTURE_TIME"
                      and obs.receipt_ns is not None
                      and 0 <= obs.now_ns - obs.receipt_ns <= min(self._max_rx_ms, self._max_age_ms)*1e6 else None)
        return {"connected": obs.connected, "usable": obs.sample is not None,
                "child_power_off": obs.power.value if obs.power else None,
                "age_ms": obs.age_ms, "rx_age_ms": obs.rx_age_ms,
                "timing_mode": obs.timing_mode, "backlog_ms": obs.backlog_ms, "receipt_gap_ms": obs.receipt_gap_ms,
                "diagnostic_target": asdict(diagnostic) if diagnostic is not None else None,
                "reason": obs.reason, "target": None if obs.sample is None else asdict(obs.sample),
                "control_enabled": False}
