"""Receipt-based SSE freshness and optional verified capture bounds."""
from dataclasses import dataclass


def _ns(value):
    # The JSON stream uses integer nanoseconds. Never round via float.
    if type(value) is not int or not 0 <= value < 2**63:
        raise ValueError("Invalid timing value")
    return value


@dataclass(frozen=True)
class ReceiptTiming:
    """Extra delay observed since the fastest delivery on this connection."""

    backlog_ns: int

    def __post_init__(self):
        _ns(self.backlog_ns)


class ReceiptClock:
    """The original stream provides a monotonic stamp, not a clock mapping."""

    def __init__(self):
        self._baseline = None

    def frame(self, stamp_ns, receipt_ns, data):
        # Compare elapsed times on their own clocks. Constant latency from
        # the first frame is invisible. Never infer a local capture instant.
        _ns(stamp_ns)
        _ns(receipt_ns)
        if self._baseline is not None:
            source, local = self._baseline
            extra = (receipt_ns - local) - (stamp_ns - source)
            if extra > 0:
                return ReceiptTiming(extra)
        self._baseline = stamp_ns, receipt_ns
        return ReceiptTiming(0)


@dataclass(frozen=True)
class FrameTiming:
    """Local bounds, plus optional source-side timing for diagnostics."""

    earliest_ns: int
    latest_ns: int
    processing_ns: int | None = None
    source_sent_ns: int | None = None
    send_earliest_ns: int | None = None

    def __post_init__(self):
        if _ns(self.earliest_ns) > _ns(self.latest_ns):
            raise ValueError("Invalid capture interval")

    @classmethod
    def simulated(cls, capture_ns):
        # Local synthetic frames share the simulation clock. No board stamp
        # from an SSE payload is ever trusted as a local timestamp.
        return cls(capture_ns, capture_ns)

    def age_ms(self, now_ns):
        return (now_ns - self.earliest_ns) / 1e6

    def network_upper_ms(self, receipt_ns):
        if self.send_earliest_ns is not None:
            return (receipt_ns - self.send_earliest_ns) / 1e6
        return None


@dataclass(frozen=True)
class CaptureClock:
    """One connection's clock correlation, established independently of frames.

    The source samples its monotonic clock while handling the stream request.
    The local request start and header receipt bracket that instant. Only
    same-clock elapsed times are subtracted. The bound grows with drift.
    """

    source_ns: int
    before_ns: int
    after_ns: int
    rate_error_ppm: int

    def __post_init__(self):
        _ns(self.source_ns)
        if (_ns(self.before_ns) > _ns(self.after_ns)
                or type(self.rate_error_ppm) is not int or not 0 <= self.rate_error_ppm < 1_000_000):
            raise ValueError("Invalid capture clock bounds")

    @classmethod
    def from_headers(cls, headers, before_ns, after_ns):
        # Only a plain, uncached response selects the original protocol.
        # A broken explicit clock declaration must never relax the checks.
        names = ("X-Vision-Capture-Clock-Ns", "X-Vision-Clock-Rate-Error-Ppm")
        if headers.get("Age") is not None:
            raise ValueError("Cached vision stream")
        if all(headers.get(k) is None for k in names):
            return None
        if hasattr(headers, "get_all") and any(len(headers.get_all(k, [])) != 1 for k in names):
            raise ValueError("Missing or duplicate capture clock header")
        stamp, rate = (headers.get(k) for k in names)
        if not all(isinstance(v, str) and v.isascii() and v.isdecimal() and len(v) <= 19
                   for v in (stamp, rate)):
            raise ValueError("Malformed capture clock header")
        return cls(int(stamp), before_ns, after_ns, int(rate))

    def _bounds(self, source_ns, receipt_ns):
        elapsed = _ns(source_ns) - self.source_ns
        if elapsed < 0 or receipt_ns < self.after_ns:
            raise ValueError("Frame predates this clock correlation")
        uncertainty = (elapsed * self.rate_error_ppm + 999_999) // 1_000_000
        earliest = self.before_ns + elapsed - uncertainty
        latest = min(receipt_ns, self.after_ns + elapsed + uncertainty)
        if earliest > latest:
            raise ValueError("Source time is in the future")
        return earliest, latest

    def frame(self, stamp_ns, receipt_ns, data):
        earliest, latest = self._bounds(stamp_ns, receipt_ns)
        sent = send_earliest = processing = None
        if "sent_ns" in data:
            sent = _ns(data["sent_ns"])
            if sent < stamp_ns:
                raise ValueError("Send precedes capture")
            send_earliest, _ = self._bounds(sent, receipt_ns)
        if "processing_ns" in data:
            processing = _ns(data["processing_ns"])
            if sent is not None and processing > sent - stamp_ns:
                raise ValueError("Processing exceeds source interval")
            self._bounds(stamp_ns + processing, receipt_ns)
        return FrameTiming(earliest, latest, processing, sent, send_earliest)


def timing_issue(timing, receipt_ns, now_ns, max_age_ms, *, not_before_ns=None, max_rx_ms=None):
    """Recheck the local timeout and all available timing evidence at use."""
    if type(receipt_ns) is not int or type(now_ns) is not int or not 0 <= receipt_ns <= now_ns:
        return "INVALID_RECEIPT_TIME"
    limit_ns = max_age_ms * 1e6
    rx_limit_ns = limit_ns if max_rx_ms is None else max_rx_ms * 1e6
    if now_ns - receipt_ns > rx_limit_ns:
        return "STALE_TARGET"
    if isinstance(timing, ReceiptTiming):
        if now_ns - receipt_ns + timing.backlog_ns > limit_ns:
            return "STALE_BACKLOG"
        if not_before_ns is not None:
            if receipt_ns < not_before_ns:
                return "RECEIPT_BEFORE_GATE"
            if receipt_ns - not_before_ns < timing.backlog_ns:
                return "BACKLOG_BEFORE_GATE"
        return ""
    if timing is None:
        return "UNVERIFIED_CAPTURE_TIME"
    if not isinstance(timing, FrameTiming) or timing.latest_ns > receipt_ns:
        return "INVALID_FRAME_TIMING"
    if not 0 <= now_ns - timing.earliest_ns <= limit_ns:
        return "STALE_CAPTURE"
    if not_before_ns is not None and timing.earliest_ns < not_before_ns:
        return "CAPTURE_BEFORE_GATE"
    return ""
