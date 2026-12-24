"""Judge an in-flight PX4 reset from the two messages that carry the counter."""
from collections import deque
from dataclasses import dataclass
import math

from pymavlink.dialects.v20 import common as mav

from formation.relative_tolerance import within_limit
from .yaw_state import yaw_error


MAX_RESET_POSITION_JUMP_M = 0.10
MAX_RESET_YAW_JUMP_DEG = 5.0


@dataclass(frozen=True)
class ResetEvent:
    event_id: int
    vehicle_name: str
    receive_ns: int
    counter_before: int
    counter_after: int
    reason: str
    source_gap_ms: float | None = None
    receive_gap_ms: float | None = None
    before_ned_m: tuple | None = None
    after_ned_m: tuple | None = None
    jump_m: float | None = None
    yaw_jump_deg: float | None = None

    @property
    def continued(self):
        return self.reason in ("RESET_WITHIN_10CM", "RESET_WITHIN_LIMIT")


def _yaw(q):
    # PX4 ODOMETRY uses the w, x, y, z convention. Reject undefined headings.
    w, x, y, z = q
    if not math.isclose(math.hypot(w, x, y, z), 1., abs_tol=1e-3):
        raise ValueError("Invalid attitude")
    north = w*w + x*x - y*y - z*z
    east = 2*(w*z + x*y)
    if math.hypot(north, east) < 1e-9:
        raise ValueError("Undefined heading")
    return math.atan2(east, north)


class FlightResetReview:
    """Per-flight, per-aircraft decisions. No waiting, disk I/O or control output."""

    def __init__(self, max_age_ms, *, position_m=MAX_RESET_POSITION_JUMP_M,
                 yaw_deg=MAX_RESET_YAW_JUMP_DEG):
        if not all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in (position_m, yaw_deg)):
            raise ValueError("Invalid reset jump thresholds")
        self.position_m, self.yaw_deg = position_m, yaw_deg
        if not math.isfinite(max_age_ms) or max_age_ms <= 0:
            raise ValueError("Invalid reset feedback age")
        self.max_age_ms = max_age_ms
        self.events = deque(maxlen=128)
        self.latest = {}
        self.count = 0

    def check(self, state, previous, current, *, timestamp_valid=True):
        self.count += 1
        details = dict(event_id=self.count, vehicle_name=state.name,
                       receive_ns=current.receive_time_ns,
                       counter_before=state.reset.odometry_reset_counter,
                       counter_after=current.message.reset_counter)
        try:
            reason = (self._reason(previous, current, details)
                      if timestamp_valid else "RESET_ODOMETRY_STALE")
        except (AttributeError, TypeError, ValueError, OverflowError):
            reason = "RESET_ODOMETRY_INVALID"
        event = ResetEvent(reason=reason, **details)
        self.events.append(event)
        self.latest[state.name] = event
        return event.continued

    def _reason(self, previous, current, details):
        if previous is None or previous.message.reset_counter != details["counter_before"]:
            return "RESET_ODOMETRY_MISSING"
        a, b = previous.message, current.message
        if (a.frame_id != mav.MAV_FRAME_LOCAL_NED or b.frame_id != a.frame_id
                or getattr(a, "quality", 0) < 0 or getattr(b, "quality", 0) < 0):
            return "RESET_ODOMETRY_INVALID"
        gap = (b.time_usec - a.time_usec) / 1000
        rx_gap = (current.receive_time_ns - previous.receive_time_ns) / 1e6
        details.update(source_gap_ms=gap, receive_gap_ms=rx_gap)
        if not (a.time_usec > 0 and 0 < gap <= self.max_age_ms and 0 <= rx_gap <= self.max_age_ms):
            return "RESET_ODOMETRY_STALE"
        before, after = (a.x, a.y, a.z), (b.x, b.y, b.z)
        if not all(map(math.isfinite, before + after)):
            return "RESET_ODOMETRY_INVALID"
        # A rigid NED-to-WORLD transform preserves the 3D distance.
        jump = math.dist(before, after)
        details.update(before_ned_m=before, after_ned_m=after, jump_m=jump)
        # ODOMETRY positions are float32. At 1 m, a 1.0 -> 1.1 m step
        # decodes as 0.10000002384 m. Compare to the nearest micrometre
        # but retain the original distance in the event.
        default_position = self.position_m == MAX_RESET_POSITION_JUMP_M
        if not within_limit(round(jump, 6), self.position_m):
            return "RESET_POSITION_EXCEEDS_10CM" if default_position else "RESET_POSITION_EXCEEDS_LIMIT"
        yaw_jump = abs(math.degrees(yaw_error(_yaw(b.q), _yaw(a.q))))
        details["yaw_jump_deg"] = yaw_jump
        if not within_limit(yaw_jump, self.yaw_deg):
            return "RESET_YAW_DISCONTINUITY"
        return "RESET_WITHIN_10CM" if default_position else "RESET_WITHIN_LIMIT"
