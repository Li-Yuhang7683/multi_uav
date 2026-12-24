"""One-way transfer from final-point navigation to a clamped follower.

The scalar is PX4's normalized collective setpoint, never a force measurement.
Only the navigation owner may advance the ramp or call the transport.
"""
from dataclasses import dataclass
import math

from controller.visual_yaw_hover import HOLD_TRACKING_LIMIT_M, TAKEOVER_TIMEOUT_S
from formation.relative_tolerance import within_limit
from localization.models import finite_number

THRUST_AGE_NS = 200_000_000
WORLD_FRAME = "WORLD_FLU"
LEADER_FRAME = "LEADER_FLU"


@dataclass(frozen=True)
class UnloadProtection:
    """Per-run limits, never supplied by the in-flight confirmation request."""
    thrust_age_ms: float = THRUST_AGE_NS / 1e6
    thrust_attitude_age_ms: float = THRUST_AGE_NS / 1e6
    thrust_skew_ms: float = THRUST_AGE_NS / 1e6
    unload_request_ms: float = THRUST_AGE_NS / 1e6
    unload_displacement_m: float = HOLD_TRACKING_LIMIT_M
    unload_takeover_s: float = TAKEOVER_TIMEOUT_S

    @property
    def thrust_age_ns(self):
        return round(self.thrust_age_ms * 1e6)

    @property
    def unload_request_ns(self):
        return round(self.unload_request_ms * 1e6)


@dataclass(frozen=True)
class UnloadSettings:
    enabled: bool = False
    duration_s: float = 3.
    remaining_pct: float = 20.
    auto_hold_ms: float = 100.

    def __post_init__(self):
        if type(self.enabled) is not bool:
            raise ValueError("卸力开关无效")
        if (not finite_number(self.duration_s) or self.duration_s < .1
                or not math.isfinite(self.duration_s * 1e9)):
            raise ValueError("卸力时间至少为 0.1 秒")
        if not finite_number(self.remaining_pct) or not 0 < self.remaining_pct < 100:
            raise ValueError("剩余推力须大于 0% 且小于 100%")
        if not finite_number(self.auto_hold_ms) or not 1 <= self.auto_hold_ms * 1e6 < math.inf:
            raise ValueError("板卡连续确认时长须为正数，且能换算为至少 1 纳秒")

    @classmethod
    def parse(cls, data):
        required = {"enabled", "duration_s", "remaining_pct"}
        if not isinstance(data, dict) or set(data) not in (required, required | {"auto_hold_ms"}):
            raise ValueError("请完整设置抓取卸力参数")
        return cls(**data)

    @property
    def auto_hold_ns(self):
        return round(self.auto_hold_ms * 1e6)

    def target(self, initial):
        """Reject a non-positive or underflowing float32 before relinquishing position."""
        end = initial * (self.remaining_pct / 100.)
        if not self.enabled or not 2**-126 <= end < initial <= 1:
            raise ValueError("UNLOAD_INVALID_THRUST")
        return end


@dataclass(frozen=True)
class CaptureRequest:
    phase: str
    index: int
    confirmed_ns: int
    sample_ns: int
    thrust: float
    settings: UnloadSettings
    source: str = "manual"


class CaptureUnload:
    """Never resume position targets, including on an operator takeover."""
    def __init__(self, request, anchor, now_ns, *, displacement_limit_m=HOLD_TRACKING_LIMIT_M,
                 frame=WORLD_FRAME):
        if frame not in (WORLD_FRAME, LEADER_FRAME):
            raise ValueError("Invalid capture displacement frame")
        self.frame = frame
        self.displacement_limit_m = displacement_limit_m
        self.request = request
        self.anchor = anchor
        self.start_ns = now_ns
        self.duration_ns = round(request.settings.duration_s * 1e9)
        self.end = request.settings.target(request.thrust)
        self.elapsed_ns = 0
        self.last = None
        self.displacement_m = 0.
        self.interrupted = False

    @property
    def terminal_sent(self):
        # tick() commits these only after a successful TX. A later takeover
        # can freeze this value but cannot complete an interrupted ramp.
        return self.elapsed_ns == self.duration_ns and self.last == self.end

    @property
    def phase(self):
        if self.interrupted:
            return "UNLOAD_TAKEOVER"
        return "UNLOAD_HOLD" if self.terminal_sent else "UNLOADING"

    def displaced(self, position):
        self.displacement_m = math.dist(self.anchor.as_tuple(), position.as_tuple())
        return not within_limit(self.displacement_m, self.displacement_limit_m)

    def tick(self, now_ns, streamer, sender):
        if now_ns < streamer.next_send_ns:
            return False
        elapsed = self.elapsed_ns
        value = self.last
        if value is None:
            value = self.request.thrust
        elif not self.interrupted:
            # A delayed send cannot skip ramp samples or trigger a catch-up burst.
            elapsed = min(self.duration_ns, now_ns-self.start_ns, elapsed+streamer.period_ns)
            t = elapsed/self.duration_ns
            blend = t*t*t*(10 + t*(-15 + 6*t))
            value = self.end if elapsed == self.duration_ns else max(
                self.end, min(value, self.request.thrust + (self.end-self.request.thrust)*blend))
        if not streamer.tick_unload(sender, value, now_ns=now_ns):
            return False
        self.last, self.elapsed_ns = value, elapsed
        return True

    def snapshot(self):
        return dict(phase=self.phase, source=self.request.source,
                    initial=self.request.thrust, target=self.end, command=self.last,
                    frame=self.frame,
                    elapsed_s=self.elapsed_ns/1e9, displacement_m=self.displacement_m,
                    confirmed_ns=self.request.confirmed_ns, sample_ns=self.request.sample_ns,
                    start_ns=self.start_ns)
