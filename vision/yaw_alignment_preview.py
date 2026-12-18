"""Pure visual yaw calculation for offline rehearsal only.

All angles are in degrees in the mission's WORLD_FLU relative convention.
No position changes, transport or live flight authority. Receipt and tick
timestamps must share a local monotonic clock, not the board's stamp_ns.
"""
from dataclasses import asdict, dataclass
import math


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Expected a finite numeric yaw parameter")
    return float(value)


def wrap_deg(angle):
    return (number(angle) + 180.0) % 360.0 - 180.0


def clamp(value, limit):
    return max(-limit, min(limit, value))


@dataclass(frozen=True)
class VisualYawParameters:
    sign: int
    gain_per_s: float
    filter_tau_s: float
    deadband_deg: float
    max_rate_deg_s: float
    max_offset_deg: float
    max_age_ms: float = 200.0

    def __post_init__(self):
        if type(self.sign) is not int or self.sign not in (-1, 1):
            raise ValueError("Explicit visual yaw sign +1 or -1 required")
        fields = (self.gain_per_s, self.filter_tau_s, self.deadband_deg,
                  self.max_rate_deg_s, self.max_offset_deg, self.max_age_ms)
        if not all(number(v) >= 0 for v in fields):
            raise ValueError("Negative visual yaw parameter")
        if (self.gain_per_s <= 0 or self.max_rate_deg_s <= 0
                or not 0 < self.max_offset_deg < 180
                or not 0 <= self.deadband_deg < 180 or self.max_age_ms <= 0):
            raise ValueError("Invalid visual yaw parameter")


class VisualYawPreview:
    """Integrate bounded correction on fresh observations, not on arrival.

    Offsets are unwrapped scalar corrections around an immutable nominal
    relative heading. Wrapped angles are only used for heading/error math.
    A loss of data freezes the offset and re-primes time/filter state.
    """
    def __init__(self, nominal_deg, params):
        self.nominal_deg = wrap_deg(nominal_deg)
        self.params = params
        self.offset_deg = 0.0
        self.raw_error_deg = None
        self.filtered_error_deg = None
        self.last_sample_ns = None
        self._last_update_ns = None
        self._last_tick_ns = None
        self.reason = "WAITING_SAMPLE"

    def snapshot(self):
        return dict(nominal_relative_yaw_deg=self.nominal_deg,
                    relative_target_yaw_deg=wrap_deg(self.nominal_deg + self.offset_deg),
                    offset_deg=self.offset_deg, raw_error_deg=self.raw_error_deg,
                    filtered_error_deg=self.filtered_error_deg,
                    saturated=abs(self.offset_deg) >= self.params.max_offset_deg,
                    reason=self.reason, parameters=asdict(self.params),
                    flight_commands_enabled=False)

    def pause(self, reason):
        """Freeze the accumulated correction and discard timing/filter state."""
        self.raw_error_deg = self.filtered_error_deg = self._last_update_ns = None
        self.reason = reason
        return self.snapshot()

    def update(self, *, valid, error_deg, receipt_ns, now_ns):
        if (type(valid) is not bool or type(receipt_ns) is not int or type(now_ns) is not int
                or receipt_ns < 0 or now_ns < 0):
            raise ValueError("Invalid sample metadata")
        if self._last_tick_ns is not None and now_ns < self._last_tick_ns:
            return self.pause("NON_MONOTONIC_TICK")
        self._last_tick_ns = now_ns
        max_age_ns = self.params.max_age_ms * 1e6
        if not 0 <= now_ns - receipt_ns <= max_age_ns:
            return self.pause("STALE_OR_FUTURE_SAMPLE")
        if self.last_sample_ns is not None and receipt_ns < self.last_sample_ns:
            return self.pause("OUT_OF_ORDER_SAMPLE")
        duplicate = receipt_ns == self.last_sample_ns
        if not duplicate:
            self.last_sample_ns = receipt_ns
        if not valid:
            return self.pause("INVALID_SAMPLE")
        try:
            error = number(error_deg)
        except (ValueError, TypeError, OverflowError):
            return self.pause("INVALID_ERROR")
        if not -180 < error < 180:  # exact 180 has no unique signed shortest arc
            return self.pause("ERROR_OUT_OF_RANGE_OR_AMBIGUOUS")
        if duplicate:
            self.reason = "DUPLICATE_SAMPLE"
            return self.snapshot()
        self.raw_error_deg = error
        signed = wrap_deg(self.params.sign * error)
        dt = None if self._last_update_ns is None else (now_ns - self._last_update_ns) / 1e9
        self._last_update_ns = now_ns
        if dt is None or dt <= 0 or dt * 1000 > self.params.max_age_ms:
            self.filtered_error_deg = signed
            self.reason = "PRIMED_NO_INTEGRATION"
            return self.snapshot()
        tau = self.params.filter_tau_s
        alpha = 1.0 if tau == 0 else -math.expm1(-dt / tau)
        self.filtered_error_deg = wrap_deg(
            self.filtered_error_deg + alpha * wrap_deg(signed - self.filtered_error_deg))
        p = self.params
        residual = self.filtered_error_deg
        effective = 0.0 if abs(residual) <= p.deadband_deg else residual
        # The clamped offset is the only accumulator: no hidden windup.
        step = clamp(-p.gain_per_s * effective * dt, p.max_rate_deg_s * dt)
        self.offset_deg = clamp(self.offset_deg + step, p.max_offset_deg)
        self.reason = "DEADBAND" if effective == 0 else (
            "OFFSET_LIMIT" if abs(self.offset_deg) >= p.max_offset_deg else "UPDATING")
        return self.snapshot()


def direction_hint(before, after):
    """Advisory comparison of manually recorded, disarmed snapshots only.

    Does not attest calibration, choose a flight setting or enable a controller.
    """
    keys = ("world_deg", "px4_deg", "visual_error_deg")
    delta = {k: wrap_deg(number(after[k]) - number(before[k])) for k in keys}
    w, p, v = (delta[k] for k in keys)
    # Reject small/ambiguous motions and large magnitude discrepancies.
    tolerance = max(2.0, 0.25 * abs(w))
    if not 2.0 <= abs(w) <= 170.0:
        reason="WORLD_ROTATION_OUTSIDE_2_TO_170_DEG"
    elif abs(p)>170 or abs(v)>170:
        reason="AMBIGUOUS_NEAR_180_DEG"
    elif w*p >= 0:
        reason="WORLD_PX4_SIGN_MISMATCH"
    elif abs(v)<2 or abs(abs(p)-abs(w))>tolerance or abs(abs(v)-abs(w))>tolerance:
        reason="ANGLE_MAGNITUDES_MISMATCH"
    else:
        reason="MANUAL_DIRECTION_HINT"
    return dict(deltas_deg=delta, suggested_sign=(1 if w*v > 0 else -1) if reason=="MANUAL_DIRECTION_HINT" else None,
                reason=reason,
                flight_commands_enabled=False)
