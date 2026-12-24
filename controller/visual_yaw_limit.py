"""Loss of yaw authority at the cumulative offset limit, shared by trials and UI."""
from copy import copy
from dataclasses import dataclass
import math

from vision.yaw_alignment_preview import VisualYawPreview


NO_PROGRESS_NS = 1_000_000_000
SATURATION_TAKEOVER = "YAW_SATURATION_TAKEOVER"


def _above(value_deg, bound_deg):
    # Radian-to-degree conversion and wrapping can turn 0.5 into
    # 0.5000000000000284. Ignore only floating-point roundoff in the monitor.
    return value_deg > bound_deg and not math.isclose(value_deg, bound_deg, rel_tol=0, abs_tol=1e-12)


@dataclass(frozen=True)
class YawLimitWindow:
    """Evidence from distinct, fresh frames since the last confirmed improvement."""
    offset_deg: float
    best_abs_error_deg: float
    raw_error_deg: float
    filtered_error_deg: float
    start_ns: int
    first_receipt_ns: int
    last_receipt_ns: int
    elapsed_ns: int = 0
    samples: int = 1
    required_ns: int = NO_PROGRESS_NS

    @property
    def tripped(self):
        return self.elapsed_ns >= self.required_ns

    def snapshot(self):
        return dict(no_progress_s=self.elapsed_ns / 1e9, required_s=self.required_ns / 1e9,
                    samples=self.samples, best_abs_error_deg=self.best_abs_error_deg,
                    raw_error_deg=self.raw_error_deg, filtered_error_deg=self.filtered_error_deg,
                    tripped=self.tripped)


class MonitoredVisualYaw(VisualYawPreview):
    """The existing calculator plus a latched fault for closed-loop use.

    Ground checks keep the pure calculator.
    The session owner handles the hold, mode exit and takeover deadline.
    """
    def __init__(self, nominal_deg, params, *, no_progress_ns=NO_PROGRESS_NS, integration_gap_ms=None):
        super().__init__(nominal_deg, params)
        self.no_progress_ns = no_progress_ns
        if integration_gap_ms is not None:
            self.integration_gap_ms = integration_gap_ms
        self.limit = None

    @property
    def takeover_reason(self):
        if self.reason == SATURATION_TAKEOVER:
            return self.reason
        if self.reason not in ("PRIMED_NO_INTEGRATION", "UPDATING", "DEADBAND",
                               "OFFSET_LIMIT", "DUPLICATE_SAMPLE"):
            return "VISION_CALCULATION_INVALID_TAKEOVER"
        return None

    def pause(self, reason):
        if self.limit is not None and self.limit.tripped:
            # Preserve the triggering measurement separately from the reset filter.
            reason = SATURATION_TAKEOVER
        else:
            self.limit = None
        return super().pause(reason)

    def fault_before_suspend(self, *, error_deg, receipt_ns, now_ns):
        """Inspect a due frame without adding a correction to a departing leg.

        The filter uses scalar state and immutable parameters and limit windows.
        Only a fault may replace the original monitor, preserving its evidence.
        """
        candidate = copy(self)
        candidate.update(valid=True, error_deg=error_deg, receipt_ns=receipt_ns, now_ns=now_ns)
        return candidate if candidate.takeover_reason else None

    def update(self, *, valid, error_deg, receipt_ns, now_ns):
        if self.limit is not None and self.limit.tripped:
            return self.snapshot()
        result = super().update(valid=valid, error_deg=error_deg,
                                receipt_ns=receipt_ns, now_ns=now_ns)
        if self.reason == "DUPLICATE_SAMPLE":
            return result
        # Rate limiting alone does not exhaust yaw authority. Both the filter
        # and the current measurement must still demand motion past the stop.
        if (self.reason != "OFFSET_LIMIT"
                or not _above(abs(self.signed_error_deg), self.params.deadband_deg)
                or not _above(abs(self.filtered_error_deg), self.params.deadband_deg)
                or self.offset_deg * self.signed_error_deg >= 0
                or self.offset_deg * self.filtered_error_deg >= 0):
            self.limit = None
            return result

        previous = self.limit
        magnitude = abs(self.raw_error_deg)
        if (previous is None or previous.offset_deg != self.offset_deg
                or receipt_ns - previous.last_receipt_ns > self.integration_gap_ms * 1e6):
            best = magnitude
        else:
            # Two consecutive measurements must beat the previous best.
            # A single low outlier, oscillation back to an old value, or a
            # filter settling on a constant input cannot buy more time.
            pair = max(abs(previous.raw_error_deg), magnitude)
            best = previous.best_abs_error_deg
            if not _above(best, pair):
                elapsed = min(now_ns - previous.start_ns, receipt_ns - previous.first_receipt_ns)
                self.limit = YawLimitWindow(self.offset_deg, best, self.raw_error_deg,
                    self.filtered_error_deg, previous.start_ns, previous.first_receipt_ns,
                    receipt_ns, elapsed, previous.samples + 1, self.no_progress_ns)
                if self.limit.tripped:
                    return self.pause(SATURATION_TAKEOVER)
                return result
            best = pair
        self.limit = YawLimitWindow(self.offset_deg, best, self.raw_error_deg,
                                    self.filtered_error_deg, now_ns, receipt_ns, receipt_ns,
                                    required_ns=self.no_progress_ns)
        return result
