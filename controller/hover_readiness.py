"""Stable-hover readiness detector."""

import math

from controller.flight_feedback import hover_mode_allowed
from state.vehicle_state import Vector3


class HoverReadiness:

    def __init__(
        self,
        dwell_s=2.0,
        max_speed_mps=0.05,
        max_displacement_m=0.05,
        max_gap_ms=100.0,
        *,
        max_age_ms=None,
        handover_max_age_ms=None,
        allow_takeoff=False,
        position_rejection_reason="POSITION_OUT_OF_BOUNDS",
    ):
        values = (
            dwell_s,
            max_speed_mps,
            max_displacement_m,
            max_gap_ms,
        )

        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError("Invalid hover readiness limits")
        if max_age_ms is None:
            max_age_ms = max_gap_ms
        if not 0 < max_age_ms <= max_gap_ms:
            raise ValueError("Hover sample age must be positive and within the gap limit")
        if handover_max_age_ms is None:
            handover_max_age_ms = max_age_ms
        if not math.isfinite(handover_max_age_ms) or handover_max_age_ms <= 0:
            raise ValueError("Invalid handover sample age")

        self.dwell_ns = int(dwell_s * 1e9)
        self.max_speed_mps = max_speed_mps
        self.max_displacement_m = max_displacement_m
        self.max_gap_ns = int(max_gap_ms * 1e6)
        self.max_age_ns = int(max_age_ms * 1e6)
        self.handover_max_age_ns = int(handover_max_age_ms * 1e6)

        self.position_rejection_reason = position_rejection_reason
        self.allow_takeoff = allow_takeoff
        self.last_rejection = "NONE"
        self.reset()

    def reject(self, reason):
        self.reset()
        self.last_rejection = reason
        return False

    def reset(self):

        self.anchor = None
        self.hover_mode = None
        self.first_sample_ns = None
        self.last_sample_ns = None

        self.stable = False
        self.stable_time_s = 0.0

    def update(
        self,
        state,
        feedback,
        safety_result,
        position_check,
        *,
        now_ns,
        handover: bool = False,
        waiting_offboard: bool = False,
    ):
        # Only an already stable hover can be confirmed on the one
        # poll that first reports Offboard. Recheck motion and sample age on
        # that same poll. Offboard samples may never establish initial dwell.
        if type(handover) is not bool or type(waiting_offboard) is not bool:
            return self.reject("INVALID_HANDOVER_FLAG")
        if handover and not self.stable:
            return self.reject("HANDOVER_BEFORE_STABLE_HOVER")
        mode_ok = (feedback.main_mode == 6 if handover else
                   hover_mode_allowed(feedback, allow_takeoff=self.allow_takeoff))
        eligible = (
            feedback.armed is True
            and feedback.airborne is True
            and feedback.offboard is handover
            and mode_ok
            and feedback.heartbeat_fresh
            and feedback.landed_state_fresh
            and safety_result.ready is True
            and position_check.accepted is True
        )

        if not eligible:
            reasons = []

            if feedback.armed is not True:
                reasons.append("NOT_ARMED")

            if feedback.airborne is not True:
                reasons.append("NOT_AIRBORNE")

            if not mode_ok:
                reasons.append("NOT_OFFBOARD_MODE" if handover else "NOT_POSITION_MODE")

            if feedback.offboard is not handover:
                reasons.append("OFFBOARD_STATE")

            if not feedback.heartbeat_fresh:
                reasons.append("HEARTBEAT_STALE")

            if not feedback.landed_state_fresh:
                reasons.append("LANDED_STATE_STALE")

            if safety_result.ready is not True:
                reasons.append("SAFETY_NOT_READY")

            if position_check.accepted is not True:
                reasons.append(self.position_rejection_reason)

            return self.reject("|".join(reasons))

        if not handover and self.hover_mode != feedback.main_mode:
            # Never carry dwell between Position and Takeoff.
            self.reset()
            self.hover_mode = feedback.main_mode
        position = state.world.position
        velocity = state.world.velocity
        sample_ns = state.world.timestamp.receive_time_ns
        # Keep a qualified hover across polls until the handover age expires.
        # New samples must still satisfy the independent inter-sample gap below.
        max_age_ns = (self.handover_max_age_ns if self.stable and (waiting_offboard or handover)
                      else self.max_age_ns)
        reset_age_ns = max(self.max_gap_ns, max_age_ns)

        if (
            sample_ns is None
            or sample_ns > now_ns
            or now_ns - sample_ns > reset_age_ns
            or not position.is_finite()
            or not velocity.is_finite()
            or velocity.norm() > self.max_speed_mps
        ):
            if sample_ns is None:
                return self.reject("SAMPLE_MISSING")

            if sample_ns > now_ns:
                return self.reject("SAMPLE_TIME_INVALID")

            if now_ns - sample_ns > reset_age_ns:
                return self.reject("SAMPLE_STALE")

            if not position.is_finite():
                return self.reject("POSITION_INVALID")

            if not velocity.is_finite():
                return self.reject("VELOCITY_INVALID")

            return self.reject(
                f"SPEED_HIGH:{velocity.norm():.4f}m/s"
            )

        # A brief receive delay can suspend the prompt without discarding
        # dwell. Only a fresh position sample may restore readiness. Longer
        # delays still reset the anchor via the gap checks above and below.
        if now_ns - sample_ns > max_age_ns:
            self.stable = False
            self.last_rejection = "SAMPLE_STALE"
            return False

        if self.last_sample_ns is not None:

            gap = sample_ns - self.last_sample_ns

            if gap == 0 and not handover:
                return self.stable

            if gap < 0 or gap > self.max_gap_ns:
                return self.reject(
                    f"SAMPLE_GAP:{gap / 1e6:.2f}ms"
                )

        if self.anchor is None:

            self.anchor = Vector3(*position.as_tuple())
            self.first_sample_ns = sample_ns

        displacement = math.dist(
            position.as_tuple(),
            self.anchor.as_tuple(),
        )

        if displacement > self.max_displacement_m:
            return self.reject(
                f"DISPLACEMENT_HIGH:{displacement:.4f}m"
            )

        self.last_sample_ns = sample_ns
        self.last_rejection = "NONE"

        elapsed_ns = sample_ns - self.first_sample_ns

        self.stable_time_s = elapsed_ns / 1e9
        self.stable = elapsed_ns >= self.dwell_ns

        return self.stable
