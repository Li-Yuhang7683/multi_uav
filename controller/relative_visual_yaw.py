"""Opt-in vision correction for a measured final relative waypoint.

The optional camera translation uses the same activation and fault latch as
Yaw. The navigator retains ownership of reference slew, FSM and transport.
"""
import math
from dataclasses import dataclass

from controller.final_arrival import ready_for_vision
from controller.visual_yaw_hover import HOLD_TRACKING_LIMIT_M, TAKEOVER_TIMEOUT_S
from controller.visual_yaw_limit import MonitoredVisualYaw, NO_PROGRESS_NS
from formation.relative_tolerance import within_limit
from localization.models import finite_number
from state.yaw_state import wrap_angle
from vision.yaw_alignment_preview import VisualYawParameters, wrap_deg

# Defaults for the two independent clocks, unrelated to individual frame age.
VISION_WAIT_S = 60
VISION_WAIT_NS = VISION_WAIT_S * 1_000_000_000
VISION_DURATION_S = 15
VISUAL_TRIM_AXES = ("tag_x", "tag_y", "tag_z", "tag_yaw")
RECOVERY_MIN_FRAMES = 3
RECOVERY_STABLE_NS = 500_000_000
# Only temporary loss of the stream or timing continuity can be re-acquired.
# Rejecting a measurement for identity, geometry or control authority remains
# a different event from losing the measurement.
STREAM_LOSS = frozenset({
    "INVALID_TARGET", "WAITING_TARGET", "NOT_CONNECTED", "DISCONNECTED", "RECONNECTED",
    "STALE_TARGET", "STALE_CAPTURE", "STALE_BACKLOG", "RECEIPT_GAP",
})


@dataclass
class VisualRecovery:
    """Count distinct observations, never polls of a cached image."""
    since_ns: int
    cause: str
    issue: str = ""
    frames: int = 0
    stable_ns: int = 0
    first_ns: int = 0
    last_ns: int = 0
    continuity: int | None = None
    frame_id: int = -1
    stamp_ns: int = -1

    def reject(self, issue):
        self.issue = issue
        self.frames = self.stable_ns = 0

    def observe(self, observation, max_gap_ns):
        t = observation.receipt_ns
        sample = observation.sample
        if t <= self.since_ns:
            self.reject("WAIT_NEW_FRAME")
            return False
        if observation.continuity != self.continuity:
            self.reject("WAIT_NEW_FRAME")
        elif t == self.last_ns:
            return self.ready
        elif (t < self.last_ns or sample.frame_id <= self.frame_id
              or sample.stamp_ns <= self.stamp_ns):
            self.reject("NON_MONOTONIC_SOURCE_STAMP")
            return False
        elif t - self.last_ns > max_gap_ns:
            self.reject("RECEIPT_GAP")
        if not self.frames:
            self.first_ns = t
        self.last_ns = t
        self.continuity = observation.continuity
        self.frame_id, self.stamp_ns = sample.frame_id, sample.stamp_ns
        self.frames += 1
        self.stable_ns = t - self.first_ns
        self.issue = "STABILIZING"
        return self.ready

    @property
    def ready(self):
        return self.frames >= RECOVERY_MIN_FRAMES and self.stable_ns >= RECOVERY_STABLE_NS

    def snapshot(self, now_ns):
        return dict(cause=self.cause, issue=self.issue, frames=self.frames,
                    minimum_frames=RECOVERY_MIN_FRAMES, stable_s=self.stable_ns/1e9,
                    required_s=RECOVERY_STABLE_NS/1e9, elapsed_s=(now_ns-self.since_ns)/1e9)


def visual_timing_ns(wait_s, duration_s):
    """Use identical validation at plan save and when creating the controller."""
    if not finite_number(wait_s) or wait_s < 1e-9 or not math.isfinite(wait_s * 1e9):
        raise ValueError("等待 Tag 的时间须为正数，单位为秒")
    if not finite_number(duration_s) or duration_s < 1e-9 or not math.isfinite(duration_s * 1e9):
        raise ValueError("视觉闭环持续时间须为有限正数，且能换算为至少 1 纳秒")
    return round(wait_s * 1e9), round(duration_s * 1e9)


@dataclass(frozen=True)
class VisualTrim:
    """A single change to a board reading target, in mm or degrees."""
    index: int
    phase: str
    axis: str
    delta: float

    def __post_init__(self):
        if (type(self.index) is not int or self.index < 0 or self.phase != "VISUAL_YAW"
                or self.axis not in VISUAL_TRIM_AXES
                or type(self.delta) not in (int, float)
                or abs(self.delta) not in ((.1,.5,1.) if self.axis == "tag_yaw" else (1,5,10))):
            raise ValueError("视觉读数微调的阶段、轴或步长无效")


def corrected_world_yaw(nominal_world_rad, offset_deg):
    """The nominal heading already includes the leader's current heading."""
    return wrap_angle(nominal_world_rad + math.radians(offset_deg))


def takeover_remaining_ns(start_ns, now_ns, timeout_s=TAKEOVER_TIMEOUT_S):
    """Use the same bounded manual takeover window in the runner and rehearsal."""
    return max(0, start_ns + round(timeout_s * 1e9) - now_ns)


class RelativeVisualYawTrial:
    def __init__(self, params, *, tag_id, duration_s, wait_s=VISION_WAIT_S, position=None,
                 yaw_enabled=True, yaw_target_deg=0., tracking_limit_m=HOLD_TRACKING_LIMIT_M,
                 takeover_timeout_s=TAKEOVER_TIMEOUT_S, yaw_no_progress_s=NO_PROGRESS_NS/1e9,
                 integration_gap_ms=None, recover_stream_loss=False, limit_wait=True, limit_duration=True):
        if not isinstance(params, VisualYawParameters):
            raise ValueError("Expected validated vision parameters")
        if type(tag_id) is not int or tag_id < 0:
            raise ValueError("Invalid expected Tag ID")
        self.wait_ns, self.duration_ns = visual_timing_ns(wait_s, duration_s)
        if any(type(v) is not bool for v in (recover_stream_loss, limit_wait, limit_duration)):
            raise ValueError("Invalid visual timing policy")
        self.recover_stream_loss = recover_stream_loss
        if not limit_wait:
            self.wait_ns = None
        if not limit_duration:
            self.duration_ns = None
        self.params = params
        self.tracking_limit_m = tracking_limit_m
        self.takeover_timeout_s = takeover_timeout_s
        self.no_progress_ns = round(yaw_no_progress_s*1e9)
        self.integration_gap_ms = params.max_age_ms if integration_gap_ms is None else integration_gap_ms
        self.position = position
        if type(yaw_enabled) is not bool or (not yaw_enabled and position is None):
            raise ValueError("Expected an active visual channel")
        self.yaw_enabled = yaw_enabled
        self.initial_yaw_target = wrap_deg(yaw_target_deg)
        self.initial_position_target = position.config["target_mm"] if position else None
        self.tag_id = tag_id
        self.reset_for_next()

    def reset_for_next(self):
        # Called only when the operator actually advances the active waypoint.
        self.phase = "WAIT_FINAL_ARRIVAL"
        self.reason = ""
        self.arrived_ns = None
        self.capture_not_before_ns = None
        self.active_ns = None
        self.recovery = None
        self.paused_ns = 0
        self.hold_ns = None
        self.takeover_detail = ""
        self.continuity = None
        self.error_deg = None
        self.age_ms = None
        self.yaw_target_deg = self.initial_yaw_target
        if self.position is not None:
            self.position.config["target_mm"] = self.initial_position_target
            self.position.reset()
        self.preview = MonitoredVisualYaw(0.0, self.params, no_progress_ns=self.no_progress_ns,
                                          integration_gap_ms=self.integration_gap_ms)
        self._trim_receipt = None

    def trim_reading(self, trim, observation):
        """Control thread only, after fault checks and a successful transmission.

        Changes apply to the next distinct frame. Preserve accumulated offsets,
        continuity and all deadlines. Never clear an active saturation watch.
        """
        if self.phase != "VISUAL_YAW" or not isinstance(trim, VisualTrim):
            return False
        sample = observation.sample
        if sample is None or self.preview.limit is not None:
            return False
        if trim.axis == "tag_yaw":
            if not self.yaw_enabled:
                return False
            goal = wrap_deg(self.yaw_target_deg + trim.delta)
            if abs(wrap_deg(sample.yaw_error_deg-goal)) == 180:
                return False
            self.yaw_target_deg = goal
            self.preview.pause("TARGET_CHANGED")
        else:
            p = self.position
            i = VISUAL_TRIM_AXES.index(trim.axis)
            if p is None or not p.camera_axes[i] or p.saturated:
                return False
            target = list(p.config["target_mm"])
            target[i] += trim.delta
            if ((i == 2 and target[i] <= 0)
                    or p.enabled_error_norm(sample.tag_xyz_mm, target) > p.max_error_mm):
                return False
            p.config["target_mm"] = tuple(target)
            p.disturbed()
            p.target_mm = tuple(target)
            # A cached frame cannot prime a changed target.
            self._trim_receipt = observation.receipt_ns
        return True

    @property
    def offset_deg(self):
        return self.preview.offset_deg

    def target_yaw(self, nominal_world_rad):
        # A moving leader's yaw is already contained in the nominal reference.
        # Never integrate actual WORLD yaw or apply the PX4 conversion twice.
        return corrected_world_yaw(nominal_world_rad, self.offset_deg)

    def target_position(self, leader_yaw, nominal):
        if self.position is None or self.active_ns is None or self.takeover_required:
            return nominal
        return self.position.corrected_position(leader_yaw, nominal)

    @property
    def takeover_required(self):
        return self.phase == "TAKEOVER_HOLD"

    @property
    def correction_suspended(self):
        return self.takeover_required or self.recovery is not None

    def suspend_for_next(self):
        # Freeze current relative correction while waiting for NEXT. The new
        # waypoint's nominal heading will be approached by normal reference slew.
        if self.arrived_ns is not None and not self.correction_suspended:
            self.phase = "WAIT_NEXT_WAYPOINT"
            self.reason = "NEXT_WAYPOINT_ADDED"
            self.preview.pause(self.reason)
            if self.position is not None:
                self.position.freeze()

    def _hold(self, now_ns, reason, detail=""):
        if self.hold_ns is None:
            self.recovery = None
            self.phase = "TAKEOVER_HOLD"
            self.hold_ns = now_ns
            self.reason = reason
            # A fault can be detected between TX ticks. By the next CSV row
            # the receiver may already contain a healthy replacement frame.
            self.takeover_detail = detail or reason
            self.preview.pause(reason)
            if self.position is not None:
                self.position.freeze()

    def remaining_ns(self, now_ns):
        return takeover_remaining_ns(self.hold_ns, now_ns, self.takeover_timeout_s)

    def takeover_fault(self, now_ns):
        if self.hold_ns is not None and not self.remaining_ns(now_ns):
            return "VISUAL_TAKEOVER_TIMEOUT"
        return None

    def capture(self, *, takeover_timeout_s=TAKEOVER_TIMEOUT_S):
        """End visual corrections after the owner has latched mechanical capture."""
        self.recovery = None
        self.phase = "CAPTURED"
        # The post-capture thrust hold keeps its original independent deadline.
        self.takeover_timeout_s = takeover_timeout_s
        self.reason = "GRIP_CONFIRMED"
        self.preview.pause(self.reason)
        if self.position is not None:
            self.position.freeze()

    def request_takeover(self, now_ns, *, reason="OPERATOR_TAKEOVER"):
        """A manual abort uses the same latched hold and bounded RC window."""
        self._hold(now_ns, reason)

    def _measurement(self, observation, now_ns):
        """Apply the same identity, freshness and range checks during recovery."""
        issue = "WAITING_TARGET" if observation is None else ""
        residual = None
        if not issue and self.yaw_enabled:
            issue = observation.yaw_rejection(now_ns, self.params.max_age_ms, self.tag_id,
                                              not_before_ns=self.capture_not_before_ns)
            if not issue:
                raw = observation.sample.yaw_error_deg
                residual = wrap_deg(raw-self.yaw_target_deg) if self.yaw_target_deg else raw
                if abs(residual) == 180:
                    issue = "AMBIGUOUS_YAW_TARGET"
        if not issue and self.position is not None:
            issue = observation.position_rejection(now_ns, self.params.max_age_ms, self.tag_id,
                                                   not_before_ns=self.capture_not_before_ns)
            if not issue:
                p = self.position
                # A fine correction must not acquire a distant or misconfigured target.
                if p.enabled_error_norm(observation.sample.tag_xyz_mm, p.config["target_mm"]) > p.max_error_mm:
                    issue = "XYZ_OUT_OF_RANGE"
        self.error_deg = residual if not issue else None
        self.age_ms = observation.age_at_ms(now_ns) if observation is not None else None
        return issue

    def _stream_lost(self, now_ns, detail):
        if not self.recover_stream_loss or detail not in STREAM_LOSS:
            self._hold(now_ns, "VISION_LOST_TAKEOVER", detail)
            return
        if self.duration_remaining_ns(now_ns) == 0:
            self._hold(now_ns, "TRIAL_DURATION_TAKEOVER")
            return
        self.phase = "WAIT_VISUAL_RECOVERY"
        self.reason = "VISION_INTERRUPTED"
        self.takeover_detail = detail
        self.recovery = VisualRecovery(now_ns, detail, detail)
        self.capture_not_before_ns = now_ns
        self.error_deg = None
        # Preserve the last accepted body-frame offset and relative yaw. Discard
        # the filter and integration clocks so the outage contributes no step.
        self._trim_receipt = None
        self.preview.pause(self.reason)
        if self.position is not None:
            self.position.freeze()
            self.position.target_mm = self.position.config["target_mm"]

    def duration_remaining_ns(self, now_ns):
        if self.duration_ns is None or self.active_ns is None:
            return None
        end = self.recovery.since_ns if self.recovery is not None else now_ns
        return max(0, self.active_ns + self.paused_ns + self.duration_ns - end)

    def recover(self, observation, now_ns, *, qualified_ns, ready_to_send):
        """Resume only at a send tick. Do not integrate over the loss interval."""
        recovery = self.recovery
        if recovery is None:
            return False
        if qualified_ns is None:
            recovery.reject("WAIT_FINAL_ARRIVAL")
            self.error_deg = self.age_ms = None
            return False
        self.capture_not_before_ns = max(recovery.since_ns, qualified_ns)
        issue = self._measurement(observation, now_ns)
        if issue:
            recovery.reject(issue)
            return False
        gap_ns = self.integration_gap_ms * 1e6
        if now_ns - observation.receipt_ns > gap_ns:
            recovery.reject("WAIT_NEW_FRAME")
            return False
        if not recovery.observe(observation, gap_ns) or not ready_to_send:
            return False
        self.paused_ns += now_ns - recovery.since_ns
        self.recovery = None
        self.phase = "VISUAL_YAW"
        self.continuity = observation.continuity
        self.takeover_detail = ""
        self.reason = "VISION_RESUMED"
        # Prime both filters from this new frame without changing the retained
        # offsets or replenishing the allowed travel around the waypoint.
        if self.yaw_enabled:
            self.preview.update(valid=True, error_deg=self.error_deg,
                                receipt_ns=observation.receipt_ns, now_ns=now_ns)
            if self.preview.takeover_reason:
                self._hold(now_ns, self.preview.takeover_reason)
                return False
        if self.position is not None:
            self._update_position(observation, now_ns)
        return not self.takeover_required

    def _update_position(self, observation, now_ns):
        p = self.position
        p.update(observation.sample.tag_xyz_mm, p.config["target_mm"],
                 observation.receipt_ns, self.integration_gap_ms)
        if p.saturated and p.error_norm_mm > p.config["tolerance_mm"]:
            self._hold(now_ns, "XYZ_SATURATION_TAKEOVER")

    def check_takeover(self, *, tracking_error_m, observation, now_ns, edit_on_tick=False):
        """Check faults without integrating or starting vision. Faults precede edits."""
        if self.phase not in ("WAIT_VISUAL_TARGET", "VISUAL_YAW"):
            return False
        issue = self._measurement(observation, now_ns)
        fresh = not issue

        # This is a tracking-deviation check relative to the existing
        # transmitted reference, not an absolute XYZ fence.
        if not within_limit(tracking_error_m, self.tracking_limit_m):
            self._hold(now_ns, "POSITION_TRACKING_DEVIATION_TAKEOVER")
        elif self.phase == "WAIT_VISUAL_TARGET":
            self.reason = issue
            if self.wait_ns is not None and now_ns - self.arrived_ns >= self.wait_ns:
                self._hold(now_ns, "VISION_WAIT_TIMEOUT_TAKEOVER")
        elif not fresh or observation.continuity != self.continuity:
            self._stream_lost(now_ns, issue or observation.last_break_reason or "CONTINUITY_CHANGED")
        elif self.duration_remaining_ns(now_ns) == 0:
            self._hold(now_ns, "TRIAL_DURATION_TAKEOVER")
        elif ((self.preview.last_sample_ns is not None
               and observation.receipt_ns < self.preview.last_sample_ns)
              or (self.position is not None and self.position.last_ns is not None
                  and observation.receipt_ns < self.position.last_ns)):
            self._hold(now_ns, "VISION_CALCULATION_INVALID_TAKEOVER")
        elif edit_on_tick and self.yaw_enabled:
            candidate = self.preview.fault_before_suspend(
                error_deg=self.error_deg, receipt_ns=observation.receipt_ns, now_ns=now_ns)
            if candidate is not None:
                self.preview = candidate
                self._hold(now_ns, candidate.takeover_reason)
        return fresh

    def step(self, *, final_hold, within, tracking_error_m, observation, now_ns,
             qualified_ns=None):
        """The owner supplies current arrival evidence on each due tick.

        Requalification invalidates old Tag frames without extending the
        original wait deadline or resetting any takeover protection.
        """
        if self.correction_suspended:
            return self.takeover_fault(now_ns)
        if self.phase == "WAIT_NEXT_WAYPOINT":
            return None
        ready = ready_for_vision(within, qualified_ns, now_ns)
        if self.phase == "WAIT_FINAL_ARRIVAL":
            if not final_hold or not ready:
                return None
            self.arrived_ns = now_ns
            self.phase = "WAIT_VISUAL_TARGET"
        if not final_hold:
            self.check_takeover(tracking_error_m=tracking_error_m, observation=observation,
                                now_ns=now_ns, edit_on_tick=True)
            if not self.correction_suspended:
                self.suspend_for_next()
            return None
        if self.phase == "WAIT_VISUAL_TARGET" and ready:
            self.capture_not_before_ns = max(self.arrived_ns, qualified_ns)
        fresh = self.check_takeover(tracking_error_m=tracking_error_m,
                                    observation=observation, now_ns=now_ns)
        if self.phase == "WAIT_VISUAL_TARGET" and fresh and ready:
            self.active_ns = now_ns
            self.continuity = observation.continuity
            self.phase = "VISUAL_YAW"
        if self.phase == "VISUAL_YAW" and self.yaw_enabled:
            result = self.preview.update(valid=True,error_deg=self.error_deg,
                receipt_ns=observation.receipt_ns,now_ns=now_ns)
            if self.preview.takeover_reason:
                self._hold(now_ns, self.preview.takeover_reason)
            elif result["reason"] != "DUPLICATE_SAMPLE":
                self.reason = result["reason"]
        if (self.phase == "VISUAL_YAW" and self.position is not None
                and observation.receipt_ns != self._trim_receipt):
            self._update_position(observation, now_ns)
        return None
