"""Opt-in vision correction for a measured final relative waypoint.

Only calculates a bounded relative WORLD_FLU yaw offset. The relative
navigator retains sole ownership of XYZ, reference slew, FSM and transport.
"""
import math

from controller.visual_yaw_hover import HOLD_TRACKING_LIMIT_M, TAKEOVER_TIMEOUT_S
from state.yaw_state import wrap_angle
from vision.yaw_alignment_preview import VisualYawParameters, VisualYawPreview

VISION_WAIT_NS = 10_000_000_000


class RelativeVisualYawTrial:
    def __init__(self, params, *, tag_id, duration_s):
        if not isinstance(params, VisualYawParameters):
            raise ValueError("Expected validated vision parameters")
        if type(tag_id) is not int or tag_id < 0:
            raise ValueError("Invalid expected Tag ID")
        if not math.isfinite(duration_s) or not 0 < duration_s <= 30:
            raise ValueError("Bounded trial duration required")
        self.params = params
        self.tag_id = tag_id
        self.duration_ns = round(duration_s * 1e9)
        self.reset_for_next()

    def reset_for_next(self):
        # Called only when the operator actually advances the active waypoint.
        self.phase = "WAIT_FINAL_ARRIVAL"
        self.reason = ""
        self.arrived_ns = None
        self.active_ns = None
        self.hold_ns = None
        self.continuity = None
        self.error_deg = None
        self.age_ms = None
        self.preview = VisualYawPreview(0.0, self.params)

    @property
    def offset_deg(self):
        return self.preview.offset_deg

    def target_yaw(self, nominal_world_rad):
        # A moving leader's yaw is already contained in the nominal reference.
        # Never integrate actual WORLD yaw or apply the PX4 conversion twice.
        return wrap_angle(nominal_world_rad + math.radians(self.offset_deg))

    @property
    def takeover_required(self):
        return self.phase == "TAKEOVER_HOLD"

    def suspend_for_next(self):
        # Freeze current relative correction while waiting for NEXT. The new
        # waypoint's nominal heading will be approached by normal reference slew.
        if self.arrived_ns is not None and not self.takeover_required:
            self.phase = "WAIT_NEXT_WAYPOINT"
            self.reason = "NEXT_WAYPOINT_ADDED"
            self.preview.pause(self.reason)

    def _hold(self, now_ns, reason):
        if self.hold_ns is None:
            self.phase = "TAKEOVER_HOLD"
            self.hold_ns = now_ns
            self.reason = reason
            self.preview.pause(reason)

    def step(self, *, final_hold, within, tracking_error_m, observation, now_ns):
        """One due setpoint tick. Returns a terminal fault reason or None."""
        if self.phase == "WAIT_NEXT_WAYPOINT":
            return None
        if self.phase == "WAIT_FINAL_ARRIVAL":
            if not final_hold or not within:
                return None
            self.arrived_ns = now_ns
            self.phase = "WAIT_VISUAL_TARGET"
        if not final_hold:
            # Defensive: no visual correction on a nonfinal active waypoint.
            self.suspend_for_next()
            return None
        fresh = (observation is not None and observation.connected
                 and observation.sample is not None
                 and observation.sample.tag_id == self.tag_id
                 and observation.receipt_ns is not None
                 and observation.receipt_ns >= self.arrived_ns
                 and 0 <= now_ns - observation.receipt_ns <= self.params.max_age_ms * 1e6
                 and -180 < observation.sample.yaw_error_deg < 180)
        self.error_deg = observation.sample.yaw_error_deg if fresh else None
        self.age_ms = ((now_ns - observation.receipt_ns)/1e6
                       if observation is not None and observation.receipt_ns is not None
                       else None)

        # This is a tracking-deviation check relative to the existing
        # transmitted reference, not an absolute XYZ fence.
        if (not math.isfinite(tracking_error_m)
                or tracking_error_m > HOLD_TRACKING_LIMIT_M):
            self._hold(now_ns, "POSITION_TRACKING_DEVIATION_TAKEOVER")
        if self.phase == "WAIT_VISUAL_TARGET":
            if now_ns - self.arrived_ns >= VISION_WAIT_NS:
                self._hold(now_ns, "VISION_WAIT_TIMEOUT_TAKEOVER")
            elif fresh and within:
                self.active_ns = now_ns
                self.continuity = observation.continuity
                self.phase = "VISUAL_YAW"
        if self.phase == "VISUAL_YAW":
            if not fresh or observation.continuity != self.continuity:
                self._hold(now_ns, "VISION_LOST_TAKEOVER")
            elif now_ns - self.active_ns >= self.duration_ns:
                self._hold(now_ns, "TRIAL_DURATION_TAKEOVER")
            else:
                result = self.preview.update(valid=True,error_deg=self.error_deg,
                    receipt_ns=observation.receipt_ns,now_ns=now_ns)
                if result["reason"] not in ("PRIMED_NO_INTEGRATION","UPDATING",
                                           "DEADBAND","OFFSET_LIMIT","DUPLICATE_SAMPLE"):
                    self._hold(now_ns, "VISION_CALCULATION_INVALID_TAKEOVER")
                elif result["reason"] != "DUPLICATE_SAMPLE":
                    self.reason = result["reason"]
        if (self.hold_ns is not None
                and now_ns-self.hold_ns >= round(TAKEOVER_TIMEOUT_S*1e9)):
            return "VISUAL_TAKEOVER_TIMEOUT"
        return None
