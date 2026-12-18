"""Visual yaw after measured absolute target arrival; reuse the live sender."""
import math
from controller.offboard_state_machine import OffboardPhase
from controller.visual_yaw_hover import HOLD_TRACKING_LIMIT_M, TAKEOVER_TIMEOUT_S
from state.vehicle_state import Vector3
from state.yaw_state import world_to_local_yaw, yaw_error
from vision.yaw_alignment_preview import VisualYawPreview

VISION_WAIT_NS = 10_000_000_000


class VisualYawAtTarget:
    """No authority to arm, change mode, restart TX or replace target XYZ."""

    def __init__(self, navigator, now_ns, params, *, tag_id, control_duration_s):
        if type(tag_id) is not int or tag_id < 0:
            raise ValueError("Invalid tag")
        if not math.isfinite(control_duration_s) or not 0 < control_duration_s <= 30:
            raise ValueError("Invalid trial duration")
        if not (navigator.completed and navigator.yaw_aligned
                and navigator.fsm.phase == OffboardPhase.HOLD
                and navigator.streamer.running and not navigator.streamer.failed):
            raise RuntimeError("Measured target arrival required")
        self.streamer = navigator.streamer
        self.transform = navigator.transform
        self.guard = navigator.target_guard
        self.anchor = Vector3(*navigator.target.as_tuple())
        self.local_anchor = self.transform.world_to_local_position(self.anchor)
        self.yaw_world_rad = navigator.target_yaw_world
        last = navigator.last_sent_setpoint
        if (last is None or math.dist(last[0].as_tuple(), self.local_anchor.as_tuple()) > 1e-6
                or abs(yaw_error(last[1], world_to_local_yaw(
                    self.transform, self.yaw_world_rad))) > 1e-6):
            raise RuntimeError("Final setpoint not established")
        self.params = params
        self.tag_id = tag_id
        self.arrival_ns = now_ns
        self.duration_ns = round(control_duration_s * 1e9)
        self.active_ns = None
        self.hold_ns = None
        self.continuity = None
        self.reason = ""
        self.preview = VisualYawPreview(math.degrees(self.yaw_world_rad), params)
        self.ended = False

    @property
    def phase(self):
        if self.ended:
            return "ENDED"
        if self.hold_ns is not None:
            return "TAKEOVER_HOLD"
        if self.active_ns is not None:
            return "VISUAL_YAW"
        return "WAIT_VISUAL_TARGET"

    def _hold(self, now_ns, reason):
        if self.hold_ns is None:
            self.hold_ns = now_ns
            self.reason = reason
            self.preview.pause(reason)

    def stop(self, reason):
        self.reason = reason
        self.ended = True
        self.streamer.stop()
        return False

    def update(self, sample, obs):
        if self.ended:
            return False
        now = sample.now_ns
        # Mode exit has priority. No further setpoint after observed exit.
        if sample.ready is True and sample.mode is not None and sample.mode != 6:
            return self.stop("MODE_EXIT")
        if not (sample.ready is True and sample.armed is True and sample.airborne is True
                and sample.position.is_finite() and math.isfinite(sample.yaw_world_rad)
                and sample.mode == 6 and self.guard.check_target(sample.position).accepted
                and self.streamer.running and not self.streamer.failed
                and now >= self.arrival_ns):
            return self.stop("STATE_NOT_READY")
        if math.dist(sample.position.as_tuple(), self.anchor.as_tuple()) > HOLD_TRACKING_LIMIT_M:
            self._hold(now, "POSITION_TRACKING_DEVIATION_TAKEOVER")
        fresh = (obs.connected and obs.sample is not None
                 and obs.sample.tag_id == self.tag_id and obs.receipt_ns is not None
                 and obs.receipt_ns >= self.arrival_ns
                 and 0 <= now - obs.receipt_ns <= self.params.max_age_ms * 1e6
                 and -180 < obs.sample.yaw_error_deg < 180)
        if self.hold_ns is None:
            if self.active_ns is None:
                if now - self.arrival_ns >= VISION_WAIT_NS:
                    self._hold(now, "VISION_WAIT_TIMEOUT_TAKEOVER")
                elif fresh and now >= self.streamer.next_send_ns:
                    self.active_ns = now
                    self.continuity = obs.continuity
            elif (not fresh or obs.continuity != self.continuity):
                self._hold(now, "VISION_LOST_TAKEOVER")
            elif now - self.active_ns >= self.duration_ns:
                self._hold(now, "TRIAL_DURATION_TAKEOVER")
        if self.hold_ns is not None and now - self.hold_ns >= round(TAKEOVER_TIMEOUT_S * 1e9):
            return self.stop("TAKEOVER_TIMEOUT")

        candidate = self.yaw_world_rad
        if self.active_ns is not None and self.hold_ns is None and now >= self.streamer.next_send_ns:
            result = self.preview.update(valid=True, error_deg=obs.sample.yaw_error_deg,
                                         receipt_ns=obs.receipt_ns, now_ns=now)
            if result["reason"] not in ("PRIMED_NO_INTEGRATION", "UPDATING",
                                        "DEADBAND", "OFFSET_LIMIT", "DUPLICATE_SAMPLE"):
                self._hold(now, "VISION_CALCULATION_INVALID_TAKEOVER")
            else:
                candidate = math.radians(result["relative_target_yaw_deg"])

        sent = self.streamer.tick(self.local_anchor, now_ns=now,
                                  yaw=world_to_local_yaw(self.transform, candidate))
        if self.streamer.failed:
            return self.stop(self.streamer.reason)
        if sent:
            self.yaw_world_rad = candidate
        return sent
