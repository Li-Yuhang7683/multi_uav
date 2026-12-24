"""Synthetic camera projection for offline controller tests only."""
import math

from collections import deque
from dataclasses import replace

from controller.final_arrival import ready_for_vision
from controller.relative_visual_yaw import corrected_world_yaw
from controller.visual_yaw_limit import MonitoredVisualYaw
from formation.relative_task import HOLD
from formation.relative_tolerance import within_limit
from state.yaw_state import yaw_error
from vision.frame_timing import FrameTiming, timing_issue
from vision.position_alignment import CameraAxes, PositionAlignment, ZERO
from vision.target_stream import VisionObservation, VisionTarget
from vision.yaw_alignment_preview import VisualYawParameters, wrap_deg


class SyntheticCamera(CameraAxes):
    def tag(self, leader, child):
        f, l, u = leader.to_relative(child.position_m).as_tuple()
        xyz = (f*1000, l*1000, u*1000-self.config["tag_below_mm"])
        delta = tuple(x-t for x, t in zip(xyz, self.config["camera_offset_mm"]))
        return self.to_camera(delta)

    def sample(self, leader, child, nominal):
        # Automatic setpoint uses the uncorrected waypoint. Recomputing it
        # from the commanded offset would turn the bias into an infinite ramp.
        target = (self.tag(leader, nominal) if self.config["target_mode"] == "waypoint"
                  else tuple(self.config["target_mm"]))
        projected = self.tag(leader, child)
        measured = tuple(x+b for x, b in zip(projected, self.config["bias_mm"]))
        if (min(projected[2], measured[2], target[2]) <= 0
                or not all(map(math.isfinite, (*measured, *target)))):
            return None, None
        return measured, target


class VisualPositionPreview(PositionAlignment):
    camera_class = SyntheticCamera


ACTIVE = ("VISUAL_YAW", "VISUAL_POSITION", "VISUAL_COMBINED")


def visual_channels(config, point):
    """Held axes do not use synthetic visual feedback."""
    if point is None:
        return False, [False]*3
    pos = config["position"]
    axes = [pos["enabled"] and on and point[key] != HOLD
            for on, key in zip(pos["axes"], ("x", "y", "z"))]
    return config["enabled"] and point["yaw"] != HOLD, axes


class SyntheticVision:
    def __init__(self, config, delay_ms):
        self.config = config
        self.params = VisualYawParameters(**config["parameters"])
        self.delay_ns = round(delay_ms*1e6)
        self.reset_for_next(None)

    def reset_for_next(self, point):
        self.phase = "WAIT_FINAL_ARRIVAL"
        self.reason = ""
        self.issue = ""
        self.arrived_ns = self.active_ns = self.last_receipt_ns = None
        self.last_capture_ns = self.disturbed_ns = None
        self.error_deg = self.age_ms = None
        self.rx_age_ms = self.delivery_ms = None
        self.frames = deque()
        self.yaw_enabled, axes = visual_channels(self.config, point)
        self.preview = MonitoredVisualYaw(0., self.params)
        self.position = VisualPositionPreview(self.config["position"], axes) if any(axes) else None

    @property
    def offset_deg(self):
        return self.preview.offset_deg

    @property
    def takeover_required(self):
        return self.phase == "TAKEOVER_HOLD"

    def _freeze(self, phase, reason):
        if self.takeover_required:
            return
        self.phase = phase
        self.reason = reason
        self.frames.clear()
        self.preview.pause(reason)
        self.error_deg = None
        if self.position:
            self.position.freeze()

    def suspend_for_next(self):
        if self.arrived_ns is not None and not self.takeover_required:
            self._freeze("WAIT_NEXT_WAYPOINT", "NEXT_WAYPOINT_ADDED")

    def tag_lost(self):
        self.frames.clear()
        if self.phase in ACTIVE:
            self.issue = "TAG_MISSING"
            self._freeze("TAKEOVER_HOLD", "VISION_LOST_TAKEOVER")

    def disturbed(self, now_ns):
        self.disturbed_ns = now_ns
        if self.position:
            self.position.disturbed()

    def inject_expired(self, now_ns, age_ns):
        # Only rehearse an unusable delivery. User events cannot inject a
        # usable measurement or run either integrator between control ticks.
        timing = FrameTiming.simulated(now_ns - age_ns)
        issue = timing_issue(timing, now_ns, now_ns, self.params.max_age_ms)
        if issue != "STALE_CAPTURE" or self.phase not in (*ACTIVE, "WAIT_VISUAL_TARGET"):
            raise ValueError("仅可模拟超过帧龄上限的旧帧")
        self.age_ms = self.delivery_ms = timing.age_ms(now_ns)
        self.rx_age_ms = 0.
        self.issue = issue
        if self.phase in ACTIVE:
            self._freeze("TAKEOVER_HOLD", "VISION_LOST_TAKEOVER")
        else:
            self.reason = issue

    def check_tracking(self, error_m):
        if not within_limit(error_m, self.config["tracking_limit_m"]):
            self._freeze("TAKEOVER_HOLD", "POSITION_TRACKING_DEVIATION_TAKEOVER")

    def corrected(self, leader, nominal):
        position = (self.position.corrected(leader, nominal)
                    if self.position else nominal.position_m)
        yaw = (corrected_world_yaw(nominal.yaw_rad, self.offset_deg)
               if self.yaw_enabled else nominal.yaw_rad)
        return replace(nominal, position_m=position, yaw_rad=yaw)

    def _observe(self, leader, child, nominal, now_ns, visible):
        if not visible:
            self.frames.clear()
            return None, None, "TAG_MISSING"
        xyz, target = ZERO, None
        if self.position:
            xyz, target = self.position.camera.sample(leader, child, nominal)
            if xyz is None:
                self.frames.clear()
                return None, None, "NONPOSITIVE_DEPTH"
        # Model the board at capture time, independently of the controller.
        # The nominal yaw includes the leader. Equal turns cancel, and
        # error_deg is the raw camera reading at the nominal relative yaw.
        delta = math.degrees(yaw_error(child.yaw_rad, nominal.yaw_rad))
        error = (wrap_deg(self.config["error_deg"] + self.config["sensor_sign"]*delta)
                 if self.yaw_enabled else 0.)
        tag = VisionTarget(now_ns, now_ns, self.config["tag_id"], xyz, 0, error, error, False)
        # Pair each delayed observation with its own nominal geometry. A turn
        # after capture must not retroactively change the measured error.
        self.frames.append((tag, target))
        if now_ns-self.frames[0][0].stamp_ns < self.delay_ns:
            return None, None, "DELIVERY_PENDING"
        tag, target = self.frames.popleft()
        # Delivery can occur between simulation ticks. Evaluate the image
        # at its actual use tick, including both transit and local waiting.
        obs = VisionObservation(now_ns, True, tag, tag.stamp_ns+self.delay_ns, 1, "",
                                timing=FrameTiming.simulated(tag.stamp_ns))
        return obs, target, ""

    def step(self, *, leader, child, nominal, within, tracking_error_m, now_ns, visible,
             qualified_ns=None, edit_pending=False):
        if self.takeover_required or self.phase == "WAIT_NEXT_WAYPOINT":
            return
        if not self.yaw_enabled and not self.position:
            self.phase = "AXES_HELD" if self.config["position"]["enabled"] else "YAW_HELD"
            return
        ready = ready_for_vision(within, qualified_ns, now_ns)
        if self.arrived_ns is None:
            if not ready:
                return
            self.arrived_ns = now_ns
            self.phase = "WAIT_VISUAL_TARGET"
        self.check_tracking(tracking_error_m)
        if self.takeover_required:
            return
        if self.active_ns is None:
            if now_ns-self.arrived_ns >= self.config["wait_s"]*1e9:
                self._freeze("TAKEOVER_HOLD", "VISION_WAIT_TIMEOUT_TAKEOVER")
                return
            if edit_pending:
                # The old last point must not prime a new loop on its way out.
                return
            if not ready:
                # Requalification needs its own Tag frame. Do not restart
                # the original wait clock when the child drifts or goes stale.
                self.frames.clear()
                self.reason, self.issue, self.age_ms = "WAIT_WITHIN", "", None
                self.rx_age_ms = self.delivery_ms = None
                return
        obs, desired, reason = self._observe(leader, child, nominal, now_ns, visible)
        self.age_ms = obs.age_ms if obs else None
        self.rx_age_ms = obs.rx_age_ms if obs else None
        self.delivery_ms = ((obs.receipt_ns-obs.timing.earliest_ns)/1e6
                            if obs and obs.timing and obs.receipt_ns is not None else None)
        if obs is None:
            reason = reason or "TAG_MISSING"
        else:
            cutoff = max(self.arrived_ns, qualified_ns or self.arrived_ns)
            if self.yaw_enabled:
                reason = obs.yaw_rejection(now_ns, self.params.max_age_ms, self.config["tag_id"],
                                           not_before_ns=cutoff)
            else:
                reason = obs.rejection(now_ns, self.params.max_age_ms, not_before_ns=cutoff)
                if not reason and obs.sample.tag_id != self.config["tag_id"]:
                    reason = "WRONG_TAG"
        if obs is not None and not reason:
            if obs.continuity != 1:
                reason = "TAG_MISSING"
            elif self.last_capture_ns is not None and obs.timing.earliest_ns <= self.last_capture_ns:
                reason = "NON_MONOTONIC_SOURCE_STAMP"
            elif self.last_receipt_ns is not None and obs.receipt_ns < self.last_receipt_ns:
                reason = "OUT_OF_ORDER"
            elif self.position and (desired is None or len(obs.sample.tag_xyz_mm) != 3
                                    or not all(map(math.isfinite, (*obs.sample.tag_xyz_mm, *desired)))
                                    or min(obs.sample.tag_xyz_mm[2], desired[2]) <= 0):
                reason = "INVALID_POSITION"
        self.issue = reason
        if self.active_ns is None:
            if reason:
                self.reason = reason
                return
            self.active_ns = now_ns
            self.phase = ("VISUAL_COMBINED" if self.position and self.yaw_enabled else
                          "VISUAL_POSITION" if self.position else "VISUAL_YAW")
        if reason:
            self._freeze("TAKEOVER_HOLD", "VISION_LOST_TAKEOVER")
            return
        if now_ns-self.active_ns >= self.config["duration_s"]*1e9:
            self._freeze("TAKEOVER_HOLD", "TRIAL_DURATION_TAKEOVER")
            return
        if self.disturbed_ns is not None and obs.timing.earliest_ns <= self.disturbed_ns:
            self.reason = self.issue = "WAIT_POST_DISTURBANCE"
            self.preview.pause(self.reason)
            self.error_deg = None
            return
        if obs.receipt_ns == self.last_receipt_ns:
            return
        if edit_pending:
            # All observation, tracking and deadline checks above still apply.
            # Probe a possible Yaw fault without moving either integrator.
            if self.yaw_enabled:
                candidate = self.preview.fault_before_suspend(
                    error_deg=obs.sample.yaw_error_deg, receipt_ns=obs.receipt_ns, now_ns=now_ns)
                if candidate is not None:
                    self.preview = candidate
                    self._freeze("TAKEOVER_HOLD", candidate.takeover_reason)
            return
        self.disturbed_ns = None
        self.last_receipt_ns = obs.receipt_ns
        self.last_capture_ns = obs.timing.earliest_ns
        if self.yaw_enabled:
            self.error_deg = obs.sample.yaw_error_deg
            res = self.preview.update(valid=True, error_deg=self.error_deg,
                                      receipt_ns=obs.receipt_ns, now_ns=now_ns)
            self.reason = res["reason"]
            if self.preview.takeover_reason:
                self._freeze("TAKEOVER_HOLD", self.preview.takeover_reason)
                return
        if self.position:
            self.position.update(obs.sample.tag_xyz_mm, desired, self.last_capture_ns, self.params.max_age_ms)
            if not self.yaw_enabled:
                self.reason = self.position.status

    def snapshot(self, visible, now_ns):
        return dict(phase=self.phase, reason=self.reason, issue=self.issue, visible=visible,
                    yaw_enabled=self.yaw_enabled, offset_deg=self.offset_deg,
                    error_deg=self.error_deg, signed_error_deg=self.preview.signed_error_deg,
                    yaw_limit=self.preview.limit.snapshot() if self.preview.limit else None,
                    filtered_error_deg=self.preview.filtered_error_deg, age_ms=self.age_ms,
                    rx_age_ms=self.rx_age_ms, delivery_ms=self.delivery_ms,
                    active_s=(now_ns-self.active_ns)/1e9 if self.active_ns is not None else 0,
                    position=self.position.snapshot() if self.position else None)
