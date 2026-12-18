"""Single-aircraft visual-yaw hover candidate; never changes mode or arms.

The caller supplies validated vehicle feedback and an already-authorized
sender. Before Offboard it streams only the measured hover reference. At
observed handover the reference is captured once, within a continuity
tolerance, and its XYZ is immutable. Vision loss latches a yaw hold for
manual takeover rather than automatically re-enabling a new flight loop.
"""
from dataclasses import dataclass
import math
from controller.offboard_state_machine import OffboardInputs, OffboardPhase, OffboardStateMachine
from controller.setpoint_streamer import SetpointStreamer
from state.vehicle_state import Vector3
from state.yaw_state import world_to_local_yaw, yaw_error
from vision.yaw_alignment_preview import VisualYawPreview

ENTRY_DISPLACEMENT_M=0.10
ENTRY_YAW_ERROR_RAD=math.radians(10)
HOLD_TRACKING_LIMIT_M=0.20
TAKEOVER_TIMEOUT_S=10.0


@dataclass(frozen=True)
class HoverSample:
    now_ns: int
    position: Vector3
    yaw_world_rad: float
    mode: int | None
    armed: bool
    airborne: bool
    ready: bool


class VisualYawHoverSession:
    def __init__(self, transform, guard, sender, params, *, tag_id, control_duration_s):
        if type(tag_id) is not int or tag_id<0:
            raise ValueError("Invalid expected Tag ID")
        if not math.isfinite(control_duration_s) or not 0<control_duration_s<=30:
            raise ValueError("Expected bounded visual trial duration")
        self.transform=transform
        self.guard=guard
        self.params=params
        self.tag_id=tag_id
        self.control_duration_ns=round(control_duration_s*1e9)
        self.streamer=SetpointStreamer(sender)
        self.fsm=OffboardStateMachine(prestream_timeout_s=5,mode_timeout_s=10)
        self.anchor=None
        self.yaw_world_rad=None
        self.preview=None
        self.reason=""
        self.entered_ns=None
        self.hold_since_ns=None
        self.continuity=None

    @property
    def phase(self):
        if self.fsm.phase==OffboardPhase.ABORTED:
            return "ABORTED"
        if self.hold_since_ns is not None:
            return "TAKEOVER_HOLD"
        if self.entered_ns is not None:
            return "VISUAL_YAW"
        return self.fsm.phase.value

    def _valid(self,s):
        return (s.ready is True and s.armed is True and s.airborne is True
                and s.mode in (3,6) and s.position.is_finite()
                and math.isfinite(s.yaw_world_rad)
                and self.guard.check_target(s.position).accepted)

    def _vision_valid(self,obs,s):
        target=obs.sample
        return (obs.connected and target is not None and target.tag_id==self.tag_id
                and obs.receipt_ns is not None
                and 0<=s.now_ns-obs.receipt_ns<=self.params.max_age_ms*1e6
                and -180<target.yaw_error_deg<180)

    def stop(self,reason,now_ns):
        self.reason=reason
        self.streamer.stop()
        self.fsm.abort(reason,now_ns/1e9)

    def _latch_hold(self,s,reason):
        if self.hold_since_ns is None:
            self.reason=reason
            self.hold_since_ns=s.now_ns
            if self.preview is not None:
                self.preview.pause(reason)

    def start(self,s,obs,*,authorized):
        if (authorized is not True or s.mode!=3 or not self._valid(s)
                or not self._vision_valid(obs,s)):
            raise RuntimeError("Visual yaw start conditions not satisfied")
        self.anchor=Vector3(*s.position.as_tuple())
        self.yaw_world_rad=s.yaw_world_rad
        self.continuity=obs.continuity
        self.fsm.start(OffboardInputs(data_ready=True,flight_authorized=True,
                         armed=True,airborne=True),s.now_ns/1e9)
        self.streamer.start(s.now_ns)

    def update(self,s,obs):
        """Called by the exclusive flight-session loop. Never sends more
        than one setpoint per due tick, and never after a detected mode exit.
        """
        if self.fsm.phase in (OffboardPhase.IDLE,OffboardPhase.ABORTED):
            return False
        if self.entered_ns is not None and s.mode!=6:
            self.stop("MODE_EXIT",s.now_ns)
            return False
        if not self._valid(s):
            self.stop("STATE_NOT_READY",s.now_ns)
            return False
        drift=math.dist(s.position.as_tuple(),self.anchor.as_tuple())
        if self.entered_ns is None:
            if (drift>ENTRY_DISPLACEMENT_M
                    or abs(yaw_error(self.yaw_world_rad,s.yaw_world_rad))>ENTRY_YAW_ERROR_RAD):
                self.stop("HANDOVER_REFERENCE_DRIFT",s.now_ns)
                return False
            if not self._vision_valid(obs,s) or obs.continuity!=self.continuity:
                self.stop("VISION_NOT_CONTINUOUS_AT_HANDOVER",s.now_ns)
                return False
        elif drift>HOLD_TRACKING_LIMIT_M:
            self._latch_hold(s,"POSITION_TRACKING_DEVIATION_TAKEOVER")
        phase=self.fsm.update(OffboardInputs(data_ready=True,flight_authorized=True,
                    armed=True,airborne=True,offboard=s.mode==6,
                    prestream_confirmed=self.streamer.prestream_confirmed(s.now_ns),
                    tx_ok=not self.streamer.failed),s.now_ns/1e9)
        if phase==OffboardPhase.ABORTED:
            self.stop(self.fsm.reason,s.now_ns)
            return False
        if phase==OffboardPhase.HOLD and self.entered_ns is None:
            # Record latest measured pose when Offboard entry is observed.
            # Bounded continuity was checked above. Never change XYZ again.
            self.anchor=Vector3(*s.position.as_tuple())
            self.yaw_world_rad=s.yaw_world_rad
            self.entered_ns=s.now_ns
            # The shared pure calculator offsets a nominal angle; here the
            # angle is absolute WORLD_FLU, not the dual-aircraft relative yaw.
            self.preview=VisualYawPreview(math.degrees(s.yaw_world_rad),self.params)
        if self.entered_ns is not None:
            if not self._vision_valid(obs,s) or obs.continuity!=self.continuity:
                self._latch_hold(s,"VISION_LOST_TAKEOVER")
            elif s.now_ns-self.entered_ns>=self.control_duration_ns:
                self._latch_hold(s,"TRIAL_DURATION_TAKEOVER")
            if (self.hold_since_ns is not None
                    and s.now_ns-self.hold_since_ns>=round(TAKEOVER_TIMEOUT_S*1e9)):
                self.stop("TAKEOVER_TIMEOUT",s.now_ns)
                return False
        # Check mode and health on every poll; update vision only at the
        # original nonblocking send cadence. No extra sender or replay.
        candidate=self.yaw_world_rad
        if (self.preview is not None and self.hold_since_ns is None
                and s.now_ns>=self.streamer.next_send_ns
                and obs.receipt_ns>=self.entered_ns):
            result=self.preview.update(valid=True,error_deg=obs.sample.yaw_error_deg,
                                       receipt_ns=obs.receipt_ns,now_ns=s.now_ns)
            if result["reason"] not in ("PRIMED_NO_INTEGRATION","UPDATING",
                                        "DEADBAND","OFFSET_LIMIT","DUPLICATE_SAMPLE"):
                self._latch_hold(s,"VISION_CALCULATION_INVALID_TAKEOVER")
            else:
                candidate=math.radians(result["relative_target_yaw_deg"])
        local=self.transform.world_to_local_position(self.anchor)
        sent=self.streamer.tick(local,now_ns=s.now_ns,
                                yaw=world_to_local_yaw(self.transform,candidate))
        if self.streamer.failed:
            self.stop(self.streamer.reason,s.now_ns)
            return False
        if sent:
            self.yaw_world_rad=candidate
        return sent
