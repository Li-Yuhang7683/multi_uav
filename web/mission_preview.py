"""Offline-only mission workspace for the WebUI prototype.

The same immutable plan and waypoint edit rules used by the navigator are
exercised without constructing a fleet, streamer, or flight session.
"""
from dataclasses import asdict, dataclass
import math
from threading import Lock
from formation.relative_task import MixedReviewPlan, HorizontalOffset, RelativeWaypoint
from formation.relative_sequence import MixedSequenceReview, MixedReviewStatus
from formation.relative_waypoint_edit import WaypointEdit, edit_next_waypoint
from vision.yaw_alignment_preview import VisualYawParameters, VisualYawPreview


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int,float)) or not math.isfinite(value):
        raise ValueError("Expected finite number")
    return float(value)


def point_from_dict(data):
    if not isinstance(data, dict):
        raise ValueError("Expected waypoint object")
    return RelativeWaypoint(*(number(data.get(k)) for k in
                              ("forward_m","left_m","up_m","relative_yaw_deg")))


@dataclass(frozen=True)
class PreviewLimits:
    speed_mps: float = .3
    yaw_rate_deg_s: float = 20
    xy_tolerance_m: float = .05
    z_tolerance_m: float = .03
    yaw_tolerance_deg: float = 5
    feedback_age_ms: float = 200

    def __post_init__(self):
        if (not all(number(v)>0 for v in asdict(self).values())
                or self.yaw_tolerance_deg > 180):
            raise ValueError("Invalid preview limits")


def default_plan():
    return MixedReviewPlan("body_5","body_4","WORLD_FLU",90,1.3,
                           HorizontalOffset(2,0),.5,())


def plan_from_dict(data):
    if not isinstance(data, dict) or not isinstance(data.get("waypoints"), list):
        raise ValueError("Invalid plan")
    roles = data.get("leader_vehicle_id"),data.get("follower_vehicle_id")
    if set(roles) != {"body_4","body_5"}:
        raise ValueError("Choose two distinct demo aircraft")
    horizontal=data.get("first_horizontal")
    if not isinstance(horizontal,dict):
        raise ValueError("Expected horizontal offset")
    return MixedReviewPlan(*roles,"WORLD_FLU",number(data.get("relative_yaw_deg")),
                           number(data.get("upper_height_m")),
                           HorizontalOffset(number(horizontal.get("forward_m")),
                                            number(horizontal.get("left_m"))),
                           number(data.get("lower_height_m")),
                           tuple(point_from_dict(p) for p in data["waypoints"]))


class MissionPreview:
    def __init__(self):
        self._lock=Lock()
        self.plan=default_plan()
        self.limits=PreviewLimits()
        self.revision=0
        self.started=False
        self.sequence=MixedSequenceReview(0)
        self.visual_yaw=None
        self._simulation_ns=0

    def _check_revision(self, revision):
        if type(revision) is not int or revision != self.revision:
            raise ValueError("STALE_PREVIEW_REVISION")

    def _snapshot(self):
        stage=self.sequence.active_stage
        can_edit=(self.visual_yaw is None and self.started and self.sequence.status in
                  (MixedReviewStatus.HOLDING,MixedReviewStatus.FINAL_HOLD)
                  and (stage=="DESCEND" or (stage or "").startswith("P")))
        return dict(mode="OFFLINE_REHEARSAL", flight_commands_enabled=False,
                    revision=self.revision, started=self.started,
                    plan=asdict(self.plan),limits=asdict(self.limits),
                    stage=stage,next_stage=self.sequence.next_stage,
                    status=self.sequence.status.value,
                    can_edit_next=can_edit,
                    can_confirm=self.visual_yaw is None and self.started and self.sequence.next_stage is not None,
                    can_simulate_arrival=self.visual_yaw is None and self.started and self.sequence.status is MixedReviewStatus.REVIEWING,
                    can_start_visual_yaw=self.visual_yaw is None and self.started and self.sequence.status is MixedReviewStatus.FINAL_HOLD,
                    visual_yaw=None if self.visual_yaw is None else self.visual_yaw.snapshot())

    def snapshot(self):
        with self._lock:
            return self._snapshot()

    def configure(self, revision, plan_data, limits_data):
        with self._lock:
            self._check_revision(revision)
            if self.started:
                raise ValueError("PREVIEW_ALREADY_STARTED")
            plan=plan_from_dict(plan_data)
            if not isinstance(limits_data,dict) or set(limits_data)!=set(asdict(PreviewLimits())):
                raise ValueError("Invalid preview limits object")
            limits=PreviewLimits(**{k:number(v) for k,v in limits_data.items()})
            self.plan,self.limits=plan,limits
            self.sequence=MixedSequenceReview(len(plan.waypoints))
            self.revision+=1
            return self._snapshot()

    def action(self, revision, action):
        with self._lock:
            self._check_revision(revision)
            if self.visual_yaw is not None and action != "reset":
                raise ValueError("STOP_VISUAL_YAW_PREVIEW_FIRST")
            if action=="start" and not self.started:
                self.started=True
            elif action=="reset":
                self.started=False
                self.visual_yaw=None
                self.sequence=MixedSequenceReview(len(self.plan.waypoints))
            elif self.started and action=="next":
                self.sequence=self.sequence.confirm(self.sequence.next_stage)
            elif self.started and action=="simulate_arrival":
                self.sequence=self.sequence.record_mock_arrival(self.sequence.active_stage)
            else:
                raise ValueError("INVALID_PREVIEW_ACTION")
            self.revision+=1
            return self._snapshot()

    def edit(self, revision, action, stage, point):
        with self._lock:
            self._check_revision(revision)
            if not self.started:
                raise ValueError("PREVIEW_NOT_STARTED")
            if self.visual_yaw is not None:
                raise ValueError("STOP_VISUAL_YAW_PREVIEW_FIRST")
            request=WaypointEdit(action, point_from_dict(point), stage, revision)
            self.plan,self.sequence=edit_next_waypoint(
                self.plan,self.sequence,self.revision,request,
                within=self.sequence.status in (MixedReviewStatus.HOLDING,MixedReviewStatus.FINAL_HOLD))
            self.revision+=1
            return self._snapshot()

    def visual_yaw_action(self, revision, action, data):
        """Explicit synthetic input only; real SSE is never a control source."""
        with self._lock:
            self._check_revision(revision)
            if action == "start":
                if (self.visual_yaw is not None or not self.started
                        or self.sequence.status is not MixedReviewStatus.FINAL_HOLD):
                    raise ValueError("FINAL_HOLD_REQUIRED")
                params=VisualYawParameters(**data["parameters"])
                nominal=(self.plan.waypoints[-1].relative_yaw_deg if self.plan.waypoints
                         else self.plan.relative_yaw_deg)
                self.visual_yaw=VisualYawPreview(nominal, params)
                self._simulation_ns=0
            elif action == "sample" and self.visual_yaw is not None:
                valid=data["valid"]
                if type(valid) is not bool:
                    raise ValueError("Expected boolean synthetic validity")
                error=number(data["error_deg"]) if valid else None
                if valid and not -180 < error < 180:
                    raise ValueError("Synthetic yaw error must be within (-180, 180)")
                count=data.get("samples", 1)
                if type(count) is not int or not 1 <= count <= 20:
                    raise ValueError("Expected 1 to 20 synthetic samples")
                for _ in range(count):
                    self._simulation_ns+=50_000_000
                    self.visual_yaw.update(valid=valid,error_deg=error,
                                           receipt_ns=self._simulation_ns,now_ns=self._simulation_ns)
            elif action == "stop" and self.visual_yaw is not None:
                self.visual_yaw=None
            else:
                raise ValueError("INVALID_VISUAL_YAW_PREVIEW_ACTION")
            self.revision+=1
            return self._snapshot()
