"""Manually stepped navigation fixture. No network, scheduler, service or live plan path."""
import json
import math
from copy import deepcopy
from dataclasses import dataclass, replace
from types import SimpleNamespace

from controller.airborne_entry_readiness import AirborneEntryReadiness
from controller.final_arrival import FinalArrivalGate
from controller.hover_readiness import HoverReadiness
from controller.relative_mission import RelativeMission, TICK_NS, step_reference
from controller.relative_visual_yaw import takeover_remaining_ns
from formation.relative_preview import IllustrativePose, preview_targets, resolve_target
from formation.relative_task import RoutePoint
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import Vector3
from state.yaw_state import world_to_local_yaw, wrap_angle, yaw_error
from tests.synthetic_profile import (
    default_profile, final_arrival_limits, navigation_limits, validate_profile, vision_for_pair,
)
from tests.synthetic_vision import ACTIVE, SyntheticVision
from web.workbench_profile import validate_points


DT = TICK_NS / 1e9
EXAMPLE_FRAME = CoordinateTransform(0, Vector3(0, 0, 0))
FLYING = ("NAVIGATING", "FINAL_HOLD")
OUTSIDE_HOLD = "检查时子机实测位姿或跟踪参考超出到达容差，本次追加未生效。"


@dataclass(frozen=True)
class _Takeover:
    start_ns: int
    pose: IllustrativePose
    nominal: IllustrativePose
    trigger_tracking_error_m: float
    edit_rejected: bool


def _pose(p):
    return dict(x=p.position_m.x, y=p.position_m.y, z=p.position_m.z,
                yaw=math.degrees(p.yaw_rad))


def example_pair(leader, follower):
    """Fixed role-based illustration, independent of physical calibration."""
    return (IllustrativePose(leader, "WORLD_FLU", Vector3(0, 0, 1), 0),
            IllustrativePose(follower, "WORLD_FLU", Vector3(0, -1.2, 1), 0))


def _move(pose, goal, distance, turn):
    pos, yaw = step_reference(pose.position_m, pose.yaw_rad, goal.position_m,
                              goal.yaw_rad, distance, turn)
    return replace(pose, position_m=pos, yaw_rad=yaw)


def _sample(before, after, now):
    velocity = Vector3(*((b-a)/DT for a, b in zip(before.position_m.as_tuple(),
                                                 after.position_m.as_tuple())))
    return SimpleNamespace(world=SimpleNamespace(
        position=after.position_m, velocity=velocity, frame=after.frame_id,
        timestamp=SimpleNamespace(receive_time_ns=now)))


class NavigationFixture:
    """Feed samples to the shared navigator and gates using explicit test ticks."""
    def __init__(self, profile_path=None):
        self.profile_path = profile_path
        self.revision = 0
        self.warning = ""
        if profile_path is not None and profile_path.exists():
            try:
                self.profile = validate_profile(json.loads(profile_path.read_bytes()))
            except ValueError:
                self.warning = "Invalid test profile"
                self.profile = default_profile()
        else:
            self.profile = default_profile()
        self.saved_profile = deepcopy(self.profile)
        self._reset()

    def _reset(self):
        self.phase = "PLANNING"
        self.paused = False
        self.completed_targets = []
        self.steps = 0
        self.leader, self.child = example_pair(self.profile["leader"], self.profile["follower"])
        self.leader_goal, self.hover_goal = self.leader, self.child
        self.preview = dict(leader=_pose(self.leader), follower=_pose(self.child))
        self.detector = AirborneEntryReadiness(RelativeCoordinateValidator())
        # Each session owns its detectors. Never change flight-side defaults.
        for role in ("leader_hover", "follower_hover"):
            setattr(self.detector, role, HoverReadiness(
                **self.profile["hover"], position_rejection_reason="POSITION_COORDINATES_INVALID"))
        self.hover_status = {}
        self.final_arrival = FinalArrivalGate(final_arrival_limits(self.profile))
        self.mission = RelativeMission(
            tuple(RoutePoint.from_record(p) for p in self.profile["points"]),
            navigation_limits(self.profile), dwell_s=self.profile["limits"]["arrival_dwell_s"],
            final_arrival=self.final_arrival)
        self.frozen_sample_ns = None
        self.reference = None
        self.tracking_error = 0.
        self.last_disturbance = None
        self.trial = None
        self.takeover = None
        self._pending_points = None
        self.waypoint_edit_error = ""
        self.visible = True
        self.distance = None
        self.heading_error = None

    @property
    def index(self):
        return self.mission.sequence.active_index

    @property
    def point_entry(self):
        return self.mission.point_entry

    @property
    def arrival_s(self):
        return self.mission.arrival_s

    def _start(self, profile):
        for name in (profile["leader"], profile["follower"]):
            if not profile["aircraft"][name]["enabled"]:
                raise ValueError(f"本次任务的 {name} 未启用，请启用或选择另一架飞机")
        v = vision_for_pair(profile)
        self.profile = profile
        self._reset()
        if v["enabled"] or v["position"]["enabled"]:
            self.trial = SyntheticVision(v, profile["simulation"]["vision_delay_ms"])
        # The operator provides separate synthetic ground and Position events.
        self.leader = replace(self.leader, position_m=replace(self.leader.position_m, z=0))
        self.child = replace(self.child, position_m=replace(self.child.position_m, z=0))
        self.phase = "GROUND"

    @property
    def _guarded_final(self):
        return (self.phase == "FINAL_HOLD" and self.trial is not None
                and self.trial.phase in (*ACTIVE, "WAIT_VISUAL_TARGET"))

    def _future(self, body):
        # Never overwrite a waypoint just activated by an automatic transition.
        if self._pending_points is not None:
            raise ValueError("上一次航点编辑正在等待视觉检查")
        if type(body["active"]) is not int or body["active"] != self.index:
            raise ValueError("当前航点已变化，请重新读取队列")
        points = validate_points(body["points"])
        prefix = self.index + 1
        if points[:prefix] != self.profile["points"][:prefix]:
            raise ValueError("仅可修改尚未执行的目标点")
        if len(points) > prefix and self._guarded_final:
            if not self._measured_hold(self._goal(self._active_target())):
                raise ValueError(OUTSIDE_HOLD)
            # Keep the old route, frame queue, deadlines and compensation live
            # until the next synthetic tick. A paused clock has no due sample.
            if not self.paused:
                self.waypoint_edit_error = ""
                self._pending_points = points
                return
        self._apply_future(points)

    def _apply_future(self, points):
        self.waypoint_edit_error = ""
        was_last = self.mission.sequence.at_last
        self.mission.update_future(tuple(RoutePoint.from_record(p) for p in points))
        self.profile["points"] = points
        if self.mission.sequence.at_last == was_last:
            return
        self.frozen_sample_ns = None
        if self.phase != "FINAL_HOLD":
            return
        if was_last and self.trial:
            self.trial.suspend_for_next()
        elif not was_last:
            # The user explicitly removed the new tail while paused. Recheck
            # the old final target before admitting any new observations.
            self.phase = "NAVIGATING"
            if self.trial:
                self.trial.reset_for_next(points[self.index])

    def _disturb(self, mm):
        """Perturb a synthetic measurement once, never the underlying waypoint."""
        if (not isinstance(mm, list) or len(mm) != 3
                or not all(type(x) in (float, int) and math.isfinite(x) for x in mm)
                or not any(mm)):
            raise ValueError("请填写非零的模拟偏差，单位 mm")
        measured = Vector3(*(p+d/1000 for p, d in zip(self.child.position_m.as_tuple(), mm)))
        self.child = replace(self.child, position_m=measured)
        self.last_disturbance = list(mm)
        self.tracking_error = math.dist(measured.as_tuple(), self.reference.as_tuple())
        if self.checking_final_arrival:
            # Observe a short excursion immediately, even if the ideal
            # follower will be back inside the tolerance by the next tick.
            goal = self._active_target()
            self._observe(self.child, goal, due=False)
            if self.trial.arrived_ns is None:
                return
        else:
            self.trial.disturbed(self.steps*TICK_NS)
        self.trial.check_tracking(self.tracking_error)
        if self.trial.takeover_required:
            self._lock_takeover()

    def _lock_takeover(self):
        """Latch the measured WORLD_FLU pose once. Keep the old point for review only."""
        if self.takeover is not None:
            return
        # A tag event can occur between ticks, after the previous reference
        # was updated. Re-measure against that reference at the trigger.
        error = math.dist(self.child.position_m.as_tuple(), self.reference.as_tuple())
        self.takeover = _Takeover(self.steps*TICK_NS, self.child, self._active_target(), error,
                                  self._pending_points is not None)
        self._pending_points = None
        self.waypoint_edit_error = ""
        self.phase = "TAKEOVER_HOLD"
        self.reference = self.child.position_m
        self.distance = self.heading_error = self.tracking_error = 0.
        self.mission.reset_arrival()

    def _nudge(self, direction):
        sim = self.profile["simulation"]
        xy, up, turn = sim["step_xy_m"], sim["step_z_m"], sim["step_yaw_deg"]
        moves = {"x+": (xy, 0, 0, 0), "x-": (-xy, 0, 0, 0),
                 "y+": (0, xy, 0, 0), "y-": (0, -xy, 0, 0),
                 "z+": (0, 0, up, 0), "z-": (0, 0, -up, 0),
                 "yaw+": (0, 0, 0, turn), "yaw-": (0, 0, 0, -turn)}
        x, y, z, yaw = moves[direction]
        goal = self.leader_goal
        pos = goal.position_m
        self.leader_goal = replace(goal, position_m=Vector3(pos.x+x, pos.y+y, pos.z+z),
                                   yaw_rad=wrap_angle(goal.yaw_rad+math.radians(yaw)))
        if self.phase == "WAIT_OFFBOARD":
            self.detector.leader_hover.reset()
            self.phase = "HOVER_CHECK"

    def edit_base(self):
        return dict(revision=self.revision)

    def action(self, action, body):
        if (type(body.get("revision")) is not int or body["revision"] != self.revision
                or body.get("base", self.edit_base()) != self.edit_base()):
            raise ValueError("Stale sample")
        phase = self.phase
        if phase == "PLANNING" and action in ("save", "start"):
            profile = validate_profile(body["profile"])
            if action == "start":
                self._start(profile)
            else:
                if self.profile_path is not None:
                    self.profile_path.parent.mkdir(parents=True, exist_ok=True)
                    self.profile_path.write_text(json.dumps(profile))
                self.profile = profile
                self.saved_profile = deepcopy(profile)
                self._reset()
        elif action == "reset" and phase != "PLANNING":
            self._reset()
        elif action == "ground_confirmed" and phase == "GROUND":
            self.phase = "POSITION_READY"
        elif action == "pilot_takeoff" and phase == "POSITION_READY":
            self.phase = "POSITION_CLIMB"
        elif action == "manual_handover" and phase == "WAIT_OFFBOARD" and not self.paused:
            self._advance()
        elif action == "pilot_takeover" and phase == "TAKEOVER_HOLD":
            self.phase = "MANUAL_TAKEOVER"
        elif action == "future" and phase in FLYING:
            self._future(body)
            if self._pending_points is not None:
                # Reserve this edit without consuming the shared revision. A
                # simultaneous fault report from the same snapshot is still valid.
                return self.snapshot()
        elif action == "future" and self.takeover is not None:
            raise ValueError("视觉异常已锁定接管，后续航点未应用")
        elif action == "pause" and phase in FLYING and not self.paused:
            self.paused = True
        elif action == "resume" and self.paused:
            self.paused = False
        elif action == "position_feedback" and self.checking_final_arrival and not self.paused:
            # Freeze only the follower timestamp seen by the arrival detector.
            # The synthetic route, leader, Tag visibility and deadline keep running.
            if type(body["frozen"]) is not bool:
                raise ValueError("请选择冻结或恢复子机位置反馈")
            if not body["frozen"]:
                self.frozen_sample_ns = None
            elif self.frozen_sample_ns is None:
                self.frozen_sample_ns = self._sample_ns()
        elif (action == "leader_step" and not self.paused
              and phase in (*FLYING, "WAIT_OFFBOARD", "HOVER_CHECK", "TAKEOVER_HOLD")):
            self._nudge(body["direction"])
        elif (action == "tag" and self.trial and phase in (*FLYING, "TAKEOVER_HOLD") and not self.paused
              and type(body["visible"]) is bool):
            self.visible = body["visible"]
            # During takeover visibility is diagnostic only, even after recovery.
            if not self.visible and self.takeover is None:
                self.trial.tag_lost()
                if self.trial.takeover_required:
                    self._lock_takeover()
        elif (action == "simulated_drift" and not self.paused and self.trial
              and ((phase == "FINAL_HOLD" and self.trial.phase in ACTIVE)
                   or (self.checking_final_arrival and self.frozen_sample_ns is None))):
            self._disturb(body["offset_mm"])
        elif (action == "expired_frame" and phase == "FINAL_HOLD" and not self.paused
              and self.trial and self.visible):
            self.trial.inject_expired(self.steps*TICK_NS, 300_000_000)
            if self.trial.takeover_required:
                self._lock_takeover()
        else:
            raise ValueError("当前演练阶段不允许此操作")
        self.revision += 1
        return self.snapshot()

    def _advance(self):
        completed = self._active_target() if self.index >= 0 else None
        # First capture is at simulated handover. Later captures use the
        # sample that actually authorized the automatic transition.
        self.mission.advance(self.child, self._sample_ns())
        if completed is not None:
            self.completed_targets.append(completed)
        self.reference = self.child.position_m
        self.last_disturbance = None
        self.frozen_sample_ns = None
        self.phase = "NAVIGATING"
        self.distance = None
        self.heading_error = None
        if self.trial:
            self.trial.reset_for_next(self.profile["points"][self.index])

    def _active_target(self):
        return self.mission.target(self.leader)

    def _route_targets(self):
        """Past targets stay fixed. Future holds are estimates until activated."""
        result = list(self.completed_targets)
        if self.takeover is not None:
            return [_pose(p) for p in (*result, self.takeover.nominal)]
        leader = self.leader
        if self.phase == "FINAL_HOLD" and not self.mission.sequence.at_last:
            # After appending, a held axis will start at the actual follower
            # pose (including any visual correction), not the old nominal goal.
            result.append(self._active_target())
            entry = self.child
        elif self.index >= 0:
            entry = self.point_entry
        elif self.phase in ("GROUND", "POSITION_READY", "POSITION_CLIMB"):
            leader, entry = self.leader_goal, self.hover_goal
        else:
            entry = self.child
        result.extend(preview_targets(leader, entry, self.mission.points[len(result):]))
        return [_pose(p) for p in result]

    def _check_hover(self, old_leader, old_child):
        now = self.steps*TICK_NS
        age = self.profile["simulation"]["feedback_delay_ms"]
        stamp = now - round(age*1e6)
        h = self.profile["hover"]
        feedback = SimpleNamespace(armed=True, airborne=True, offboard=False, main_mode=3,
                                   heartbeat_fresh=True, landed_state_fresh=True)
        ready = SimpleNamespace(ready=age <= self.profile["limits"]["feedback_age_ms"])
        leader = _sample(old_leader, self.leader, stamp)
        child = _sample(old_child, self.child, stamp)
        pairs = (("leader", self.detector.leader_hover, leader),
                 ("follower", self.detector.follower_hover, child))
        # Remember displacement before the detector clears its anchor on rejection.
        displacements = {
            key: math.dist(sample.world.position.as_tuple(), detector.anchor.as_tuple())
            if detector.anchor is not None else 0.
            for key, detector, sample in pairs
        }
        stable = self.detector.update(
            leader_state=leader, follower_state=child, leader_feedback=feedback,
            follower_feedback=feedback, leader_safety=ready, follower_safety=ready, now_ns=now)
        for key, detector, sample in pairs:
            self.hover_status[key] = dict(
                stable_s=min(detector.stable_time_s, h["dwell_s"]),
                speed_mps=sample.world.velocity.norm(), displacement_m=displacements[key],
                ready=detector.stable,
                reason=("" if detector.anchor is not None else
                        "FEEDBACK_STALE" if not ready.ready else detector.last_rejection))
        if not stable or self.leader != self.leader_goal:
            self.phase = "HOVER_CHECK"
        elif self.profile["startup"] == "manual":
            self.phase = "WAIT_OFFBOARD"
        else:
            self._advance()

    def _goal(self, nominal):
        return self.trial.corrected(self.leader, nominal) if self.trial else nominal

    @property
    def checking_final_arrival(self):
        return (self.phase in FLYING and self.mission.sequence.at_last
                and self.trial is not None and (self.trial.yaw_enabled or self.trial.position is not None)
                and self.trial.phase in ("WAIT_FINAL_ARRIVAL", "WAIT_VISUAL_TARGET"))

    def _sample_ns(self):
        return self.steps*TICK_NS - round(self.profile["simulation"]["feedback_delay_ms"]*1e6)

    def _observe(self, candidate, goal, *, due=True):
        stamp = self._sample_ns()
        follower_stamp = self.frozen_sample_ns if self.frozen_sample_ns is not None else stamp
        self.distance = math.dist(candidate.position_m.as_tuple(), goal.position_m.as_tuple())
        self.heading_error = math.degrees(yaw_error(goal.yaw_rad, candidate.yaw_rad))
        # In this ideal model a regular sample follows the simulated reference
        # immediately. An injected measurement must retain the previous reference.
        checking = self.checking_final_arrival
        return self.mission.observe(
            candidate, goal.position_m, goal.yaw_rad,
            reference=candidate.position_m if due else self.reference,
            reference_yaw=candidate.yaw_rad if due else self.child.yaw_rad,
            now_ns=self.steps*TICK_NS, follower_ns=follower_stamp, leader_ns=stamp,
            velocity=_sample(self.child, candidate, stamp).world.velocity if checking else None,
            due=due, require_stable=checking)

    def _measured_hold(self, goal):
        return all(self.mission.limits.within(p, self.child.yaw_rad, goal.position_m, goal.yaw_rad)
                   for p in (self.child.position_m, self.reference))

    def tick(self):
        if self.paused or self.phase not in (*FLYING, "POSITION_CLIMB", "HOVER_CHECK",
                                             "WAIT_OFFBOARD", "TAKEOVER_HOLD"):
            return
        self.steps += 1
        before, child = self.leader, self.child
        sim = self.profile["simulation"]
        climb = self.phase == "POSITION_CLIMB"
        speed = sim["climb_speed_mps"] if climb else sim["leader_speed_mps"]
        turn = math.radians(sim["leader_yaw_rate_deg_s"])*DT
        self.leader = _move(before, self.leader_goal, speed*DT, turn)
        if self.phase == "TAKEOVER_HOLD":
            # The ideal simulated follower is already at the fixed setpoint.
            # Only the mother and the manual takeover clock keep advancing.
            if not takeover_remaining_ns(self.takeover.start_ns, self.steps*TICK_NS):
                self.phase = "TAKEOVER_TIMEOUT"
            return
        if climb:
            self.child = _move(child, self.hover_goal, speed*DT, turn)
            if self.leader == self.leader_goal and self.child == self.hover_goal:
                self.phase = "HOVER_CHECK"
            return
        if self.phase in ("HOVER_CHECK", "WAIT_OFFBOARD"):
            self._check_hover(before, child)
            return

        # Deviation from the preceding simulated reference, not distance to
        # a possibly moving waypoint. Ideal following normally gives zero.
        self.tracking_error = math.dist(child.position_m.as_tuple(), self.reference.as_tuple())
        nominal = self._active_target()
        goal = self._goal(nominal)
        # Keep the last measurement intact until this tick's vision checks pass.
        # A rejected frame or expiry must not commit another relative step.
        p, yaw = self.mission.limits.step(
            child.position_m, child.yaw_rad, goal.position_m, goal.yaw_rad, DT)
        candidate = replace(child, position_m=p, yaw_rad=yaw)
        _, arrived = self._observe(candidate, goal)
        final = self.mission.sequence.at_last
        if final and arrived:
            self.phase = "FINAL_HOLD"
        if final and self.phase == "FINAL_HOLD" and self.trial:
            # A rejected edit must leave the existing vision loop running.
            # Evaluate the original measurement before the ideal follower
            # can move back inside tolerance on this same tick.
            departing = self._pending_points is not None and self._measured_hold(goal)
            self.trial.step(leader=self.leader, child=candidate, nominal=nominal,
                            within=arrived, tracking_error_m=self.tracking_error,
                            qualified_ns=self.final_arrival.qualified_ns,
                            now_ns=self.steps*TICK_NS, visible=self.visible,
                            edit_pending=departing)
            if self.trial.takeover_required:
                self._lock_takeover()
                return
            if self._pending_points is not None:
                if departing:
                    self._apply_future(self._pending_points)
                    final = False
                    # Re-evaluate the same sample as an ordinary waypoint.
                    _, arrived = self._observe(candidate, goal)
                else:
                    self.waypoint_edit_error = OUTSIDE_HOLD
                self._pending_points = None
                self.revision += 1
        self.child, self.reference = candidate, p
        if not final and arrived:
            self._advance()

    def snapshot(self):
        vision_ns = self.steps*TICK_NS
        arrival = None
        if self.checking_final_arrival:
            gate = self.final_arrival
            arrival = dict(stable_s=self.arrival_s, required_s=gate.limits.dwell_s,
                           samples=gate.samples, reason=gate.reason, speed_mps=gate.speed_mps,
                           yaw_rate_deg_s=gate.yaw_rate_deg_s,
                           feedback_frozen=self.frozen_sample_ns is not None)
        takeover = None
        if self.takeover is None:
            effective = self._goal(self._active_target()) if self.index >= 0 else None
        else:
            locked = self.takeover
            remaining = takeover_remaining_ns(locked.start_ns, vision_ns)
            vision_ns = locked.start_ns
            effective = locked.pose if self.phase == "TAKEOVER_HOLD" else None
            outcome = {"MANUAL_TAKEOVER": "MODE_EXIT",
                       "TAKEOVER_TIMEOUT": "VISUAL_TAKEOVER_TIMEOUT"}.get(self.phase)
            takeover = dict(pose=_pose(locked.pose), remaining_s=remaining/1e9,
                            trigger_tracking_error_m=locked.trigger_tracking_error_m,
                            edit_rejected=locked.edit_rejected,
                            outcome=outcome)
        # The example NED frame has no bearing on a live aircraft's transform.
        px4_yaw = (math.degrees(world_to_local_yaw(EXAMPLE_FRAME, effective.yaw_rad))
                   if effective is not None else None)
        return dict(mode="OFFLINE_SIMULATION", flight_commands_enabled=False,
                    base=self.edit_base(),
                    revision=self.revision, warning=self.warning, profile=deepcopy(self.profile),
                    waypoint_edit_pending=self._pending_points is not None,
                    waypoint_edit_error=self.waypoint_edit_error,
                    visual_hold_within=self._measured_hold(effective) if self._guarded_final else None,
                    phase=self.phase, paused=self.paused, active=self.index,
                    elapsed_s=round(self.steps*DT, 2), distance_m=self.distance,
                    yaw_error_deg=self.heading_error, unsaved=self.profile != self.saved_profile,
                    preview=deepcopy(self.preview), leader=_pose(self.leader), follower=_pose(self.child),
                    point_entry=_pose(self.point_entry) if self.point_entry else None,
                    targets=self._route_targets(), takeover=takeover,
                    effective_target=_pose(effective) if effective else None,
                    effective_target_px4_yaw_deg=px4_yaw,
                    tracking_error_m=self.tracking_error, arrival_s=self.arrival_s, final_arrival=arrival,
                    disturbance_mm=deepcopy(self.last_disturbance),
                    hover_status=deepcopy(self.hover_status),
                    stable_s=min(self.detector.follower_hover.stable_time_s,
                                 self.detector.leader_hover.stable_time_s,
                                 self.profile["hover"]["dwell_s"]),
                    vision=self.trial.snapshot(self.visible, vision_ns) if self.trial else None)
