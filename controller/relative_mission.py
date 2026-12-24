"""Transport-free route execution shared by the dual navigator and offline UI.

The owner supplies feedback and decides when to request a transition. No mode
change, automatic handover, telemetry source or sender is available here.
"""
from dataclasses import dataclass, replace
import math

from controller.final_arrival import FinalArrivalGate, FinalArrivalLimits
from formation.relative_preview import IllustrativePose, resolve_target
from formation.relative_sequence import MixedReviewStatus, MixedSequenceReview, WaypointSequence
from formation.relative_task import HOLD, RoutePoint, mixed_route
from formation.relative_tolerance import within_arrival_tolerance
from localization.models import finite_number
from state.vehicle_state import Vector3
from state.yaw_state import wrap_angle, yaw_error


TARGET_UPDATE_HZ = 20.0
TICK_NS = round(1e9 / TARGET_UPDATE_HZ)


@dataclass(frozen=True)
class RelativeLimits:
    """Explicit operator inputs; no new default flight parameters."""
    speed_mps: float
    yaw_rate_rad_s: float
    horizontal_tolerance_m: float
    vertical_tolerance_m: float
    yaw_tolerance_rad: float

    def __post_init__(self):
        if not all(finite_number(v) and v > 0 for v in (
            self.speed_mps, self.yaw_rate_rad_s, self.horizontal_tolerance_m,
            self.vertical_tolerance_m, self.yaw_tolerance_rad,
        )):
            raise ValueError("Invalid relative reference limits")

    @classmethod
    def from_degrees(cls, speed_mps, yaw_rate_deg_s, xy_m, z_m, yaw_deg):
        if not (finite_number(yaw_rate_deg_s) and finite_number(yaw_deg)):
            raise ValueError("Invalid angular limits")
        return cls(speed_mps, math.radians(yaw_rate_deg_s), xy_m, z_m, math.radians(yaw_deg))

    def within(self, position, yaw, target, target_yaw):
        return within_arrival_tolerance(
            math.hypot(position.x-target.x, position.y-target.y), position.z-target.z,
            yaw_error(target_yaw, yaw), xy_tolerance_m=self.horizontal_tolerance_m,
            z_tolerance_m=self.vertical_tolerance_m, yaw_tolerance_rad=self.yaw_tolerance_rad)

    def step(self, position, yaw, target, target_yaw, dt):
        return step_reference(position, yaw, target, target_yaw,
                              self.speed_mps*dt, self.yaw_rate_rad_s*dt)


def step_reference(position, yaw, target, target_yaw, distance_step, yaw_step):
    """Advance one bounded straight-line step and follow the shortest yaw arc."""
    delta = tuple(b-a for a, b in zip(position.as_tuple(), target.as_tuple()))
    distance = math.hypot(*delta)
    if distance <= distance_step:
        result = target
    else:
        result = Vector3(*(a+d*distance_step/distance for a, d in zip(position.as_tuple(), delta)))
    error = yaw_error(target_yaw, yaw)
    new_yaw = (target_yaw if abs(error) <= yaw_step
               else wrap_angle(yaw + math.copysign(yaw_step, error)))
    return result, new_yaw


@dataclass(frozen=True)
class PointArrival:
    """Zero dwell preserves ordinary position-only progression. Vision always needs dwell."""
    xy_tolerance_m: float = .05
    z_tolerance_m: float = .03
    yaw_tolerance_deg: float = 5
    dwell_s: float = 0
    max_gap_ms: float = 100
    max_age_ms: float = 100
    max_relative_speed_mps: float = .05
    max_relative_yaw_rate_deg_s: float = 5

    def __post_init__(self):
        if (not all(finite_number(v) and v > 0 for v in (
                self.xy_tolerance_m, self.z_tolerance_m, self.yaw_tolerance_deg,
                self.max_relative_speed_mps, self.max_relative_yaw_rate_deg_s,
                self.max_age_ms, self.max_gap_ms))
                or not finite_number(self.dwell_s) or self.dwell_s < 0):
            raise ValueError("航点容差和运动门限须为正，稳定时间不能为负")
        if self.dwell_s:
            self.motion_limits()

    def motion_limits(self):
        return FinalArrivalLimits(self.dwell_s, self.max_gap_ms,
                                  self.max_relative_speed_mps, self.max_relative_yaw_rate_deg_s)

    def gate(self, *, yaw_limits=None):
        return FinalArrivalGate(self.motion_limits(), max_age_ms=self.max_age_ms, yaw_limits=yaw_limits)

    def tolerances(self, limits):
        return replace(limits, horizontal_tolerance_m=self.xy_tolerance_m,
                       vertical_tolerance_m=self.z_tolerance_m,
                       yaw_tolerance_rad=math.radians(self.yaw_tolerance_deg))


class RelativeMission:
    """One route cursor, one entry pose per active point and one arrival clock."""

    def __init__(self, points, limits, *, sequence=None, dwell_s=0., final_arrival=None,
                 point_arrivals=None):
        if (not isinstance(points, tuple) or not points
                or not all(isinstance(p, RoutePoint) for p in points)):
            raise ValueError("Expected immutable nonempty route")
        if sequence is None:
            sequence = WaypointSequence(len(points))
        if (not isinstance(sequence, WaypointSequence) or sequence.stage_count != len(points)
                or sequence.status is not MixedReviewStatus.WAITING_START):
            raise ValueError("Invalid initial route sequence")
        if (not isinstance(limits, RelativeLimits) or not finite_number(dwell_s) or dwell_s < 0
                or (final_arrival is not None and not isinstance(final_arrival, FinalArrivalGate))):
            raise ValueError("Invalid route limits")
        self.points, self.sequence = points, sequence
        self.limits = limits
        self.dwell_s = dwell_s
        self.final_arrival = final_arrival
        if point_arrivals is not None and (
                not isinstance(point_arrivals, tuple) or len(point_arrivals) != len(points)
                or not all(isinstance(rule, PointArrival) for rule in point_arrivals)):
            raise ValueError("Expected one arrival rule per point")
        self.point_arrivals = point_arrivals
        self.arrival_limits = limits
        self.intermediate_gate = None
        self.trim = (0., 0., 0., 0.)
        self.entry_heading = None
        self.point_entry = None
        self._sample_floor_ns = self._observed_ns = -1
        self._observed_pose = None
        self.reset_arrival()

    @classmethod
    def from_plan(cls, plan, limits, *, final_arrival=None):
        return cls(mixed_route(plan), limits, sequence=MixedSequenceReview(len(plan.waypoints)),
                   final_arrival=final_arrival)

    def reset_arrival(self):
        self.arrived = False
        self.arrival_start_ns = None
        self.arrival_s = 0.
        if self.final_arrival is not None:
            self.final_arrival.reset()
        if self.intermediate_gate is not None:
            self.intermediate_gate.reset()

    def first_hold_sent(self, sample_ns):
        """A supervised first confirmation requires feedback after the first HOLD."""
        if (self.sequence.status is not MixedReviewStatus.WAITING_START
                or type(sample_ns) is not int or sample_ns < 0 or self._sample_floor_ns >= 0):
            raise ValueError("Invalid first hold sample")
        self._sample_floor_ns = sample_ns

    def advance(self, entry, sample_ns, *, leader_yaw=None):
        """Consume one explicit transition. A previous HOLD alone is insufficient."""
        if (not isinstance(entry, IllustrativePose) or type(sample_ns) is not int or sample_ns < 0
                or (self.point_entry is not None and
                    (entry.vehicle_id, entry.frame_id) !=
                    (self.point_entry.vehicle_id, self.point_entry.frame_id))):
            raise ValueError("Invalid waypoint entry")
        if self.sequence.active_index >= 0:
            if not self.arrived or sample_ns != self._observed_ns or entry != self._observed_pose:
                raise ValueError("Expected the current arrival measurement")
        elif self._sample_floor_ns >= 0 and (not self.arrived or sample_ns != self._observed_ns):
            raise ValueError("First hold requires fresh feedback")
        self.sequence = self.sequence.confirm(self.sequence.next_stage)
        self.point_entry = entry
        self.entry_heading = leader_yaw
        self.trim = (0., 0., 0., 0.)
        if self.point_arrivals:
            rule = self.point_arrivals[self.sequence.active_index]
            self.arrival_limits = rule.tolerances(self.limits)
            self.intermediate_gate = (rule.gate() if rule.dwell_s and not self.sequence.at_last
                                      else None)
        self._sample_floor_ns = self._observed_ns = sample_ns
        self._observed_pose = None
        self.reset_arrival()

    def target(self, leader, *, trim=None):
        if self.point_entry is None or self.sequence.terminal:
            raise ValueError("No active waypoint")
        point = self.points[self.sequence.active_index]
        goal = resolve_target(leader, self.point_entry, point)
        x, y, z, yaw = self.trim if trim is None else trim
        if not (x or y or z or yaw):
            return goal
        # A fully held XY stays fixed in the world, including its trim.
        # Partial holds retain resolve_target's live projection of the entry.
        heading = self.entry_heading if point.x == point.y == HOLD else leader.yaw_rad
        c, s = math.cos(heading), math.sin(heading)
        p = goal.position_m
        return replace(goal, position_m=Vector3(p.x+c*x-s*y, p.y+s*x+c*y, p.z+z),
                       yaw_rad=wrap_angle(goal.yaw_rad+math.radians(yaw)))

    def apply_trim(self, trim, sample_ns):
        self.trim = trim
        self._sample_floor_ns = sample_ns
        self.reset_arrival()
        if self.sequence.status is MixedReviewStatus.HOLDING:
            self.sequence = replace(self.sequence, status=MixedReviewStatus.REVIEWING)

    def update_future(self, points):
        """Keep the active anchor. Requalify whenever its final-point role changes."""
        locked = max(len(self.sequence.prefix), self.sequence.active_index+1)
        if (not isinstance(points, tuple) or points[:locked] != self.points[:locked]
                or not all(isinstance(p, RoutePoint) for p in points[locked:])):
            raise ValueError("Invalid future waypoints")
        updated = self.sequence.with_waypoint_count(len(points)-len(self.sequence.prefix))
        if updated.at_last != self.sequence.at_last:
            self.reset_arrival()
        self.sequence, self.points = updated, points

    def stop(self, *, fault=False):
        self.arrived = False
        self.sequence = self.sequence.fault() if fault else self.sequence.stop()

    def _check_dwell(self, within, sample_ns):
        """Ordinary waypoint dwell counts measurement time, never HTTP or poll time."""
        if not within:
            self.arrival_start_ns = None
            self.arrival_s = 0.
        else:
            if self.arrival_start_ns is None:
                self.arrival_start_ns = sample_ns
            self.arrival_s = (sample_ns-self.arrival_start_ns)/1e9
        self.arrived = within and self.arrival_s >= self.dwell_s

    def observe(self, follower, target, target_yaw, *, reference, reference_yaw,
                now_ns, follower_ns, leader_ns=None, velocity=None, due=True,
                require_stable=False, follower_yaw_ns=None, leader_yaw_ns=None):
        """Check reference and measured pose against the same effective goal.

        The reference is the one corresponding to the supplied measurement.
        A sample from before reference arrival cannot finish a leg. Visual
        qualification additionally requires advancing leader and follower pairs.
        """
        if self.sequence.terminal:
            return False, False
        if (not isinstance(follower, IllustrativePose)
                or type(now_ns) is not int or type(follower_ns) is not int
                or not 0 <= follower_ns <= now_ns or follower_ns < self._observed_ns
                or (self.point_entry is not None and
                    (follower.vehicle_id, follower.frame_id) !=
                    (self.point_entry.vehicle_id, self.point_entry.frame_id))):
            raise ValueError("Invalid waypoint measurement")
        self._observed_ns, self._observed_pose = follower_ns, follower
        if not self.arrival_limits.within(reference, reference_yaw, target, target_yaw):
            self._sample_floor_ns = follower_ns
        within = (follower_ns > self._sample_floor_ns and
                  self.arrival_limits.within(follower.position_m, follower.yaw_rad, target, target_yaw))
        if require_stable or self.intermediate_gate is not None:
            gate = self.final_arrival if require_stable else self.intermediate_gate
            if gate is None or (require_stable and not self.sequence.at_last):
                raise ValueError("Final arrival requires an active last waypoint")
            self.arrived = gate.update(
                now_ns=now_ns, follower_ns=follower_ns,
                leader_ns=follower_ns if leader_ns is None else leader_ns,
                follower_yaw_ns=follower_yaw_ns, leader_yaw_ns=leader_yaw_ns,
                within=within, position=follower.position_m.as_tuple(), target=target.as_tuple(),
                heading_error_rad=yaw_error(target_yaw, follower.yaw_rad),
                velocity=velocity.as_tuple() if velocity is not None else None, due=due)
            self.arrival_s = min(gate.stable_s, gate.limits.dwell_s)
        else:
            self._check_dwell(within, follower_ns)
        if self.arrived and self.sequence.status is MixedReviewStatus.REVIEWING:
            self.sequence = self.sequence.record_arrival(self.sequence.active_stage)
        return within, self.arrived
