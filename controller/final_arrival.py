"""Sample-driven qualification of a moving final waypoint before vision starts."""
from dataclasses import dataclass
import math

from controller.arrival_detector import ArrivalConfig
from controller.yaw_arrival_detector import YawArrivalDetector
from formation.relative_tolerance import within_limit
from localization.models import finite_number
from state.yaw_state import yaw_error


_ARRIVAL = ArrivalConfig()


def ready_for_vision(within, qualified_ns, now_ns):
    """A raw tolerance flag or a historical hold alone cannot start a trial."""
    return (within is True and type(qualified_ns) is int and 0 <= qualified_ns <= now_ns)


def _advanced(pair, previous):
    return previous is None or (pair[0] > previous[0] and pair[1] > previous[1])


@dataclass(frozen=True)
class FinalArrivalLimits:
    """Reuse existing arrival defaults, independently of pre-Offboard hover."""
    dwell_s: float = _ARRIVAL.dwell_time_s
    max_gap_ms: float = _ARRIVAL.max_sample_gap_ms
    max_relative_speed_mps: float = _ARRIVAL.velocity_tolerance_mps
    max_relative_yaw_rate_deg_s: float = math.degrees(YawArrivalDetector(0.).rate_limit)

    def __post_init__(self):
        values = (self.dwell_s, self.max_gap_ms, self.max_relative_speed_mps,
                  self.max_relative_yaw_rate_deg_s)
        if not all(type(v) in (int, float) and math.isfinite(v) and v > 0 for v in values):
            raise ValueError("Invalid final arrival limits")
        if not (1 <= self.dwell_s*1e9 < math.inf and 1 <= self.max_gap_ms*1e6 < math.inf):
            raise ValueError("Invalid final arrival timing")


@dataclass(frozen=True)
class FinalYawLimits:
    """Independent limits for the two aircraft's attitude receipts at the last point."""
    max_age_ms: float = 100.
    max_gap_ms: float = 100.

    def __post_init__(self):
        if not all(finite_number(v) and v >= 1 and math.isfinite(v * 1e6)
                   for v in (self.max_age_ms, self.max_gap_ms)):
            raise ValueError("末点航向帧龄和采样间隔须至少 1 ms，且能换算为纳秒")


class _YawWindow:
    """Attitude and position messages arrive independently, even on one aircraft."""
    def __init__(self, limits):
        self.max_age_ns = round(limits.max_age_ms * 1e6)
        self.max_gap_ns = round(limits.max_gap_ms * 1e6)
        self.seen = None
        self.gaps_ns = (None, None)
        self.restart()

    def restart(self):
        # Never discard the receipt watermark when qualification is revoked.
        self.latest = self.anchor = None

    def check(self, pair, now_ns):
        if (not all(type(t) is int and 0 <= t <= now_ns for t in pair)
                or (self.seen and any(t < old for t, old in zip(pair, self.seen)))):
            return "YAW_SAMPLE_TIME_INVALID"
        previous, self.seen = self.seen, pair
        # Measure each actual inter-arrival gap, not the interval between
        # position updates, control ticks or complete pairs.
        gap = False
        if previous:
            self.gaps_ns = tuple(t-old if t > old else prior
                                 for t, old, prior in zip(pair, previous, self.gaps_ns))
            gap = any(t-old > self.max_gap_ns for t, old in zip(pair, previous))
        if now_ns-min(pair) > self.max_age_ns:
            return "YAW_SAMPLE_STALE"
        if gap:
            return "YAW_SAMPLE_GAP"
        return None

    def observe(self, heading, *, recheck):
        pair = self.seen
        advanced = self.latest is None or _advanced(pair, self.latest[0])
        if not advanced and not recheck:
            return None
        if advanced:
            self.anchor = self.latest
        # If only one attitude changed after a fast poll, recheck the final
        # heading against the same anchor without counting an extra sample.
        self.latest = pair, heading
        if self.anchor is None:
            return None
        previous, prior_heading = self.anchor
        dt = (pair[0]-previous[0])/1e9
        return abs(math.degrees(yaw_error(heading, prior_heading)))/dt


class FinalArrivalGate:
    """Qualify on advancing position pairs and, when configured, yaw pairs.

    Fast polls can revoke stability or contribute a new measurement. Only a
    control tick can release the result. When yaw limits are present, dwell
    requires a complete group of two new positions and two new headings.
    """
    def __init__(self, limits=None, *, max_age_ms=None, yaw_limits=None):
        self.limits = limits if limits is not None else FinalArrivalLimits()
        if not isinstance(self.limits, FinalArrivalLimits):
            raise ValueError("Invalid final arrival configuration")
        self.dwell_ns = round(self.limits.dwell_s*1e9)
        self.max_gap_ns = round(self.limits.max_gap_ms*1e6)
        if max_age_ms is None:
            max_age_ms = self.limits.max_gap_ms
        if type(max_age_ms) not in (int, float) or not 1 <= max_age_ms*1e6 < math.inf:
            raise ValueError("Invalid arrival sample age")
        self.max_age_ns = round(max_age_ms*1e6)
        if yaw_limits is not None and not isinstance(yaw_limits, FinalYawLimits):
            raise ValueError("Invalid final yaw configuration")
        self.yaw_limits = yaw_limits
        self.reset()

    def reset(self):
        self.last_seen = self.last_pair = self.last_tick = None
        self.motion_anchor = self.latest = None
        self.yaw = _YawWindow(self.yaw_limits) if self.yaw_limits is not None else None
        self._clear("WAIT_POSITION")

    def _clear(self, reason, *, keep_motion=False, invalid_at_ns=None):
        self.reason = reason
        self.start_group = self.qualified_ns = None
        self.samples = self.elapsed_ns = 0
        self.pending_group = False
        if self.yaw:
            # A revoked window must not donate any of its partial group.
            self.group_position = self.last_seen
            self.group_yaw = self.yaw.seen
            if type(invalid_at_ns) is int:
                # A malformed timestamp can't be a baseline. Require all
                # streams to update after the poll that exposed it.
                self.group_position = self.group_yaw = (invalid_at_ns, invalid_at_ns)
            self.yaw.restart()
        if not keep_motion:
            self.speed_mps = self.yaw_rate_deg_s = None

    @property
    def stable_s(self):
        return self.elapsed_ns / 1e9

    @property
    def yaw_gap_ms(self):
        if not self.yaw:
            return None
        return {role: None if value is None else value / 1e6
                for role, value in zip(("follower", "leader"), self.yaw.gaps_ns)}

    def _movement(self, pair, position, target, heading, velocity):
        error = tuple(p-t for p, t in zip(position, target))
        self.latest = (pair, error, target, heading)
        if self.motion_anchor is None:
            # No target velocity estimate yet. A fast first measurement
            # needs another pair before it can count as co-motion.
            if velocity is not None and not within_limit(
                    math.hypot(*velocity), self.limits.max_relative_speed_mps):
                return "WAIT_TARGET_VELOCITY"
            return None
        prior_pair, prior_error, prior_target, prior_heading = self.motion_anchor
        dt = (pair[0]-prior_pair[0])/1e9
        # Compare vectors, not just distances. Crossing the target can leave
        # the error norm unchanged. A moving mother may carry the whole pair.
        speed = math.dist(error, prior_error)/dt
        if velocity is not None:
            target_dt = (pair[1]-prior_pair[1])/1e9
            target_velocity = tuple((b-a)/target_dt for a, b in zip(prior_target, target))
            speed = max(speed, math.dist(velocity, target_velocity))
        self.speed_mps = speed
        if not self.yaw:
            self.yaw_rate_deg_s = abs(math.degrees(yaw_error(heading, prior_heading)))/dt
        if not within_limit(speed, self.limits.max_relative_speed_mps):
            return "RELATIVE_SPEED_HIGH"
        if not self.yaw and not within_limit(self.yaw_rate_deg_s, self.limits.max_relative_yaw_rate_deg_s):
            return "RELATIVE_YAW_RATE_HIGH"
        return None

    def _check_motion(self, pair, position, target, heading, velocity, *, advanced, recheck):
        # Keep checking motion while waiting for other streams. If one stream
        # changed after a complete fast poll, recheck against the same anchor.
        if advanced or recheck:
            if advanced:
                self.motion_anchor = self.latest
            self.last_pair = pair
            issue = self._movement(pair, position, target, heading, velocity)
            if issue:
                return issue
        if self.yaw:
            rate = self.yaw.observe(heading, recheck=recheck)
            if rate is not None:
                self.yaw_rate_deg_s = rate
                if not within_limit(rate, self.limits.max_relative_yaw_rate_deg_s):
                    return "RELATIVE_YAW_RATE_HIGH"
        return None

    def update(self, *, now_ns, follower_ns, leader_ns, within, position, target,
               heading_error_rad, velocity=None, due=True, follower_yaw_ns=None, leader_yaw_ns=None):
        """Input positions/velocity are WORLD_FLU triples. Heading is the signed error."""
        pair = follower_ns, leader_ns
        if (type(now_ns) is not int or not all(type(t) is int and 0 <= t <= now_ns for t in pair)
                or (self.last_seen and any(t < p for t, p in zip(pair, self.last_seen)))):
            self._clear("SAMPLE_TIME_INVALID", invalid_at_ns=now_ns)
            self.last_pair = self.last_seen
            self.latest = None
            return False
        previous, self.last_seen = self.last_seen, pair
        yaw_issue = self.yaw.check((follower_yaw_ns, leader_yaw_ns), now_ns) if self.yaw else None
        previous_tick = self.last_tick
        if due and not self.yaw:
            self.last_tick = pair
        if now_ns-min(pair) > self.max_age_ns:
            rejection = "SAMPLE_STALE"
        elif not within:
            rejection = "OUTSIDE_TOLERANCE"
        elif (len(position) != 3 or len(target) != 3
              or not all(map(math.isfinite, (*position, *target, heading_error_rad)))):
            rejection = "POSE_INVALID"
        elif velocity is not None and (len(velocity) != 3 or not all(map(math.isfinite, velocity))):
            rejection = "VELOCITY_INVALID"
        elif yaw_issue:
            rejection = yaw_issue
        elif self.yaw and previous and any(t-p > self.max_gap_ns for t, p in zip(pair, previous)):
            # Measure each stream's real gaps, not the wait for the other three.
            rejection = "SAMPLE_GAP"
        else:
            rejection = None
        if rejection:
            self._clear(rejection, invalid_at_ns=now_ns if yaw_issue == "YAW_SAMPLE_TIME_INVALID" else None)
            self.last_pair, self.latest = pair, None
            return False

        advanced = _advanced(pair, self.last_pair)
        gap = False
        if self.yaw:
            # Compare with the last complete group, never a partial poll.
            new_position = _advanced(pair, self.group_position)
            complete = new_position and _advanced(self.yaw.seen, self.group_yaw)
            fresh_tick = due and (complete or self.pending_group)
            recheck = complete or fresh_tick
        else:
            # Ordinary legs and CLI retain their previous-send position check.
            complete = advanced
            fresh_tick = due and _advanced(pair, previous_tick)
            recheck = fresh_tick and self.start_group is not None
            gap = (advanced or recheck) and self.last_pair and any(
                t-p > self.max_gap_ns for t, p in zip(pair, self.last_pair))
            if gap:
                self._clear("SAMPLE_GAP")
                self.latest = None
                if not advanced:
                    self.last_pair = pair
                    return False

        rejection = self._check_motion(pair, position, target, heading_error_rad, velocity,
                                       advanced=advanced, recheck=recheck)
        if rejection:
            self._clear(rejection, keep_motion=True)
            return False
        if self.yaw:
            if not recheck:
                if not self.pending_group:
                    self.reason = "WAIT_NEW_YAW" if new_position else "WAIT_NEW_POSITION"
                return False
            # The send may use a newer pose than the fast poll. Consume
            # those amendments too, without adding a second sample.
            self.group_position, self.group_yaw = pair, self.yaw.seen
            self.pending_group = not due
        if complete or recheck:
            self.reason = ("STABLE" if self.qualified_ns is not None
                           else "SAMPLE_GAP" if gap else "STABILIZING")
        if complete:
            group = pair + self.yaw.seen if self.yaw else pair
            if self.start_group is None:
                self.start_group = group
            self.samples += 1
            self.elapsed_ns = min(t-s for t, s in zip(group, self.start_group))
        if not due or self.start_group is None:
            return False
        if not fresh_tick:
            self.reason = "WAIT_NEW_POSITION"
            return False
        if self.elapsed_ns < self.dwell_ns:
            return False
        if self.qualified_ns is None:
            self.qualified_ns = now_ns
        self.reason = "STABLE"
        return True
