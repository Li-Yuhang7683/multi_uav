"""Causal adaptive XYZ trim for the offline plant only. No access to disturbance or truth."""
from collections import deque
from math import copysign, expm1, hypot

from simulate import (DEADBAND_M, DT, FILTER_S, GAIN, GOAL, MAX_OFFSET, RATE,
                      SLOW_MPS, SLOW_MS, TICK_MS, ZERO, add, limit, mul, sub)


# The new relative drift criterion belongs to this experiment only.
MAX_FRACTION = .10
VELOCITY_WINDOW = 2*DT
DURATION = SLOW_MS/1000


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def approaching_error(error, velocity, horizon):
    """Reduce each closing component only. A prediction cannot change its sign."""
    return tuple(e-copysign(min(abs(e), horizon*abs(v)), e) if e*v > 0 else e
                 for e, v in zip(error, velocity))


class AdaptiveTrim:
    def __init__(self):
        self.offset = self.filtered = ZERO
        self.activated_ms = None
        self.state = "WAIT"
        self.errors = deque(maxlen=SLOW_MS//TICK_MS+1)
        self.accept_from_ms = 0
        self.release_axis = self.release_target = ZERO
        self.events = []
        self.quiet = False

    def _event(self, ms, state):
        self.events.append((ms, state, self.offset))
        self.state = state

    def _persistent(self, error):
        # Require both slow motion and little drift/curvature relative to the
        # current error. A zero instantaneous speed at a turning point is weak evidence.
        history = list(self.errors)
        size = hypot(*error)
        mid = history[len(history)//2]
        peak = max(hypot(*sub(e, mid)) for e in (history[0], history[-1]))/VELOCITY_WINDOW
        curvature = sub(add(history[0], history[-1]), mul(mid, 2))
        return (size > DEADBAND_M and peak <= SLOW_MPS
                and max(peak*DURATION, 2*hypot(*curvature)) <= MAX_FRACTION*size)

    def _withdraw(self, ms, error, velocity, horizon):
        # Preserve the component perpendicular to the detected outward motion.
        gap = sub(self.release_target, self.offset)
        left = hypot(*gap)
        approach = dot(velocity, self.release_axis)
        excess = -dot(error, self.release_axis)
        # Taper on the return toward the goal, including partial load changes.
        forecast = excess + max(-RATE, min(approach, RATE))*horizon
        if left <= RATE*horizon or approach > SLOW_MPS:
            rate = RATE
        else:
            rate = min(max(0., forecast/horizon), RATE)
        self.offset = add(self.offset, limit(gap, rate*DT))
        stopped = (excess <= DEADBAND_M and max(approach, rate) <= DEADBAND_M/VELOCITY_WINDOW)
        if left <= rate*DT or stopped:
            self._event(ms, "WAIT")
            self.activated_ms = None
            self.errors.clear()
            self.quiet = False
            self.accept_from_ms = ms
            self.filtered = ZERO
        return self.offset

    def _start_withdrawal(self, ms, velocity, horizon):
        # Only withdraw axes with significant movement along stored compensation.
        component = tuple(c if abs(v)*VELOCITY_WINDOW > DEADBAND_M
                          and abs(c) > DEADBAND_M and c*v > 0 else 0.
                          for v, c in zip(velocity, self.offset))
        if component == ZERO:
            return
        axis = mul(component, 1/hypot(*component))
        speed = dot(velocity, axis)
        ahead = dot(self.errors[-1], axis)
        # Require sustained opposite error for slow changes. A rapid outward
        # motion can justify withdrawal before the observed error changes sign.
        recent = sum(dot(e, axis) for e in list(self.errors)[-3:])/3
        drift = self.quiet and recent < -RATE*VELOCITY_WINDOW
        passed = speed > SLOW_MPS and ahead < -DEADBAND_M
        crossing = speed > SLOW_MPS+RATE and ahead < speed*horizon-DEADBAND_M
        if drift or passed or crossing:
            self.release_axis = axis
            self.release_target = sub(self.offset, component)
            self._event(ms, "WITHDRAW")

    def update(self, ms, sample_ms, measured):
        if sample_ms < self.accept_from_ms:
            return self.offset
        error = sub(GOAL, measured)
        self.errors.append(error)
        if len(self.errors) < self.errors.maxlen:
            return self.offset
        if self.state == "WAIT":
            if self._persistent(error):
                self.activated_ms = ms
                self._event(ms, "TRIM")
                self.filtered = error
            return self.offset

        age = (ms-sample_ms)/1000
        # Least-squares slope over five 20 Hz positions. The sign is reversed
        # since the stored values are goal minus measurement.
        velocity = mul(add(mul(sub(self.errors[0], error), 2),
                           sub(self.errors[1], self.errors[3])), 1/(10*DT))
        speed = hypot(*velocity)
        horizon = age+2*FILTER_S
        if self.state == "TRIM" and not self.quiet:
            # Once nearly stationary, detect a gentler departure as well.
            self.quiet = (max(hypot(*v) for v in self.errors) <= RATE*DURATION
                          and hypot(*sub(error, self.errors[0])) <= DEADBAND_M)
        if self.state == "TRIM" and (speed > SLOW_MPS or self.quiet):
            self._start_withdrawal(ms, velocity, horizon)
        if self.state == "WITHDRAW":
            return self._withdraw(ms, error, velocity, horizon)
        if speed > SLOW_MPS:
            self.filtered = ZERO
            return self.offset

        predicted = approaching_error(error, velocity, horizon)
        alpha = -expm1(-DT/FILTER_S)
        self.filtered = add(self.filtered, mul(sub(predicted, self.filtered), alpha))
        if hypot(*self.filtered) > DEADBAND_M:
            step = limit(mul(self.filtered, GAIN*DT), RATE*DT)
            self.offset = limit(add(self.offset, step), MAX_OFFSET)
        return self.offset
