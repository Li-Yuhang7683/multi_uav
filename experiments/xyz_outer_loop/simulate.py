"""Isolated XYZ setpoint experiment. No vehicle, vision, network or project imports.

All vectors use metres in a fixed, Z-up frame. The simulator alone knows the
true position and injected disturbances. Only delayed measurements reach Trim.
"""
from dataclasses import dataclass
from math import cos, exp, expm1, hypot, sin, sqrt

Vec = tuple[float, float, float]
ZERO = (0., 0., 0.)
START = (2., 0., 1.3)
GOAL = (2., 0., .5)
LOW = (0., 0., -.082)
HISTORY = (-.009, -.026, -.082)
TICK_MS = 50
DT = TICK_MS / 1000
SPEED = .3
HOLD_MS = 15_000
FREQUENCIES = (2.5, 4., 6.)  # synthetic closed-loop natural frequencies, rad/s
DAMPING = .8
DELAYS_MS = (0, 50, 100, 150, 200)
MODES = ("base", "immediate", "slow")
DELAY_PATHS = ("outer", "both")
# Standalone copy of the existing *offline preview* magnitudes, converted to SI.
GAIN, FILTER_S, DEADBAND_M, RATE, MAX_OFFSET = 1.2, .15, .001, .03, .1
SLOW_MPS, SLOW_MS = .05, 200  # experimental onset criterion, not a flight setting


def add(a, b):
    return a[0]+b[0], a[1]+b[1], a[2]+b[2]


def sub(a, b):
    return a[0]-b[0], a[1]-b[1], a[2]-b[2]


def mul(a, k):
    return a[0]*k, a[1]*k, a[2]*k


def limit(a, radius):
    n = hypot(*a)
    return a if n <= radius else mul(a, radius/n)


def nominal_path(start):
    """20 Hz straight-line interpolation. Includes the initial hold at t=0."""
    path = [start]
    while path[-1] != GOAL:
        delta = sub(GOAL, path[-1])
        path.append(GOAL if hypot(*delta) <= SPEED*DT
                    else add(path[-1], mul(delta, SPEED*DT/hypot(*delta))))
    return path


@dataclass(frozen=True)
class Case:
    name: str
    title: str
    plant: Vec = ZERO
    sensor: Vec = ZERO
    start: Vec = START
    initial_error: Vec = ZERO
    release_ms: int | None = None  # relative to nominal completion
    fade_ms: int = 0
    remaining: Vec = ZERO


CASES = (
    Case("z_bias", "下降 · 持续低 82 mm", plant=LOW),
    Case("xyz_bias", "下降 · 三轴持续偏差", plant=HISTORY),
    Case("clean", "下降 · 仅惯性和延迟"),
    Case("low_hold", "末端已低 82 mm · 持续偏差", plant=LOW, start=GOAL, initial_error=LOW),
    Case("transient", "末端已低 82 mm · 自然恢复", start=GOAL, initial_error=LOW),
    Case("sensor", "下降 · 仅外环测量偏低 82 mm", sensor=LOW),
    Case("release", "下降 · 末端 8 秒后撤去偏差", plant=LOW, release_ms=8000),
    Case("diagonal", "斜向移动 · 三轴持续偏差", plant=HISTORY, start=(1.4, -.4, 1.3)),
)


@dataclass
class Trim:
    """Integral trim with a filtered error, vector slew limit and bounded state."""
    mode: str
    offset: Vec = ZERO
    filtered: Vec | None = None
    last: Vec | None = None
    slow_ms: int = 0
    activated_ms: int | None = None

    def update(self, t_ms, sample_ms, measured):
        # Both timestamps are relative to the end of the nominal path.
        if t_ms < 0 or self.mode == "base":
            return ZERO
        if self.activated_ms is None:
            if self.mode == "slow":
                if sample_ms < 0:
                    return ZERO
                if self.last is not None and hypot(*sub(measured, self.last)) <= SLOW_MPS * DT:
                    self.slow_ms += TICK_MS
                else:
                    self.slow_ms = 0
                self.last = measured
                if self.slow_ms < SLOW_MS:
                    return ZERO
            self.activated_ms = t_ms
            self.filtered = sub(GOAL, measured)  # prime only once
            return ZERO

        error = sub(GOAL, measured)
        alpha = -expm1(-DT/FILTER_S)
        self.filtered = add(self.filtered, mul(sub(error, self.filtered), alpha))
        if hypot(*self.filtered) > DEADBAND_M:
            step = limit(mul(self.filtered, GAIN*DT), RATE*DT)
            self.offset = limit(add(self.offset, step), MAX_OFFSET)
        return self.offset


def transition(omega, step_ms):
    """Exact position/velocity transition for a held equilibrium over one step."""
    dt = step_ms/1000
    decay = DAMPING*omega
    wd = omega*sqrt(1-DAMPING**2)
    c = exp(-decay*dt)*cos(wd*dt)
    s = exp(-decay*dt)*sin(wd*dt)/wd
    return c+decay*s, s, -omega**2*s, c-decay*s


def propagate(matrix, p, v, equilibrium):
    a, b, c, d = matrix
    dx = sub(p, equilibrium)
    return add(equilibrium, add(mul(dx, a), mul(v, b))), add(mul(dx, c), mul(v, d))


def propagate_delayed(omega, dt, p, v, equilibrium, delayed_position):
    """Sensitivity case: delayed position in the inner loop, current velocity.

    Hold the delayed position at its interpolated midpoint over dt. Integrate
    the resulting first-order velocity equation and its position integral.
    """
    rate = 2*DAMPING*omega
    response = -expm1(-rate*dt)
    dv = sub(mul(sub(equilibrium, delayed_position), omega**2/rate), v)
    dx = add(mul(v, dt), mul(dv, dt-response/rate))
    return add(p, dx), add(v, mul(dv, response))


@dataclass(frozen=True, slots=True)
class Sample:
    ms: int  # relative to nominal completion
    nominal: Vec
    command: Vec
    actual: Vec
    velocity: Vec
    measured: Vec
    offset: Vec
    active: bool


def simulate(case, mode, omega=4., delay_ms=100, *, delay_path="outer", step_ms=5, hold_ms=HOLD_MS):
    if mode not in MODES:
        raise ValueError("Invalid trim mode")
    return rollout(case, Trim(mode), omega, delay_ms, delay_path=delay_path,
                   step_ms=step_ms, hold_ms=hold_ms)


def rollout(case, trim, omega=4., delay_ms=100, *, delay_path="outer", step_ms=5, hold_ms=HOLD_MS):
    """One common plant. The supplied policy receives only timestamps and feedback."""
    if (delay_path not in DELAY_PATHS
            or not (0 < omega < float("inf")) or step_ms <= 0
            or TICK_MS % step_ms or delay_ms < 0 or delay_ms % step_ms
            or hold_ms < 0 or hold_ms % step_ms):
        raise ValueError("Invalid mode, frequency or sampling grid")
    path = nominal_path(case.start)
    end_ms = (len(path)-1)*TICK_MS
    matrix = transition(omega, step_ms)
    lag = delay_ms//step_ms
    p, v = add(case.start, case.initial_error), ZERO
    readings = []
    samples = []
    for ms in range(-end_ms, hold_ms+1, step_ms):
        if ms % TICK_MS == 0:
            nominal = path[min(ms+end_ms, end_ms)//TICK_MS]
            # Ramp the bias along the UNCORRECTED path, identical for all modes.
            progress = 1. if ms >= 0 else hypot(*sub(nominal, case.start))/hypot(*sub(GOAL, case.start))
            load = mul(case.plant, progress)
            if case.release_ms is not None and ms >= case.release_ms:
                elapsed = ms-case.release_ms
                if elapsed >= case.fade_ms:
                    load = case.remaining
                else:
                    load = add(load, mul(sub(case.remaining, load), elapsed/case.fade_ms))
            measurement_bias = mul(case.sensor, progress)
        readings.append(add(p, measurement_bias))
        # Assume stationary prehistory before the first simulated sample.
        delayed_index = len(readings)-1-lag
        measured = readings[max(0, delayed_index)]
        if ms % TICK_MS == 0:
            offset = trim.update(ms, ms-delay_ms, measured)
            command = add(nominal, offset)
            equilibrium = add(command, load)
        samples.append(Sample(ms, nominal, command, p, v, measured, offset,
                              trim.activated_ms is not None))
        if delay_path == "both" and lag:
            # Both endpoints are already in history, even with a one-step lag.
            left = samples[max(0, delayed_index)].actual
            right = samples[max(0, delayed_index+1)].actual
            midpoint = mul(add(left, right), .5)
            p, v = propagate_delayed(omega, step_ms/1000, p, v, equilibrium, midpoint)
        else:
            p, v = propagate(matrix, p, v, equilibrium)
    return samples


def settling_s(samples, inside):
    """First time after the last violation, with at least 1 s left to observe."""
    last = next((i for i in range(len(samples)-1, -1, -1)
                 if not inside(samples[i])), -1)
    if last+1 < len(samples) and samples[-1].ms-samples[last+1].ms >= 1000:
        return samples[last+1].ms/1000
    return None


def in_band(p):
    # Include the same absolute floating-point allowance as relative_tolerance.
    return (hypot(p[0]-GOAL[0], p[1]-GOAL[1]) <= .05+1e-12
            and abs(p[2]-GOAL[2]) <= .03+1e-12)


def metrics(samples):
    tail = [s for s in samples if s.ms >= 0]
    last = tail[-1]
    errors = [sub(s.actual, GOAL) for s in tail if s.ms >= last.ms-2000]
    z = [s.actual[2]-GOAL[2] for s in tail]
    first_low = next((i for i, e in enumerate(z) if e < -1e-12), len(z))
    actual = sub(last.actual, GOAL)
    measured = sub(last.measured, GOAL)
    return dict(
        nominal_duration_s=-samples[0].ms/1000,
        activation_s=next((s.ms/1000 for s in tail if s.active), None),
        first_entry_s=next((s.ms/1000 for s in tail if in_band(s.actual)), None),
        settle_s=settling_s(tail, lambda s: in_band(s.actual)),
        settle_5mm_s=settling_s(tail, lambda s: hypot(*sub(s.actual, GOAL)) <= .005),
        measured_settle_s=settling_s(tail, lambda s: in_band(s.measured)),
        below_mm=max(0., -min(z))*1000,
        rebound_mm=max(0., max(z[first_low:], default=0.))*1000,
        max_xy_mm=max(hypot(s.actual[0]-GOAL[0], s.actual[1]-GOAL[1]) for s in tail)*1000,
        final_x_mm=actual[0]*1000, final_y_mm=actual[1]*1000, final_z_mm=actual[2]*1000,
        final_norm_mm=hypot(*actual)*1000,
        measured_z_mm=measured[2]*1000, measured_norm_mm=hypot(*measured)*1000,
        tail_rms_mm=sqrt(sum(hypot(*e)**2 for e in errors)/len(errors))*1000,
        max_trim_mm=max(hypot(*s.offset) for s in tail)*1000,
        peak_speed_mps=max(hypot(*s.velocity) for s in samples),
    )
