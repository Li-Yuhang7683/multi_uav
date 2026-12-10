"""Offline synchronized smooth-stop reference generation."""

import math

from dataclasses import dataclass, replace

from formation.combined_motion import (
    add,
    scale,
    check_motion,
    MotionLimits,
)


@dataclass(frozen=True)
class PhaseStop:

    start_phase_s: float
    stop_duration_s: float
    initial_rate: float = 1.0

    def __post_init__(self):

        if not all(math.isfinite(v) for v in (
            self.start_phase_s,
            self.stop_duration_s,
            self.initial_rate,
        )):
            raise ValueError("NONFINITE_STOP_CONFIG")

        if (
            self.start_phase_s < 0
            or self.stop_duration_s <= 0
            or not 0 < self.initial_rate <= 1
        ):
            raise ValueError("INVALID_STOP_CONFIG")

    @property
    def final_phase_s(self):

        return (
            self.start_phase_s
            + 0.5
            * self.initial_rate
            * self.stop_duration_s
        )

    def sample(self, elapsed_s):

        if (
            not math.isfinite(elapsed_s)
            or elapsed_s < 0
        ):
            raise ValueError("INVALID_STOP_TIME")

        T = self.stop_duration_s
        u = min(1.0, elapsed_s / T)
        r = self.initial_rate

        phase = (
            self.start_phase_s
            + r*T*(u-u**3+0.5*u**4)
        )

        rate = r*(1-3*u**2+2*u**3)

        rate_dot = r*(-6*u+6*u**2)/T

        return (
            phase,
            rate,
            rate_dot,
            elapsed_s >= T,
        )


def retime_state(state, rate, rate_dot):

    return replace(
        state,

        velocity=scale(
            state.velocity,
            rate,
        ),

        acceleration=add(
            scale(
                state.acceleration,
                rate**2,
            ),
            scale(
                state.velocity,
                rate_dot,
            ),
        ),

        yaw_rate_rad_s=(
            state.yaw_rate_rad_s * rate
        ),

        yaw_acceleration_rad_s2=(
            state.yaw_acceleration_rad_s2
            * rate**2
            + state.yaw_rate_rad_s
            * rate_dot
        ),
    )


def sample_stop(base_plan, stop, elapsed_s):

    phase, rate, rate_dot, finished = (
        stop.sample(elapsed_s)
    )

    if stop.final_phase_s > base_plan.duration:
        raise ValueError("INSUFFICIENT_REMAINING_PATH")

    original = base_plan.sample(
        min(phase, base_plan.duration)
    )

    return replace(
        original,

        leader=retime_state(
            original.leader,
            rate,
            rate_dot,
        ),

        follower=retime_state(
            original.follower,
            rate,
            rate_dot,
        ),
    )


def build_checked_stop(
    base_plan,
    start_phase_s,
    guard,
    limits=MotionLimits(),
    *,
    initial_rate=1.0,
    sample_interval_s=0.02,
):

    if not (
        math.isfinite(sample_interval_s)
        and sample_interval_s > 0
    ):
        raise ValueError("INVALID_SAMPLE_INTERVAL")

    if not (
        0 <= start_phase_s <= base_plan.duration
    ):
        raise ValueError("INVALID_START_PHASE")

    # Try stopping durations from 0.50 to 4.00 s.
    # Select the first sampled feasible candidate.
    for i in range(15):

        duration = 0.50 + 0.25*i

        stop = PhaseStop(
            start_phase_s,
            duration,
            initial_rate,
        )

        if stop.final_phase_s > base_plan.duration:
            continue

        count = math.ceil(
            duration/sample_interval_s
        )

        if count > 20000:
            raise ValueError("TOO_MANY_SAMPLES")

        accepted = True

        for j in range(count+1):

            t = min(
                j*sample_interval_s,
                duration,
            )

            motion = sample_stop(
                base_plan,
                stop,
                t,
            )

            result = check_motion(
                motion,
                guard,
                limits,
            )

            if not result.accepted:

                accepted = False
                break

        if accepted:
            return stop

    raise ValueError("NO_FEASIBLE_SMOOTH_STOP")
