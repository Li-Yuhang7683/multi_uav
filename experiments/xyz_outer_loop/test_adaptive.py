"""Checks for the fourth, simulator-only policy."""
from dataclasses import replace
import math
from random import Random
import unittest

from adaptive import AdaptiveTrim, approaching_error
from report import EXTRA, diagnostics
from simulate import (CASES, DELAY_PATHS, DT, GOAL, LOW, MAX_OFFSET, RATE, ZERO, add,
                      metrics, rollout, simulate)

CASES_BY_NAME = {case.name: case for case in CASES+EXTRA}


def run_case(name, omega=4., delay=100, path="outer", step=5):
    case = CASES_BY_NAME[name]
    trim = AdaptiveTrim()
    trace = rollout(case, trim, omega, delay, delay_path=path, step_ms=step)
    result = metrics(trace)
    result.update(diagnostics(case, trace, result, trim.events))
    return trace, result, trim.events


class NoisyFeedback(AdaptiveTrim):
    """Add independent bounded jitter to each outer-loop input at 20 Hz."""
    def __init__(self, seed, bound_mm):
        super().__init__()
        self.random = Random(seed)
        self.bound = bound_mm/1000

    def update(self, ms, sample_ms, measured):
        noise = tuple(self.random.uniform(-self.bound, self.bound) for _ in measured)
        return super().update(ms, sample_ms, add(measured, noise))


class AdaptiveTests(unittest.TestCase):
    def test_prediction_never_flips_or_enlarges_error(self):
        for v in (-.1, 0., .1):
            error = (.02, 0., -.05)
            projected = approaching_error(error, (v, v, v), .4)
            for a, b in zip(error, projected):
                self.assertLessEqual(abs(b), abs(a))
                self.assertGreaterEqual(a*b, 0.)
                if a*v <= 0:
                    self.assertEqual(a, b)

    def test_wait_for_post_endpoint_samples(self):
        for d in (0, 75, 200):
            _, m, _ = run_case("low_hold", delay=d)
            first_tick = math.ceil(d/50)*50
            self.assertAlmostEqual(m["activation_s"], (first_tick+200)/1000)
            self.assertAlmostEqual(m["first_trim_s"], (first_tick+250)/1000)

    def test_no_motion_or_turning_point_trim(self):
        for name in ("clean", "transient"):
            for path in DELAY_PATHS:
                for omega in (2.5, 6.):
                    actual, m, events = run_case(name, omega, 200, path)
                    self.assertEqual(events, [])
                    self.assertIsNone(m["first_trim_s"])
                    self.assertEqual(m["max_trim_mm"], 0.)
                    self.assertEqual(actual, simulate(CASES_BY_NAME[name], "base",
                                                      omega, 200, delay_path=path))

    def test_persistent_xyz(self):
        for name in ("z_bias", "xyz_bias", "low_hold", "diagonal"):
            run, m, events = run_case(name)
            self.assertEqual([state for _, state, _ in events], ["TRIM"])
            self.assertLess(m["settle_s"], 3.5)
            self.assertLess(m["settle_5mm_s"], 5.)
            self.assertLess(m["final_norm_mm"], 1.)
            self.assertLess(m["rebound_mm"], 1.)
            self.assertTrue(all(p.offset == ZERO for p in run if p.ms < 0))

    def test_vector_limits_and_saturation(self):
        for case in (replace(CASES[0], plant=(-.15, .08, -.09)), CASES_BY_NAME["xy"],
                     CASES_BY_NAME["early"], CASES_BY_NAME["mixed"]):
            run = rollout(case, AdaptiveTrim())
            last = ZERO
            for p in run:
                self.assertLessEqual(math.hypot(*p.offset), MAX_OFFSET+1e-12)
                self.assertLessEqual(math.dist(p.offset, last), RATE*DT+1e-12)
                if p.ms % 50:
                    self.assertEqual(last, p.offset)
                last = p.offset
            if math.hypot(*case.plant) > MAX_OFFSET:
                self.assertAlmostEqual(math.hypot(*last), MAX_OFFSET)

    def test_no_knowledge_of_release(self):
        for delay in (0, 100, 200):
            persistent, _, _ = run_case("z_bias", delay=delay)
            released, m, _ = run_case("release", delay=delay)
            for a, b in zip(persistent, released):
                if b.ms <= 8000+delay:
                    self.assertEqual(a.offset, b.offset)
                    self.assertEqual(a.measured, b.measured)
            self.assertGreater(m["withdraw_s"], 8+delay/1000)

    def test_withdraw_only_parallel_component(self):
        run, m, events = run_case("mixed")
        self.assertEqual([state for _, state, _ in events], ["TRIM", "WITHDRAW", "WAIT"])
        self.assertLess(m["post_max_xy_mm"], 1.)
        self.assertLess(m["final_norm_mm"], 1.)
        self.assertLess(math.dist(run[-1].offset, (.009, .026, 0.)), .001)
        self.assertAlmostEqual(run[-1].offset[2], 0.)
        self.assertFalse(run[-1].active)

    def test_release_scored_in_the_correct_direction(self):
        for name in ("early", "release", "reverse", "mixed", "partial", "gradual", "xy"):
            case = CASES_BY_NAME[name]
            _, m, _ = run_case(name)
            ref = simulate(case, "slow")
            old = diagnostics(case, ref, metrics(ref), [])
            self.assertLess(m["post_peak_mm"], old["post_peak_mm"])
            self.assertLessEqual(m["post_settle_s"], old["post_settle_s"])
            self.assertLess(m["final_norm_mm"], 1.)
            if name == "reverse":
                self.assertAlmostEqual(m["post_peak_mm"], m["below_mm"])
            if name == "partial":
                self.assertLess(abs(m["final_z_mm"]), 1.)
            if name == "gradual":
                self.assertEqual(m["post_settle_s"], 0.)

    def test_oscillation_does_not_trigger_early_withdrawal(self):
        for name in ("reverse", "mixed", "release", "xy"):
            _, m, events = run_case(name, 6., 200, "both")
            self.assertGreater(m["withdraw_s"], 8.2)
            self.assertEqual(sum(state == "WITHDRAW" for _, state, _ in events), 1)
            self.assertLess(m["post_settle_s"], 2.5)
            self.assertLess(m["final_norm_mm"], 1.)

    def test_bounded_feedback_noise(self):
        for name in ("clean", "z_bias", "release"):
            for bound in (.5, 1., 2.):
                for seed in (*range(8), *range(101, 117)):
                    with self.subTest(case=name, bound=bound, seed=seed):
                        trim = NoisyFeedback(seed, bound)
                        m = metrics(rollout(CASES_BY_NAME[name], trim))
                        self.assertIsNotNone(m["settle_s"])
                        self.assertLess(m["final_norm_mm"], 5.)
                        if name == "clean":
                            self.assertFalse(trim.events)
                        withdrawals = [t for t, state, _ in trim.events if state == "WITHDRAW"]
                        if name == "release":
                            self.assertTrue(withdrawals)
                            self.assertGreater(withdrawals[0], 8100)
                        else:
                            self.assertFalse(withdrawals)

    def test_sensor_and_plant_offset_are_indistinguishable(self):
        static = CASES_BY_NAME["low_hold"]
        biased = replace(static, plant=ZERO, sensor=LOW, initial_error=ZERO)
        a, b = (rollout(c, AdaptiveTrim()) for c in (static, biased))
        for good, bad in zip(a, b):
            self.assertAlmostEqual(math.dist(good.measured, bad.measured), 0.)
            self.assertAlmostEqual(math.dist(good.command, bad.command), 0.)
            self.assertAlmostEqual(math.dist(good.actual, bad.actual), .082)
        self.assertIsNone(metrics(b)["settle_s"])
        self.assertGreater(metrics(b)["final_norm_mm"], 80.)

    def test_paired_time_refinement(self):
        for name in ("z_bias", "release", "partial", "gradual"):
            coarse, fine = (run_case(name, 6., 200, "both", dt) for dt in (5, 1))
            self.assertEqual([e[:2] for e in coarse[2]], [e[:2] for e in fine[2]])
            for key in ("settle_s", "settle_5mm_s"):
                self.assertAlmostEqual(coarse[1][key], fine[1][key], delta=.005001)
            self.assertAlmostEqual(coarse[1]["rebound_mm"], fine[1]["rebound_mm"], delta=.05)


if __name__ == "__main__":
    unittest.main()
