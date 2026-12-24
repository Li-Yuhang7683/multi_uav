"""Pure, deterministic checks for the isolated model and its measurements."""
from dataclasses import replace
import math
import unittest

import simulate as s


class SimulationTests(unittest.TestCase):
    def test_reference(self):
        path = s.nominal_path(s.START)
        self.assertEqual(len(path)-1, 54)
        self.assertEqual(path[-1], s.GOAL)
        self.assertAlmostEqual(path[-2][2], .505)
        for start in (s.START, s.CASES[-1].start):
            path = s.nominal_path(start)
            self.assertAlmostEqual(sum(map(math.dist, path, path[1:])), math.dist(start, s.GOAL))
            self.assertLessEqual(max(map(math.dist, path, path[1:])), .015+1e-12)

    def test_analytic_transient(self):
        # At the first peak of a damped step the velocity vanishes.
        omega = 4.
        ratio = math.sqrt(1-s.DAMPING**2)
        t_peak = math.pi/(omega*ratio)
        expected = 82*math.exp(-math.pi*s.DAMPING/ratio)
        p, v = s.propagate(s.transition(omega, t_peak*1000), s.LOW, s.ZERO, s.ZERO)
        self.assertAlmostEqual(p[2]*1000, expected, places=10)
        self.assertAlmostEqual(v[2], 0.)
        stats = s.metrics(s.simulate(s.CASES[4], "base"))
        self.assertAlmostEqual(stats["rebound_mm"], expected, places=3)

    def test_causal_delay(self):
        for delay in (0, 75, 200):
            run = s.simulate(s.CASES[1], "immediate", delay_ms=delay)
            for i, x in enumerate(run):
                self.assertEqual(x.measured, run[max(i-delay//5, 0)].actual)
            if not delay:
                self.assertEqual(run, s.simulate(s.CASES[1], "immediate",
                                                 delay_ms=0, delay_path="both"))

    def test_matched_runs(self):
        for path in s.DELAY_PATHS:
            base, fast, slow = [s.simulate(s.CASES[-1], mode, delay_path=path)
                                for mode in s.MODES]
            for a, b, c in zip(base, fast, slow):
                self.assertEqual(a.nominal, b.nominal)
                self.assertEqual(a.nominal, c.nominal)
                self.assertEqual(a.command, a.nominal)
                if a.ms <= 0:
                    self.assertEqual(a.actual, b.actual)
                    self.assertEqual(a.actual, c.actual)
                    self.assertEqual(b.offset, s.ZERO)
                    self.assertEqual(c.offset, s.ZERO)

    def test_trim_bounds_and_unwind(self):
        trim = s.Trim("immediate")
        for n in range(180):
            prev = trim.offset
            trim.update(n*50, n*50, (1., -1., 0.))
            self.assertLessEqual(math.dist(prev, trim.offset), .0015+1e-12)
            self.assertLessEqual(math.hypot(*trim.offset), .1+1e-12)
        self.assertAlmostEqual(math.hypot(*trim.offset), .1)
        for n in range(180, 195):
            trim.update(n*50, n*50, (3., 1., 1.))
        self.assertLess(math.hypot(*trim.offset), .09)

    def test_slow_onset_uses_only_post_endpoint_intervals(self):
        run = s.simulate(s.CASES[3], "slow", delay_ms=100)
        self.assertEqual(next(x.ms for x in run if x.active), 300)
        self.assertEqual(next(x.ms for x in run if x.offset != s.ZERO), 350)
        moving = s.Trim("slow")
        for t in range(0, 450, 50):
            moving.update(t, t, s.GOAL if t < 200 else s.START)
            self.assertEqual(moving.activated_ms, 400 if t == 400 else None)

    def test_no_false_settling(self):
        self.assertTrue(s.in_band((2.03, .04, .53)))
        self.assertFalse(s.in_band((2.04, .04, .5)))
        self.assertFalse(s.in_band((2., 0., .4699)))
        run = s.simulate(s.CASES[0], "base")
        m = s.metrics(run)
        self.assertIsNotNone(m["first_entry_s"])
        self.assertIsNone(m["settle_s"])
        self.assertIsNone(s.settling_s(run[-200:], lambda x: True))
        self.assertEqual(s.settling_s(run[-201:], lambda x: True), 14.)

    def test_persistent_and_temporary_low(self):
        for i in (0, 1, 3, 7):
            case = s.CASES[i]
            base = s.metrics(s.simulate(case, "base"))
            slow = s.metrics(s.simulate(case, "slow"))
            self.assertAlmostEqual(base["final_z_mm"], -82., places=6)
            self.assertAlmostEqual(base["final_norm_mm"], math.hypot(*case.plant)*1000)
            self.assertIsNone(base["settle_s"])
            self.assertLess(slow["settle_s"], 4)
            self.assertLess(slow["final_norm_mm"], 1.)
        transient = [s.metrics(s.simulate(s.CASES[4], mode)) for mode in s.MODES]
        self.assertGreater(transient[1]["rebound_mm"], transient[0]["rebound_mm"]+20)
        self.assertLess(transient[2]["rebound_mm"], 2)

    def test_offset_cannot_distinguish_actuation_and_measurement_bias(self):
        case = replace(s.CASES[3], plant=s.ZERO, initial_error=s.ZERO, sensor=s.LOW)
        good, bad = [s.simulate(c, "slow") for c in (s.CASES[3], case)]
        for a, b in zip(good, bad):
            self.assertAlmostEqual(math.dist(a.measured, b.measured), 0.)
            self.assertAlmostEqual(b.actual[2]-a.actual[2], .082)
        m = s.metrics(bad)
        self.assertIsNone(m["settle_s"])
        self.assertIsNotNone(m["measured_settle_s"])

    def test_time_refinement(self):
        for path in s.DELAY_PATHS:
            def run(step):
                return s.simulate(s.CASES[6], "slow", 6., 200, delay_path=path, step_ms=step)
            coarse, fine = run(5), run(1)
            diff = max(math.dist(a.actual, b.actual) for a, b in zip(coarse, fine[::5]))
            self.assertLess(diff, 1e-5)
            self.assertAlmostEqual(s.metrics(coarse)["settle_s"], s.metrics(fine)["settle_s"],
                                   delta=.005)

    def test_invalid_sampling_grid(self):
        for bad in (dict(delay_ms=-5), dict(step_ms=3), dict(delay_ms=2), dict(omega=0.)):
            with self.assertRaises(ValueError):
                s.simulate(s.CASES[0], "base", **bad)


if __name__ == "__main__":
    unittest.main()
