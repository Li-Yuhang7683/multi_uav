"""Sample-level final arrival tests, with no transport, vision source or clock."""
from dataclasses import replace
from itertools import permutations
import math
import unittest

from controller.final_arrival import FinalArrivalGate, FinalArrivalLimits, FinalYawLimits


MS = 1_000_000
ORIGIN = (0., 0., 0.)


class FinalArrivalTests(unittest.TestCase):
    def setUp(self):
        self.gate = FinalArrivalGate()

    def observe(self, now, **changes):
        args = dict(now_ns=now, follower_ns=now, leader_ns=now, within=True,
                    position=ORIGIN, target=ORIGIN, heading_error_rad=0.)
        return self.gate.update(**dict(args, **changes))

    def test_dwell_is_sample_time_and_exact_boundary_is_inclusive(self):
        for i in range(20):
            self.assertFalse(self.observe(i*50*MS))
        self.assertFalse(self.observe(1000*MS, follower_ns=1000*MS-1))
        self.assertEqual(self.gate.elapsed_ns, 1000*MS-1)
        self.assertTrue(self.observe(1000*MS+1, follower_ns=1000*MS))
        self.assertEqual(self.gate.stable_s, 1.)
        self.assertEqual(self.gate.qualified_ns, 1000*MS+1)
        self.assertFalse(self.observe(1050*MS, follower_ns=1000*MS))
        self.assertEqual(self.gate.reason, "WAIT_NEW_POSITION")
        self.assertTrue(self.observe(1100*MS))
        self.assertEqual(self.gate.qualified_ns, 1000*MS+1)

    def test_repeating_either_timestamp_cannot_advance_arrival(self):
        for key in ("follower_ns", "leader_ns"):
            with self.subTest(key=key):
                self.gate.reset()
                self.observe(0)
                self.observe(50*MS)
                for t in (75*MS, 100*MS, 150*MS):
                    self.assertFalse(self.observe(t, **{key: 50*MS}))
                    self.assertEqual(self.gate.samples, 2)
                    self.assertEqual(self.gate.elapsed_ns, 50*MS)
                self.assertFalse(self.observe(150*MS+1, **{key: 50*MS}))
                self.assertEqual(self.gate.reason, "SAMPLE_STALE")
                self.assertEqual(self.gate.samples, 0)
                self.assertFalse(self.observe(200*MS))
                self.assertEqual(self.gate.elapsed_ns, 0)

    def test_alternating_duplicates_across_due_ticks_cannot_unlock_a_fresh_tag(self):
        for first, second in (("follower_ns", "leader_ns"), ("leader_ns", "follower_ns")):
            with self.subTest(first=first):
                self.gate.reset()
                for i in range(21):
                    self.observe(i*50*MS)
                self.assertTrue(self.gate.qualified_ns)
                self.assertFalse(self.observe(1050*MS, **{first: 1000*MS}))
                self.assertFalse(self.observe(1075*MS, due=False, **{second: 1050*MS}))
                self.assertFalse(self.observe(1100*MS, **{second: 1050*MS}))
                self.assertEqual(self.gate.reason, "WAIT_NEW_POSITION")
                self.assertTrue(self.observe(1150*MS))

    def test_gap_at_limit_is_valid_one_ns_over_restarts(self):
        for i in range(11):
            self.assertIs(self.observe(i*100*MS), i == 10)
        self.assertFalse(self.observe(1100*MS+1))
        self.assertEqual(self.gate.reason, "SAMPLE_GAP")
        self.assertIsNone(self.gate.qualified_ns)
        self.assertEqual(self.gate.samples, 1)
        self.assertEqual(self.gate.stable_s, 0.)

    def test_asynchronous_updates_count_once_and_only_a_due_tick_can_qualify(self):
        self.assertFalse(self.observe(10*MS, due=False))
        for t in range(60, 1051, 50):
            self.assertFalse(self.observe(t*MS, leader_ns=(t-50)*MS, due=False))
            self.assertFalse(self.observe((t+5)*MS, follower_ns=t*MS, leader_ns=t*MS, due=False))
        self.assertIsNone(self.gate.qualified_ns)
        self.assertTrue(self.observe(1020*MS, follower_ns=1010*MS, leader_ns=1010*MS))
        self.assertEqual(self.gate.samples, 21)
        self.assertFalse(self.observe(1070*MS, follower_ns=1010*MS, leader_ns=1010*MS))
        self.assertEqual(self.gate.reason, "WAIT_NEW_POSITION")

    def test_partial_update_after_fast_poll_does_not_mask_motion_at_deadline(self):
        for change, reason in (
            (dict(leader_ns=1000*MS, position=(.035, 0, 0)), "RELATIVE_SPEED_HIGH"),
            (dict(follower_ns=1000*MS, target=(.035, 0, 0)), "RELATIVE_SPEED_HIGH"),
            (dict(leader_ns=1000*MS, velocity=(.6, 0, 0)), "RELATIVE_SPEED_HIGH"),
            (dict(leader_ns=1000*MS, follower_ns=1000*MS, heading_error_rad=math.radians(3)),
             "RELATIVE_YAW_RATE_HIGH"),
            (dict(leader_ns=1000*MS, position=(.0001, 0, 0)), "STABLE"),
        ):
            with self.subTest(change=change):
                self.gate.reset()
                for i in range(20):
                    self.observe(i*50*MS)
                self.assertFalse(self.observe(1000*MS, due=False))
                self.assertEqual(self.gate.samples, 21)
                self.assertIs(self.observe(1005*MS, **change), reason == "STABLE")
                self.assertEqual(self.gate.reason, reason)
                self.assertEqual(self.gate.samples, 21 if reason == "STABLE" else 0)
                if reason == "STABLE":
                    self.assertFalse(self.observe(1055*MS, follower_ns=1005*MS))
                    self.assertEqual(self.gate.reason, "WAIT_NEW_POSITION")

    def test_bad_or_reversed_sample_invalidates_window_without_replaying_previous_pair(self):
        for bad in (dict(follower_ns=-1), dict(leader_ns=101*MS), dict(follower_ns=True),
                    dict(leader_ns=49*MS), dict(follower_ns=49*MS),
                    dict(position=(math.nan,0.,0.)), dict(heading_error_rad=math.inf),
                    dict(target=(0,0)), dict(velocity=(0.,-math.inf,0.))):
            with self.subTest(bad=bad):
                self.gate.reset()
                self.observe(0)
                self.observe(50*MS)
                self.assertFalse(self.observe(100*MS, **bad))
                self.assertEqual(self.gate.samples, 0)
                self.assertIsNone(self.gate.qualified_ns)
                self.assertFalse(self.observe(150*MS))
                self.assertEqual(self.gate.samples, 1)

    def test_crossing_with_constant_distance_or_heading_magnitude_resets_window(self):
        self.observe(0, position=(.02,0,0))
        self.assertFalse(self.observe(50*MS, position=(-.02,0,0)))
        self.assertEqual(self.gate.reason, "RELATIVE_SPEED_HIGH")
        self.assertAlmostEqual(self.gate.speed_mps, .8)
        self.gate.reset()
        self.observe(0, heading_error_rad=math.radians(1))
        self.assertFalse(self.observe(50*MS, heading_error_rad=math.radians(-1)))
        self.assertEqual(self.gate.reason, "RELATIVE_YAW_RATE_HIGH")
        self.assertAlmostEqual(self.gate.yaw_rate_deg_s, 40.)

    def test_measured_velocity_and_change_of_relative_error_are_both_checked(self):
        for vel, reason in (((.05,0,0), "STABILIZING"), ((.050001,0,0), "RELATIVE_SPEED_HIGH")):
            self.gate.reset()
            self.observe(0)
            self.observe(50*MS, velocity=vel)
            self.assertEqual(self.gate.reason, reason)
        self.gate.reset()
        self.observe(0)
        self.observe(50*MS, velocity=ORIGIN, position=(.0025,0,0),
                     heading_error_rad=math.radians(.25))
        self.assertEqual(self.gate.samples, 2)
        self.observe(100*MS, velocity=ORIGIN, position=(.005001,0,0))
        self.assertEqual(self.gate.reason, "RELATIVE_SPEED_HIGH")
        self.observe(150*MS, velocity=ORIGIN, position=(.005001,0,0),
                     heading_error_rad=math.radians(.250001))
        self.assertEqual(self.gate.reason, "RELATIVE_YAW_RATE_HIGH")

    def test_co_motion_in_xyz_can_be_stable_above_world_speed_limit(self):
        velocity = (.11, -.07, .09)
        for i in range(22):
            pos = tuple(i*.05*v for v in velocity)
            self.assertIs(self.observe(i*50*MS, position=pos, target=pos, velocity=velocity),
                          i == 21)
            if not i:
                self.assertEqual(self.gate.reason, "WAIT_TARGET_VELOCITY")
        self.assertAlmostEqual(self.gate.speed_mps, 0.)
        self.assertEqual(self.gate.stable_s, 1.)

    def test_distinct_samples_required_even_with_short_positive_dwell(self):
        self.gate = FinalArrivalGate(FinalArrivalLimits(dwell_s=.001))
        self.assertFalse(self.observe(0))
        self.assertFalse(self.observe(50*MS, follower_ns=0, leader_ns=0))
        self.assertTrue(self.observe(100*MS))
        self.gate.reset()
        self.assertIsNone(self.gate.qualified_ns)
        self.assertEqual(self.gate.samples, 0)

    def test_parameters_are_finite_positive_and_independent_of_hover(self):
        default = FinalArrivalLimits()
        self.assertEqual((default.dwell_s, default.max_gap_ms, default.max_relative_speed_mps,
                          default.max_relative_yaw_rate_deg_s), (1., 100., .05, 5.))
        for field in vars(default):
            for bad in (True, 0, -1, math.inf, math.nan, "1"):
                with self.subTest(field=field, bad=bad), self.assertRaises(ValueError):
                    replace(default, **{field: bad})


class FinalYawTests(unittest.TestCase):
    def setUp(self):
        self.gate = FinalArrivalGate(FinalArrivalLimits(dwell_s=.05), yaw_limits=FinalYawLimits())

    def tick(self, t, **changes):
        args = dict(now_ns=t, follower_ns=t, leader_ns=t, follower_yaw_ns=t, leader_yaw_ns=t,
                    within=True, position=ORIGIN, target=ORIGIN, heading_error_rad=0.)
        return self.gate.update(**dict(args, **changes))

    def test_either_cached_heading_blocks_progress_then_expires_and_requalifies(self):
        for key in ("leader_yaw_ns", "follower_yaw_ns"):
            with self.subTest(key=key):
                self.gate.reset()
                self.tick(0)
                for t in (50*MS, 100*MS):
                    self.assertFalse(self.tick(t, **{key: 0}))
                    self.assertEqual(self.gate.reason, "WAIT_NEW_YAW")
                    self.assertEqual(self.gate.stable_s, 0.)
                self.assertFalse(self.tick(100*MS+1, **{key: 0}))
                self.assertEqual(self.gate.reason, "YAW_SAMPLE_STALE")
                self.assertFalse(self.tick(150*MS))
                self.assertEqual(self.gate.reason, "YAW_SAMPLE_GAP")
                self.assertIsNone(self.gate.qualified_ns)
                self.assertFalse(self.tick(200*MS))
                self.assertTrue(self.tick(250*MS))
                self.assertEqual(self.gate.qualified_ns, 250*MS)

    def test_age_and_gap_have_independent_inclusive_boundaries(self):
        self.gate = FinalArrivalGate(FinalArrivalLimits(dwell_s=.05),
                                     yaw_limits=FinalYawLimits(max_age_ms=75, max_gap_ms=50))
        self.assertFalse(self.tick(75*MS, leader_yaw_ns=0))
        self.assertTrue(self.tick(125*MS, leader_yaw_ns=50*MS))
        self.assertEqual(self.gate.yaw_gap_ms, dict(leader=50., follower=50.))
        self.assertFalse(self.tick(175*MS, leader_yaw_ns=100*MS+1))
        self.assertEqual(self.gate.reason, "YAW_SAMPLE_GAP")
        self.assertAlmostEqual(self.gate.yaw_gap_ms["leader"], 50.000001)
        self.assertIsNone(self.gate.qualified_ns)
        self.assertFalse(self.tick(175*MS+2, leader_yaw_ns=100*MS+1))
        self.assertEqual(self.gate.reason, "YAW_SAMPLE_STALE")

    def test_either_timestamp_missing_future_or_reversed_revokes_qualification(self):
        for key in ("leader_yaw_ns", "follower_yaw_ns"):
            for bad in (None, True, -1, 50*MS-1, 100*MS+1):
                with self.subTest(key=key, bad=bad):
                    self.gate.reset()
                    self.tick(0)
                    self.assertTrue(self.tick(50*MS))
                    self.assertFalse(self.tick(100*MS, due=False, **{key: bad}))
                    self.assertEqual(self.gate.reason, "YAW_SAMPLE_TIME_INVALID")
                    self.assertIsNone(self.gate.qualified_ns)
                    self.assertFalse(self.tick(150*MS))
                    self.assertTrue(self.tick(200*MS))

    def test_unconsumed_yaw_can_cross_a_deadline_and_is_used_only_once(self):
        self.tick(0)
        self.assertTrue(self.tick(50*MS))
        self.assertFalse(self.tick(100*MS, follower_yaw_ns=50*MS))
        self.assertEqual(self.gate.samples, 2)
        self.assertFalse(self.tick(125*MS, leader_yaw_ns=100*MS, due=False))
        self.assertTrue(self.tick(150*MS, leader_yaw_ns=100*MS))
        self.assertEqual(self.gate.samples, 3)
        self.assertFalse(self.tick(175*MS, follower_yaw_ns=150*MS))
        self.assertEqual(self.gate.reason, "WAIT_NEW_YAW")
        self.assertEqual(self.gate.samples, 3)
        self.assertTrue(self.tick(200*MS))

    def test_alternating_10hz_receipts_at_20hz_control(self):
        for keys in (("leader_yaw_ns", "follower_yaw_ns"), ("leader_ns", "follower_ns"),
                     ("leader_ns", "follower_yaw_ns"), ("follower_ns", "leader_yaw_ns")):
            with self.subTest(keys=keys):
                self.gate.reset()
                self.assertFalse(self.tick(0))
                for i in range(1, 201):
                    now = i*50*MS
                    ok = self.tick(now, **{keys[i%2]: now-50*MS})
                    self.assertIs(ok, i%2 == 0)
                    self.assertEqual(self.gate.samples, 1+i//2)
                    if i == 1:
                        self.assertEqual(self.gate.elapsed_ns, 0)
                    else:
                        self.assertEqual(self.gate.qualified_ns, 100*MS)

    def test_four_streams_arrive_one_at_a_time_and_complete_only_once(self):
        for order in permutations(("follower_ns", "leader_ns", "follower_yaw_ns", "leader_yaw_ns")):
            with self.subTest(order=order):
                self.gate.reset()
                stamps = dict.fromkeys(order, 0)
                self.assertFalse(self.tick(0))
                for t in range(1, 13):
                    stamps[order[(t-1)%4]] = t*25*MS
                    self.assertIs(self.tick(t*25*MS, **stamps), t >= 8 and t%4 == 0)
                    self.assertEqual(self.gate.samples, 1+t//4)
                    self.assertEqual(self.gate.elapsed_ns, max(0,(t//4)*100-75)*MS)
                    self.assertFalse(self.tick(t*25*MS+1, **stamps))
                    self.assertEqual(self.gate.samples, 1+t//4)

    def test_any_stopped_stream_blocks_release_at_age_limit_then_expires(self):
        for key in ("follower_ns", "leader_ns", "follower_yaw_ns", "leader_yaw_ns"):
            with self.subTest(key=key):
                self.gate = FinalArrivalGate(FinalArrivalLimits(dwell_s=.05, max_gap_ms=150),
                                             max_age_ms=70, yaw_limits=FinalYawLimits(70, 150))
                self.tick(0)
                self.assertTrue(self.tick(50*MS))
                self.assertFalse(self.tick(120*MS, **{key:50*MS}))
                self.assertEqual(self.gate.samples, 2)
                self.assertEqual(self.gate.qualified_ns, 50*MS)
                self.assertFalse(self.tick(120*MS+1, **{key:50*MS}))
                self.assertEqual(self.gate.reason, "YAW_SAMPLE_STALE" if "yaw" in key else "SAMPLE_STALE")
                self.assertIsNone(self.gate.qualified_ns)
                self.assertEqual(self.gate.samples, 0)
                self.assertFalse(self.tick(140*MS))
                self.assertTrue(self.tick(190*MS))
                self.assertEqual(self.gate.qualified_ns, 190*MS)

    def test_bad_timestamp_cancels_pending_send_and_discards_companion_samples(self):
        for bad, cached in (("leader_ns", "follower_yaw_ns"), ("follower_yaw_ns", "leader_yaw_ns")):
            with self.subTest(bad=bad):
                self.gate.reset()
                self.tick(0)
                self.assertFalse(self.tick(50*MS, due=False))
                self.assertFalse(self.tick(60*MS, due=False, **{bad:49*MS}))
                self.assertEqual(self.gate.samples, 0)
                self.assertFalse(self.tick(75*MS, **{cached:60*MS}))
                self.assertEqual(self.gate.samples, 0)
                self.assertFalse(self.tick(100*MS))
                self.assertTrue(self.tick(150*MS))

    def test_gap_limits_measure_each_stream_even_while_waiting_for_others(self):
        self.gate = FinalArrivalGate(FinalArrivalLimits(dwell_s=.05, max_gap_ms=50),
                                     yaw_limits=FinalYawLimits(max_age_ms=100, max_gap_ms=100))
        self.tick(0)
        self.assertFalse(self.tick(40*MS, leader_ns=0, leader_yaw_ns=0))
        self.assertFalse(self.tick(50*MS, follower_ns=40*MS, leader_yaw_ns=0))
        self.assertFalse(self.tick(80*MS, leader_ns=50*MS, leader_yaw_ns=0))
        # Two child updates are 40 and 20 ms apart, though the last complete
        # position pair used a child sample that is now 60 ms old.
        self.assertTrue(self.tick(100*MS))
        self.assertEqual(self.gate.samples, 2)
        self.assertFalse(self.tick(150*MS+1, leader_ns=150*MS, leader_yaw_ns=100*MS))
        self.assertEqual(self.gate.reason, "SAMPLE_GAP")
        self.assertIsNone(self.gate.qualified_ns)
        self.assertEqual(self.gate.stable_s, 0.)

    def test_fast_poll_revokes_pending_group_before_tag_activation(self):
        for change, reason in ((dict(within=False), "OUTSIDE_TOLERANCE"),
                               (dict(leader_yaw_ns=50*MS, position=(.01,0,0)), "RELATIVE_SPEED_HIGH"),
                               (dict(leader_ns=50*MS, heading_error_rad=math.radians(1)), "RELATIVE_YAW_RATE_HIGH")):
            with self.subTest(reason=reason):
                self.gate.reset()
                self.tick(0)
                self.assertFalse(self.tick(50*MS, due=False))
                self.assertFalse(self.tick(60*MS, due=False, **change))
                self.assertEqual(self.gate.reason, reason)
                self.assertEqual(self.gate.samples, 0)
                # Stay at the new position so that recovery itself is stationary.
                pos = change.get("position", ORIGIN)
                self.assertFalse(self.tick(100*MS, position=pos))
                self.assertTrue(self.tick(150*MS, position=pos))

    def test_yaw_and_position_dwell_use_the_shorter_independent_span(self):
        for key in ("leader_yaw_ns", "follower_yaw_ns", "leader_ns", "follower_ns"):
            with self.subTest(key=key):
                self.gate.reset()
                self.tick(0)
                self.assertFalse(self.tick(50*MS, **{key: 50*MS-1}))
                self.assertEqual(self.gate.elapsed_ns, 50*MS-1)
                self.assertTrue(self.tick(51*MS))

    def test_attitude_rate_uses_its_own_clock_and_shortest_angle(self):
        self.tick(0, heading_error_rad=math.radians(179.95))
        self.assertFalse(self.tick(50*MS, follower_yaw_ns=25*MS,
                                   heading_error_rad=math.radians(-179.95)))
        self.assertAlmostEqual(self.gate.yaw_rate_deg_s, 4.)
        self.assertFalse(self.tick(100*MS, follower_yaw_ns=50*MS,
                                   heading_error_rad=math.radians(-179.8)))
        self.assertAlmostEqual(self.gate.yaw_rate_deg_s, 6.)
        self.assertEqual(self.gate.reason, "RELATIVE_YAW_RATE_HIGH")
        self.assertEqual(self.gate.stable_s, 0.)

    def test_fast_polls_recheck_yaw_without_hiding_position_overspeed(self):
        self.tick(0)
        self.assertFalse(self.tick(50*MS, due=False))
        self.assertFalse(self.tick(51*MS, follower_yaw_ns=50*MS, heading_error_rad=math.radians(.4)))
        self.assertEqual(self.gate.reason, "RELATIVE_YAW_RATE_HIGH")
        self.gate.reset()
        self.tick(0)
        self.assertFalse(self.tick(50*MS, leader_yaw_ns=0, position=(.005, 0, 0)))
        self.assertEqual(self.gate.reason, "RELATIVE_SPEED_HIGH")


if __name__ == "__main__":
    unittest.main()
