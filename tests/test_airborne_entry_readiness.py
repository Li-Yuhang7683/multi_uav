"""Offline synthetic feedback: no aircraft, sockets, or control commands."""
from types import SimpleNamespace
import unittest

from controller.airborne_entry_readiness import AirborneEntryReadiness
from controller.hover_readiness import HoverReadiness
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from state.vehicle_state import DataTimestamp, Vector3, WorldKinematicState


def state(t, *, pos, vel=Vector3(0,0,0), frame="WORLD_FLU"):
    return SimpleNamespace(world=WorldKinematicState(
        position=pos, velocity=vel, frame=frame, transform_valid=True,
        timestamp=DataTimestamp(receive_time_ns=t)))


def feedback(**overrides):
    data = dict(armed=True, airborne=True, offboard=False, main_mode=3,
                heartbeat_fresh=True, landed_state_fresh=True)
    data.update(overrides)
    return SimpleNamespace(**data)


class AirborneEntryTests(unittest.TestCase):
    def setUp(self):
        guard = RelativeCoordinateValidator()
        self.gate = AirborneEntryReadiness(guard)
        self.start = 1_000_000_000
        self.now = self.start

    def sample(self, *, leader_speed=0, follower_speed=0, leader_pos=Vector3(0,0,.6),
               follower_pos=Vector3(-1,0,.5), leader_fb=None, follower_fb=None,
               leader_age_ns=10_000_000, follower_age_ns=0,
               leader_safe=True, follower_safe=True, leader_frame="WORLD_FLU",
               handover=False):
        return self.gate.update(
            leader_state=state(self.now-leader_age_ns,pos=leader_pos,
                               vel=Vector3(leader_speed,0,0),frame=leader_frame),
            leader_feedback=feedback() if leader_fb is None else leader_fb,
            leader_safety=SimpleNamespace(ready=leader_safe),
            follower_state=state(self.now-follower_age_ns,pos=follower_pos,
                                 vel=Vector3(follower_speed,0,0)),
            follower_feedback=feedback() if follower_fb is None else follower_fb,
            follower_safety=SimpleNamespace(ready=follower_safe),
            now_ns=self.now, follower_handover=handover)

    def stable(self):
        for i in range(41):
            self.now=self.start+i*50_000_000
            self.assertEqual(self.sample(),i==40)

    def test_both_independent_detectors_required(self):
        self.stable()
        self.assertTrue(self.gate.leader_hover.stable)
        self.assertTrue(self.gate.follower_hover.stable)
        # Distinct position timestamps are allowed; no synchronization barrier.
        self.assertNotEqual(self.gate.leader_hover.last_sample_ns,
                            self.gate.follower_hover.last_sample_ns)

    def test_dual_hover_candidate_limits_leave_single_defaults_unchanged(self):
        single = HoverReadiness()
        self.assertEqual(single.max_speed_mps, .05)
        self.assertEqual(single.max_displacement_m, .05)
        for detector in (self.gate.leader_hover, self.gate.follower_hover):
            self.assertEqual(detector.max_speed_mps, .15)
            self.assertEqual(detector.max_displacement_m, .10)
            self.assertEqual(detector.dwell_ns, single.dwell_ns)
            self.assertEqual(detector.max_gap_ns, single.max_gap_ns)

    def test_bounded_dual_hover_motion_still_requires_full_dwell(self):
        # Model bounded position motion and nonzero reported speed, rather
        # than requiring the two aircraft to remain at exact points.
        for i in range(41):
            self.now=self.start+i*50_000_000
            shift=.08 * min(i/20, (40-i)/20)
            self.assertEqual(self.sample(
                leader_speed=.12, follower_speed=.10,
                leader_pos=Vector3(shift,0,.6),
                follower_pos=Vector3(-1,-shift,.5)), i==40)

    def test_motion_outside_candidate_limits_resets_readiness(self):
        self.stable()
        self.now+=50_000_000
        self.assertFalse(self.sample(leader_speed=.151))
        self.assertIn("SPEED_HIGH",self.gate.leader_hover.last_rejection)
        self.assertTrue(self.gate.follower_hover.stable)
        self.now+=50_000_000
        self.assertFalse(self.sample(follower_pos=Vector3(-1,.101,.5)))
        self.assertIn("DISPLACEMENT_HIGH",self.gate.follower_hover.last_rejection)
        self.assertFalse(self.gate.follower_hover.stable)

    def test_moving_leader_cannot_borrow_follower_dwell(self):
        for i in range(41):
            self.now=self.start+i*50_000_000
            self.assertFalse(self.sample(leader_speed=.2))
        self.assertTrue(self.gate.follower_hover.stable)
        self.assertFalse(self.gate.leader_hover.stable)
        for i in range(1,42):
            self.now=self.start+(40+i)*50_000_000
            self.assertEqual(self.sample(),i==41)

    def test_follower_loss_resets_own_detector_even_if_leader_invalid(self):
        self.stable()
        self.now+=50_000_000
        self.assertFalse(self.sample(leader_speed=.2,follower_speed=.3))
        self.assertFalse(self.gate.leader_hover.stable)
        self.assertFalse(self.gate.follower_hover.stable)
        self.now+=50_000_000
        self.assertFalse(self.sample())

    def test_leader_position_mode_and_freshness_required(self):
        for invalid in (feedback(armed=False),feedback(airborne=False),
                        feedback(offboard=True,main_mode=6),
                        feedback(main_mode=2),feedback(heartbeat_fresh=False),
                        feedback(landed_state_fresh=False)):
            with self.subTest(feedback=invalid):
                self.gate.leader_hover.reset()
                self.gate.follower_hover.reset()
                self.stable()
                self.now+=50_000_000
                self.assertFalse(self.sample(leader_fb=invalid))
                self.assertFalse(self.gate.leader_hover.stable)
                self.assertTrue(self.gate.follower_hover.stable)

    def test_stale_sample_coordinates_and_estimator_reject(self):
        for overrides,reason in (
            (dict(leader_age_ns=150_000_000),"SAMPLE_STALE"),
            (dict(leader_pos=Vector3(0,0,float("nan"))),"POSITION_COORDINATES_INVALID"),
            (dict(leader_frame="UNKNOWN"),"POSITION_COORDINATES_INVALID"),
            (dict(leader_safe=False),"SAFETY_NOT_READY")):
            with self.subTest(overrides=overrides):
                self.gate.leader_hover.reset()
                self.gate.follower_hover.reset()
                self.stable()
                self.now+=50_000_000
                self.assertFalse(self.sample(**overrides))
                self.assertIn(reason,self.gate.leader_hover.last_rejection)

    def test_high_finite_hover_has_no_artificial_ceiling(self):
        for i in range(41):
            self.now=self.start+i*50_000_000
            self.assertEqual(self.sample(leader_pos=Vector3(0,0,1),
                                         follower_pos=Vector3(-1,0,2.3)),i==40)

    def test_duplicate_samples_cannot_create_dwell(self):
        for i in range(51):
            self.now=self.start+i*50_000_000
            self.assertFalse(self.sample(leader_age_ns=i*50_000_000))
        self.assertFalse(self.gate.leader_hover.stable)
        self.assertTrue(self.gate.follower_hover.stable)

    def test_offboard_cannot_establish_dwell_or_replace_position_by_default(self):
        switched = feedback(offboard=True, main_mode=6)
        for i in range(45):
            self.now += 50_000_000
            self.assertFalse(self.sample(follower_fb=switched, handover=True))
        self.assertFalse(self.gate.follower_hover.stable)
        self.gate.leader_hover.reset()
        self.stable()
        self.now += 50_000_000
        self.assertFalse(self.sample(follower_fb=switched))
        self.assertIn("NOT_POSITION_MODE", self.gate.follower_hover.last_rejection)

    def test_transition_rechecks_both_aircraft_with_the_original_hover_anchors(self):
        for case in (
            {}, dict(leader_speed=.151), dict(follower_speed=.151),
            dict(follower_pos=Vector3(-1, .101, .5)), dict(leader_pos=Vector3(0, 0, .71)),
            dict(follower_age_ns=101_000_000), dict(leader_age_ns=101_000_000),
            dict(follower_safe=False), dict(leader_safe=False),
            dict(follower_fb=feedback(offboard=True, main_mode=3)),
            dict(follower_fb=feedback(offboard=True, main_mode=6, heartbeat_fresh=False)),
            dict(leader_fb=feedback(offboard=True, main_mode=6)),
        ):
            with self.subTest(case=case):
                self.gate.leader_hover.reset()
                self.gate.follower_hover.reset()
                self.stable()
                self.now += 50_000_000
                samples = dict(follower_fb=feedback(offboard=True, main_mode=6))
                samples.update(case)
                self.assertEqual(self.sample(handover=True, **samples), not case)


if __name__ == "__main__":
    unittest.main()
