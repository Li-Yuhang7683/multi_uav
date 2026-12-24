"""PX4 feedback only, no links, receiver or sender."""
from contextlib import redirect_stdout
import io
import math
from pathlib import Path
import struct
from types import SimpleNamespace
import unittest

from pymavlink.dialects.v20 import common as mav

from communication import ReceivedMessage
from state import StateManager, WorldStateManager
from state.odometry_reset import FlightResetReview


NAMES = ("body_4", "body_5")
START = 1_000_000_000


def packet(msg, name="body_4", ms=0, sysid=None):
    msg._header.srcSystem = int(name[-1]) if sysid is None else sysid
    msg._header.srcComponent = 1
    return ReceivedMessage(name, START + round(ms*1e6), msg)


def odom(counter, xyz=(0., 0., 0.), *, yaw=0., ms=0, source_ms=None, **kw):
    angle = math.radians(yaw)/2
    msg = mav.MAVLink_odometry_message(
        round((1000+(ms if source_ms is None else source_ms))*1000),
        mav.MAV_FRAME_LOCAL_NED, mav.MAV_FRAME_LOCAL_NED, *xyz,
        [math.cos(angle), 0., 0., math.sin(angle)], 0, 0, 0, 0, 0, 0,
        [0.]*21, [0.]*21, reset_counter=counter)
    return packet(msg, ms=ms, **kw)


def position(xyz=(0., 0., 0.), *, name="body_4", ms=0):
    return packet(mav.MAVLink_local_position_ned_message(1000+ms, *xyz, 0., 0., 0.), name, ms)


def active_world(*, review=True, xyz=(0., 0., 0.), yaw=0., counter=35):
    fleet = SimpleNamespace(vehicle_names=NAMES, get_client=lambda n: SimpleNamespace(
        target_system_id=int(n[-1]), target_component_id=1))
    config = Path(__file__).resolve().parents[1] / "config/transforms.json"
    world = WorldStateManager(StateManager(fleet), str(config))
    for name in NAMES:
        world.update(odom(counter, xyz, yaw=yaw, name=name))
        world.update(position(xyz, name=name))
        world.activate(name, now_ns=START)
        world.update(position(xyz, ms=1, name=name))
    if review:
        world.reset_review = FlightResetReview(1000)
    return world


class OdometryResetTests(unittest.TestCase):
    def test_custom_jump_limits_and_pair_time_are_independent(self):
        for gap, yaw, move, ok in ((75, 7, .14, True), (76, 1, .01, False),
                                   (75, 8.01, .01, False), (75, 1, .141, False)):
            with self.subTest(gap=gap,yaw=yaw,move=move):
                w = active_world()
                w.reset_review = FlightResetReview(75, position_m=.14, yaw_deg=8)
                w.update(odom(36, (move,0,0), ms=gap, yaw=yaw))
                self.assertEqual(w.is_active("body_4"), ok)
                self.assertEqual(w.reset_review.latest["body_4"].continued, ok)

    def test_recorded_35_to_38_keeps_existing_transform_and_feedback_ages(self):
        # Adjacent raw NED samples in the 11:58:35 QGC trace.
        before = (1.7450364828109741, .662786066532135, -.5638208389282227)
        after = (1.7354257106781006, .6769102215766907, -.5606865882873535)
        w = active_world(xyz=before, yaw=-167.873)
        s = w.get_state("body_4")
        old = (s.local, s.world, s.estimator, s.attitude, w.transforms["body_4"])
        self.assertTrue(w.update(odom(38, after, ms=6, source_ms=99.969, yaw=-167.686)))
        self.assertEqual(old, (s.local, s.world, s.estimator, s.attitude, w.transforms["body_4"]))
        self.assertEqual(w.active_resets, {"body_4":38, "body_5":35})
        self.assertEqual(w.state_manager.stats["ESTIMATOR_RESET"], 1)
        event = w.reset_review.latest["body_4"]
        self.assertTrue(event.continued)
        self.assertAlmostEqual(event.jump_m, .017369001807601217)
        self.assertAlmostEqual(event.source_gap_ms, 99.969)
        self.assertAlmostEqual(event.yaw_jump_deg, .187)
        self.assertTrue(w.update(position(after, ms=10)))
        self.assertEqual(s.world.position.as_tuple(), (after[0], -after[1], -after[2]))

    def test_inclusive_boundary_and_independent_resets(self):
        w = active_world()
        for i in range(1, 4):
            w.update(odom(35+i, (.06*i, -.08*i, 0), ms=i*50))
            self.assertTrue(w.is_active("body_4"))
        self.assertEqual(w.reset_review.count, 3)
        self.assertTrue(all(e.continued for e in w.reset_review.events))
        self.assertEqual(w.stats["INVALIDATED"], 0)

    def test_float32_wire_precision_at_ten_centimetres(self):
        for x, accepted in ((1.10, True), (1.100001, False)):
            with self.subTest(x=x):
                w = active_world(xyz=(1.,0,0))
                wire_x, = struct.unpack("<f", struct.pack("<f", x))
                w.update(odom(36, (wire_x,0,0), ms=50))
                self.assertEqual(w.is_active("body_4"), accepted)
                self.assertEqual(w.reset_review.latest["body_4"].jump_m, wire_x-1.)

    def test_same_batch_local_position_cannot_hide_large_jump(self):
        # Neither axis alone exceeds 10 cm. The norm does.
        for xyz in ((.08, .08, 0), (0, 0, -.1001)):
            w = active_world()
            w.update_many([position(xyz, ms=49), odom(36, xyz, ms=50), position(xyz, ms=51)])
            self.assertFalse(w.is_active("body_4"))
            self.assertFalse(w.get_state("body_4").world.transform_valid)
            self.assertTrue(w.is_active("body_5"))
            self.assertEqual(w.reset_review.latest["body_4"].reason, "RESET_POSITION_EXCEEDS_10CM")
            w.update(odom(36, xyz, ms=100))
            self.assertFalse(w.is_active("body_4"))

    def test_two_aircraft_and_two_counter_changes_between_ticks(self):
        w = active_world(counter=255)
        w.update_many([odom(0, (.04,0,0), ms=50), odom(0, (0,.2,0), ms=51, name="body_5"),
                       odom(2, (.04,0,.05), ms=100)])
        self.assertEqual([e.continued for e in w.reset_review.events], [True,False,True])
        self.assertTrue(w.is_active("body_4"))
        self.assertEqual(w.active_resets["body_4"], 2)
        self.assertFalse(w.is_active("body_5"))

    def test_yaw_wrap_and_discontinuity(self):
        w = active_world(yaw=179)
        w.update(odom(36, yaw=-179, ms=50))
        self.assertTrue(w.is_active("body_4"))
        self.assertAlmostEqual(w.reset_review.latest["body_4"].yaw_jump_deg, 2)
        w.update(odom(37, yaw=-173, ms=100))
        self.assertFalse(w.is_active("body_4"))
        self.assertEqual(w.reset_review.latest["body_4"].reason, "RESET_YAW_DISCONTINUITY")

    def test_invalid_frame_data_and_age_do_not_allow_continuation(self):
        for field, value in (("frame_id", mav.MAV_FRAME_LOCAL_FRD), ("x", math.nan),
                             ("z", math.inf), ("quality", -1), ("q", [0]*4),
                             ("q", [1,0,math.nan,0])):
            with self.subTest(field=field, value=value):
                w = active_world()
                change = odom(36, ms=50)
                setattr(change.message, field, value)
                w.update(change)
                self.assertFalse(w.is_active("body_4"))
                self.assertEqual(w.reset_review.latest["body_4"].reason, "RESET_ODOMETRY_INVALID")
        for ms, source in ((50, 1001), (1001, 50), (50, 0), (50, -1), (-1, 50)):
            with self.subTest(ms=ms, source=source):
                w = active_world()
                w.update(odom(36, ms=ms, source_ms=source))
                self.assertFalse(w.is_active("body_4"))
                self.assertEqual(w.reset_review.latest["body_4"].reason, "RESET_ODOMETRY_STALE")

    def test_normal_packets_and_identity_filter_do_not_generate_events(self):
        w = active_world()
        self.assertFalse(w.update(odom(36, ms=2, sysid=5)))
        self.assertTrue(w.update(odom(35, (.4,0,0), ms=10)))
        self.assertFalse(w.update(odom(35, (.4,0,0), ms=10)))
        self.assertEqual(w.reset_review.count, 0)
        w.update(odom(36, (.41,0,0), ms=15))
        self.assertAlmostEqual(w.reset_review.latest["body_4"].jump_m, .01)
        late = position(ms=20)
        late.message.time_boot_ms = 1000  # late arrival with earlier boot time
        w.update(late)
        self.assertFalse(w.is_active("body_4"))
        self.assertEqual(w.stats["INVALIDATED_BACKWARD_TIMESTAMP"], 1)

    def test_legacy_default_remains_strict_and_does_not_auto_reactivate(self):
        w = active_world(review=False)
        with redirect_stdout(io.StringIO()):
            w.update(odom(36, (.01,0,0), ms=50))
            w.reset_review = FlightResetReview(1000)
            w.update(odom(37, (.02,0,0), ms=100))
        self.assertFalse(w.is_active("body_4"))
        self.assertEqual(w.reset_review.count, 0)


if __name__ == "__main__":
    unittest.main()
