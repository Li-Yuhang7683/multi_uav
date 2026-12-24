"""Ground and airborne checks with a fake clock and no open transport."""
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
from io import StringIO
from types import SimpleNamespace
from unittest.mock import Mock, patch
import unittest

from controller.flight_feedback import FlightFeedback
from formation.relative_preview import IllustrativePose
from formation.relative_task import MixedReviewPlan, HorizontalOffset
from safety.relative_coordinate_validator import RelativeCoordinateValidator
from scripts import run_uav_relative_target as runner
from state.vehicle_state import DataTimestamp, Vector3, WorldKinematicState


class AirborneHoverCheckTests(unittest.TestCase):
    def setUp(self):
        self.plan=MixedReviewPlan("body_5","body_4","WORLD_FLU",90,.8,
                                  HorizontalOffset(.5,0),.3,())
        self.leader=IllustrativePose("body_5","WORLD_FLU",Vector3(0,0,.6),0)
        self.follower=IllustrativePose("body_4","WORLD_FLU",Vector3(-1,0,.5),0)
        self.guard=RelativeCoordinateValidator()
        self.clock=SimpleNamespace(now=1_000_000_000,polls=0)
        self.fb=FlightFeedback(True,True,False,3,0,"POSCTL",True,True)
        # Use the real statistics serialization without opening any sockets.
        self.counters = runner.FleetManager()
        self.fleet=SimpleNamespace(vehicle_names=self.counters.vehicle_names,
                                   open=Mock(),close=Mock(),poll=self.poll,
                                   get_statistics=self.counters.get_statistics)
        self.world=SimpleNamespace(update_many=Mock())
        self.output=StringIO()
        self.invalid_mode=False

    def poll(self,**unused):
        self.clock.now+=50_000_000
        self.clock.polls+=1
        return ()

    def read_pair(self,*unused):
        def state(pose,speed,offset):
            return SimpleNamespace(world=WorldKinematicState(
                position=pose.position_m,velocity=Vector3(speed,0,0),frame="WORLD_FLU",
                transform_valid=True,timestamp=DataTimestamp(receive_time_ns=self.clock.now-offset)))
        leader_speed=.2 if self.clock.polls<=10 else .12
        leader_fb=(replace(self.fb,offboard=True,main_mode=6,mode_name="OFFBOARD")
                   if self.invalid_mode else self.fb)
        return ((self.leader,state(self.leader,leader_speed,10_000_000),
                 leader_fb,SimpleNamespace(ready=True)),
                (self.follower,state(self.follower,.10,0),
                 self.fb,SimpleNamespace(ready=True)))

    def run_check(self):
        with redirect_stdout(self.output), \
             patch.object(runner,"prepare_pair") as prepare, \
             patch.object(runner,"read_pair",side_effect=self.read_pair), \
             patch.object(runner,"RelativeNavigator",side_effect=AssertionError("No navigator")), \
             patch.object(runner,"execute_session",side_effect=AssertionError("No execution")), \
             patch.object(runner.time,"monotonic",lambda:self.clock.now/1e9), \
             patch.object(runner.time,"monotonic_ns",lambda:self.clock.now):
            runner.check_airborne(self.fleet,self.world,self.plan,self.guard,200)
            prepare.assert_called_once()

    def test_waits_for_both_hover_and_reviews_live_pose_without_sender(self):
        self.run_check()
        self.assertEqual(self.clock.polls,51)
        self.fleet.open.assert_called_once()
        self.fleet.close.assert_called_once()
        self.assertIn("ASCEND WORLD: (-1, 0, 1.4)",self.output.getvalue())
        self.assertIn("ALIGN_YAW WORLD:",self.output.getvalue())
        self.assertIn("Dual hover readiness: speed <= 0.15 m/s; displacement <= 0.10 m; "
                      "dwell 2 s; feedback gap <= 100 ms",self.output.getvalue())
        self.assertIn("Position targets sent: {'body_4': 0, 'body_5': 0}",self.output.getvalue())
        self.assertIn("[PASS] Dual Position hover",self.output.getvalue())
        self.assertIn("[LOCKED]",self.output.getvalue())

    def test_mode_exit_closes_review_and_does_not_pass(self):
        self.invalid_mode=True
        with self.assertRaisesRegex(RuntimeError,"body_5: must remain in Position"):
            self.run_check()
        self.fleet.close.assert_called_once()
        self.assertNotIn("[PASS] Dual Position hover",self.output.getvalue())

    def test_high_finite_endpoint_review_without_transmission(self):
        # Coordinate validation has no fixed spatial ceiling; this does not
        # assert that 2.3 m is safe in the physical flight area.
        self.plan=replace(self.plan,upper_height_m=1.3)
        self.leader=replace(self.leader,position_m=Vector3(0,0,1))
        self.run_check()
        self.fleet.close.assert_called_once()
        self.assertIn("ASCEND WORLD: (-1, 0, 2.3)",self.output.getvalue())
        self.assertIn("Position targets sent: {'body_4': 0, 'body_5': 0}",self.output.getvalue())
        self.assertIn("[PASS] Dual Position hover",self.output.getvalue())

    def test_ascend_semantics_still_reject_below_current_hover(self):
        self.follower=replace(self.follower,position_m=Vector3(-1,0,2.3))
        with self.assertRaisesRegex(RuntimeError,"not above current hover"):
            self.run_check()
        self.fleet.close.assert_called_once()
        self.assertNotIn("[PASS] Dual Position hover",self.output.getvalue())

    def test_nonzero_position_counter_cannot_report_pass(self):
        self.counters.get_client("body_4").stats["TX_LOCAL_POSITION_TARGET"]=1
        with self.assertRaisesRegex(RuntimeError,"Unexpected position transmission"):
            self.run_check()
        self.fleet.close.assert_called_once()
        self.assertIn("Position targets sent: {'body_4': 1, 'body_5': 0}",self.output.getvalue())
        self.assertNotIn("[PASS] Dual Position hover",self.output.getvalue())

    def run_ground(self):
        fb = replace(self.fb, armed=False, airborne=False)
        pair = ((self.leader, None, fb, None), (self.follower, None, fb, None))
        with redirect_stdout(self.output), patch.object(runner, "prepare_pair", return_value=pair):
            runner.check_ground(self.fleet, self.world, self.plan, self.guard, 200)

    def test_ground_no_position_key_means_zero(self):
        self.counters.get_client("body_4").stats["TX_HEARTBEAT"] = 5
        self.run_ground()
        self.assertIn("Position targets sent: {'body_4': 0, 'body_5': 0}", self.output.getvalue())
        self.assertIn("[PASS] Actual ground poses", self.output.getvalue())
        self.fleet.close.assert_called_once()

    def test_ground_rejects_leader_position_transmission(self):
        self.counters.get_client("body_5").stats["TX_LOCAL_POSITION_TARGET"] = 3
        with self.assertRaisesRegex(RuntimeError, "Unexpected position transmission"):
            self.run_ground()
        self.assertIn("Position targets sent: {'body_4': 0, 'body_5': 3}", self.output.getvalue())
        self.assertNotIn("[PASS]", self.output.getvalue())
        self.fleet.close.assert_called_once()

    def test_ground_missing_message_counts_cannot_report_zero(self):
        stats = self.fleet.get_statistics()
        del stats["body_4"]["message_counts"]
        self.fleet.get_statistics = Mock(return_value=stats)
        with self.assertRaisesRegex(RuntimeError, "body_4"):
            self.run_ground()
        self.assertNotIn("Position targets sent:", self.output.getvalue())
        self.assertNotIn("[PASS]", self.output.getvalue())
        self.fleet.close.assert_called_once()

    def test_invalid_position_statistics_rejected(self):
        for messages in (None, [], *({"TX_LOCAL_POSITION_TARGET": v}
                                     for v in (False, -1, None, "0"))):
            with self.subTest(messages=messages):
                stats = self.counters.get_statistics()
                stats["body_5"]["message_counts"] = messages
                self.fleet.get_statistics = Mock(return_value=stats)
                with self.assertRaisesRegex(RuntimeError, "body_5"):
                    runner.position_target_counts(self.fleet)

    def test_cli_read_only_dispatch_and_execution_lock(self):
        args=["--leader","body_5","--follower","body_4",
              "--upper-height",".8","--first-xy",".5","0","--lower-height",".3",
              "--feedback-age-ms","200"]
        with patch.object(runner,"check_airborne") as check, \
             patch.object(runner,"execute_session",side_effect=AssertionError("No execution")), \
             patch("communication.fleet_manager.FleetManager.open",side_effect=AssertionError("No UDP")):
            runner.main(args+["--check-airborne"])
            check.assert_called_once()
            with self.assertRaisesRegex(RuntimeError,"transmission locked"):
                runner.main(args+["--execute"])
            with self.assertRaisesRegex(ValueError,"requires airborne leader"):
                runner.main(args+["--check-airborne","--leader-on-ground"])
            with self.assertRaisesRegex(ValueError,"explicit feedback age"):
                runner.main(args[:-2]+["--check-airborne"])
            with self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                runner.parse_args(args+["--check-airborne","--execute"])
            with self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                runner.parse_args(args+["--check-airborne","--airborne-flight-test"])
            with self.assertRaises(SystemExit), redirect_stderr(StringIO()):
                runner.parse_args(args+["--flight-test","--airborne-flight-test"])


if __name__=="__main__":
    unittest.main()
