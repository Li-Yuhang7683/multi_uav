"""Ground preview checks with synthetic state; no sockets."""
import unittest
from contextlib import redirect_stdout, redirect_stderr
from io import StringIO
from dataclasses import replace
from types import SimpleNamespace

from scripts.relative_ground_preview import (
    validate_pair, snapshot, pair_snapshot, parse_task, report, FRAME,
    ContinuousGroundObservation,
)
from formation.relative_task import RelativeTask, RelativeWaypointTask
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from state.vehicle_state import (
    Vector3, VehicleState, DataTimestamp, LocalKinematicState,
    WorldKinematicState, FlightState, EstimatorState, ResetState,
    AttitudeState, EulerAngles,
)
from state.coordinate_transform import CoordinateTransform
from vehicles.profiles import VehicleProfile, VehicleRegistry
from pymavlink.dialects.v20 import common as mav


NOW = 1_000_000_000
ZERO = Vector3(0,0,0)
TRANSFORM = CoordinateTransform(0,ZERO)


def fixture(name,sys_id,position):
    ts = DataTimestamp(receive_time_ns=NOW)
    state = VehicleState(name,sys_id,1)
    state.local = LocalKinematicState(position=TRANSFORM.world_to_local_position(position),velocity=ZERO,timestamp=ts)
    state.world = WorldKinematicState(position=position,velocity=ZERO,frame="WORLD_FLU",transform_valid=True,timestamp=ts)
    state.flight = FlightState(armed=False,base_mode=mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        custom_mode=3<<16,landed_state=mav.MAV_LANDED_STATE_ON_GROUND,
        heartbeat_timestamp=ts,landed_timestamp=ts)
    state.estimator = EstimatorState(horizontal_position_valid=True,vertical_position_valid=True,
        horizontal_velocity_valid=True,vertical_velocity_valid=True,attitude_valid=True,timestamp=ts)
    state.reset = ResetState(odometry_reset_counter=1,timestamp=ts)
    state.attitude = AttitudeState(euler=EulerAngles(0,0,0),euler_timestamp=ts)
    profile = VehicleProfile(name,name,sys_id,1,f"192.0.2.{sys_id}",14550,15000+sys_id,True,"indoor_mocap")
    return state,profile


class GroundTests(unittest.TestCase):
    def test_explicit_roles(self):
        validate_pair(["a","b"],"b","a")
        for names,leader,follower in ((["a","b"],"a","a"),(["a","b"],"a","c"),(["a","b","c"],"a","b")):
            with self.assertRaises(ValueError):
                validate_pair(names,leader,follower)

    def test_snapshot_and_identity(self):
        state,profile = fixture("a",1,ZERO)
        pose = snapshot(state,profile,TRANSFORM,NOW)
        self.assertEqual(pose.frame_id,FRAME)
        self.assertIsNone(state.estimator.heading_valid)
        state.sys_id = 2
        with self.assertRaisesRegex(RuntimeError,"IDENTITY"):
            snapshot(state,profile,TRANSFORM,NOW)

    def test_ground_and_freshness_gates(self):
        for change,reason in (("armed","GROUND_STATE_NOT_CONFIRMED"),
                              ("position","GROUND_POSITION_STALE"),
                              ("yaw","YAW_STALE"),
                              ("heading","HEADING_INVALID")):
            with self.subTest(change=change):
                state,profile = fixture("a",1,ZERO)
                stale = DataTimestamp(receive_time_ns=NOW-101_000_000)
                if change == "armed":
                    state.flight = replace(state.flight,armed=True)
                elif change == "position":
                    state.world = replace(state.world,timestamp=stale)
                elif change == "yaw":
                    state.attitude = replace(state.attitude,euler_timestamp=stale)
                else:
                    state.estimator = replace(state.estimator,heading_valid=False)
                with self.assertRaisesRegex(RuntimeError,reason):
                    snapshot(state,profile,TRANSFORM,NOW)

    def test_pair_swap(self):
        a,pa = fixture("a",1,ZERO)
        b,pb = fixture("b",2,Vector3(0,1,0))
        registry = VehicleRegistry((pa,pb),source_system_id=245)
        world = SimpleNamespace(is_active=lambda n: True,get_state={"a":a,"b":b}.__getitem__,
                                transforms={"a":TRANSFORM,"b":TRANSFORM})
        leader,follower = pair_snapshot(world,registry,"a","b",NOW)
        self.assertEqual(leader.to_relative(follower.position_m).y,1)
        leader,follower = pair_snapshot(world,registry,"b","a",NOW)
        self.assertEqual(leader.to_relative(follower.position_m).y,-1)
        world.is_active = lambda n: n=="a"
        with self.assertRaisesRegex(RuntimeError,"TRANSFORM_INACTIVE"):
            pair_snapshot(world,registry,"a","b",NOW)


    def test_parse_waypoints_order_and_legacy(self):
        base = ["--leader","a","--follower","b"]
        _, task = parse_task(base)
        self.assertIsNone(task)
        _, task = parse_task(base + ["--preview","0","2","1","0","1","2","0"])
        self.assertIsInstance(task, RelativeTask)
        _, task = parse_task(base + ["--waypoint","1","-2","3","0"]*6)
        self.assertIsInstance(task, RelativeWaypointTask)
        self.assertEqual(len(task.waypoints), 6)
        _, task = parse_task(base + ["--waypoint","1","-2","3","0",
                                     "--waypoint","4","5","-6","-90"])
        self.assertEqual((task.leader_vehicle_id, task.follower_vehicle_id, task.frame_id),
                         ("a","b",FRAME))
        self.assertEqual(tuple((p.forward_m,p.left_m,p.up_m,p.relative_yaw_deg)
                               for p in task.waypoints),
                         ((1,-2,3,0),(4,5,-6,-90)))

    def test_parse_invalid_waypoints(self):
        base = ["--leader","a","--follower","b"]
        for suffix in (["--waypoint","1","2","3"],
                       ["--waypoint","1","2","nan","0"],
                       ["--waypoint","1","2","3","181"],
                       ["--waypoint","1","2","3","0",
                        "--preview","0","2","1","0","1","2","0"]):
            with self.subTest(suffix=suffix), redirect_stderr(StringIO()):
                with self.assertRaises(SystemExit) as cm:
                    parse_task(base + suffix)
                self.assertEqual(cm.exception.code, 2)

    def test_ground_waypoint_report(self):
        a,pa = fixture("a",1,Vector3(10,20,30))
        b,pb = fixture("b",2,Vector3(12,24,29))
        registry = VehicleRegistry((pa,pb),source_system_id=245)
        catalog = LocalizationCatalog(
            (MissionFrame(FRAME,"indoor_mocap","WORLD_FLU","origin","SITE_RELATIVE"),),
            (LocalizationAssignment("a",FRAME),LocalizationAssignment("b",FRAME)))
        world = SimpleNamespace(is_active=lambda n: True,get_state={"a":a,"b":b}.__getitem__,
                                transforms={"a":TRANSFORM,"b":TRANSFORM})
        leader,follower = pair_snapshot(world,registry,"a","b",NOW)
        _,task = parse_task(["--leader","a","--follower","b",
                             "--waypoint","1","2","3","0",
                             "--waypoint","-2","4","-1","15"])
        out = StringIO()
        with redirect_stdout(out):
            report(leader,follower,registry,world,NOW,task,catalog)
        lines = out.getvalue().splitlines()
        self.assertIn("GROUND OBSERVATION ONLY | flight_authorized=False",lines)
        self.assertIn("STATIC RELATIVE WAYPOINT PREVIEW ONLY | clearance not checked",lines)
        self.assertIn("WAYPOINT_COUNT= 2",lines)
        rows = [line for line in lines if line.startswith(("P1 ","P2 "))]
        self.assertEqual(len(rows),2)
        self.assertTrue(rows[0].startswith("P1 RELATIVE_FLU_M="))
        self.assertTrue(rows[1].startswith("P2 RELATIVE_FLU_M="))
        self.assertIn("[PASS] STATIC RELATIVE WAYPOINT PREVIEW",lines)



class ContinuousGroundTests(unittest.TestCase):
    def setUp(self):
        self.a,pa = fixture("a",1,ZERO)
        self.b,pb = fixture("b",2,Vector3(0,1,0))
        self.registry = VehicleRegistry((pa,pb),source_system_id=245)
        self.world = SimpleNamespace(is_active=lambda n: True,
                                     get_state={"a":self.a,"b":self.b}.__getitem__,
                                     transforms={"a":TRANSFORM,"b":TRANSFORM})

    def refresh(self, now, *, state=None):
        for s in ((self.a,self.b) if state is None else (state,)):
            ts = DataTimestamp(receive_time_ns=now)
            s.local = replace(s.local,timestamp=ts)
            s.world = replace(s.world,timestamp=ts)
            s.attitude = replace(s.attitude,euler_timestamp=ts)
            s.flight = replace(s.flight,heartbeat_timestamp=ts,landed_timestamp=ts)
            s.estimator = replace(s.estimator,timestamp=ts)
            s.reset = replace(s.reset,timestamp=ts)

    def sample(self, obs, now):
        return obs.sample(self.world,self.registry,"a","b",now)

    def test_observation_duration_and_unique_updates(self):
        obs = ContinuousGroundObservation(1)
        self.sample(obs,NOW)
        self.sample(obs,NOW+10_000_000)
        self.assertEqual(obs.update_counts,[0,0,0,0])
        self.assertFalse(obs.complete)
        for i in range(1,21):
            now = NOW+i*50_000_000
            self.refresh(now)
            self.sample(obs,now)
        self.assertTrue(obs.complete)
        self.assertEqual(obs.update_counts,[20,20,20,20])
        self.assertEqual(obs.summary()["elapsed_s"],1.0)
        self.assertEqual(obs.summary()["checks"],22)
        self.assertEqual(obs.max_age_ms,[10.0]*4)
        with self.assertRaisesRegex(RuntimeError,"OBSERVATION_TERMINAL"):
            self.sample(obs,NOW+1_000_000_000)

    def test_observation_stale_and_no_recovery(self):
        for stale in ("position","yaw"):
            with self.subTest(stale=stale):
                self.refresh(NOW)
                obs = ContinuousGroundObservation(1)
                self.sample(obs,NOW)
                now = NOW+101_000_000
                self.refresh(now)
                ts = DataTimestamp(receive_time_ns=NOW)
                if stale == "position":
                    self.b.world = replace(self.b.world,timestamp=ts)
                else:
                    self.b.attitude = replace(self.b.attitude,euler_timestamp=ts)
                with self.assertRaisesRegex(RuntimeError,"STALE"):
                    self.sample(obs,now)
                self.assertTrue(obs.failed)
                self.refresh(now)
                with self.assertRaisesRegex(RuntimeError,"OBSERVATION_TERMINAL"):
                    self.sample(obs,now)

    def test_observation_reset_and_transform_failure(self):
        obs = ContinuousGroundObservation(1)
        self.sample(obs,NOW)
        self.b.reset = replace(self.b.reset,odometry_reset_counter=2)
        with self.assertRaisesRegex(RuntimeError,"RESET_CHANGED"):
            self.sample(obs,NOW)
        self.assertTrue(obs.failed)
        obs = ContinuousGroundObservation(1)
        self.sample(obs,NOW)
        self.world.is_active = lambda name: name == "a"
        with self.assertRaisesRegex(RuntimeError,"TRANSFORM_INACTIVE"):
            self.sample(obs,NOW)
        self.assertTrue(obs.failed)

    def test_observation_ground_and_clock_failure(self):
        obs = ContinuousGroundObservation(1)
        self.sample(obs,NOW)
        with self.assertRaisesRegex(RuntimeError,"CLOCK_INVALID"):
            self.sample(obs,NOW-1)
        self.assertTrue(obs.failed)
        obs = ContinuousGroundObservation(1)
        self.sample(obs,NOW)
        self.b.flight = replace(self.b.flight,armed=True)
        with self.assertRaisesRegex(RuntimeError,"GROUND_STATE_NOT_CONFIRMED"):
            self.sample(obs,NOW)
        self.assertTrue(obs.failed)

    def test_observation_cli_bounds_and_exclusivity(self):
        base = ["--leader","a","--follower","b"]
        args,task = parse_task(base+["--observe-seconds","10"])
        self.assertEqual(args.observe_seconds,10)
        self.assertIsNone(task)
        for suffix in (["--observe-seconds","0"],["--observe-seconds","121"],
                       ["--observe-seconds","10","--waypoint","1","2","3","0"]):
            with redirect_stderr(StringIO()),self.assertRaises(SystemExit):
                parse_task(base+suffix)
        for duration in (0,121,True,1.5):
            with self.assertRaises(ValueError):
                ContinuousGroundObservation(duration)


    def test_observation_failure_identifies_vehicle_and_failed_sample(self):
        for state, name in ((self.a,"a"),(self.b,"b")):
            with self.subTest(name=name):
                self.refresh(NOW)
                obs = ContinuousGroundObservation(1)
                self.sample(obs,NOW)
                now = NOW+101_000_000
                self.refresh(now)
                state.attitude = replace(
                    state.attitude,
                    euler_timestamp=DataTimestamp(receive_time_ns=NOW,time_boot_ms=42),
                    quaternion_timestamp=DataTimestamp(receive_time_ns=now,time_boot_ms=143))
                with self.assertRaisesRegex(RuntimeError,f"{name}: YAW_STALE"):
                    self.sample(obs,now)
                detail = obs.summary()["failure_detail"]
                self.assertEqual(detail["reason"],f"{name}: YAW_STALE")
                self.assertEqual(detail["elapsed_at_failure_s"],.101)
                self.assertEqual(detail["feedback"][name]["streams"]["ATTITUDE"]["age_ms"],101.0)
                self.assertEqual(detail["feedback"][name]["streams"]["ATTITUDE"]["time_boot_ms"],42)
                self.assertEqual(detail["feedback"][name]["streams"]["ATTITUDE_QUATERNION"]["age_ms"],0.0)
                self.assertEqual(obs.summary()["checks"],1)
                self.assertTrue(obs.failed)
                self.assertFalse(obs.complete)
                self.assertEqual(obs.max_age_ms,[0.0]*4)
                with self.assertRaisesRegex(RuntimeError,"OBSERVATION_TERMINAL"):
                    self.sample(obs,now)


if __name__ == "__main__":
    unittest.main(verbosity=2)
