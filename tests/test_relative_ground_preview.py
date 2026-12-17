"""Ground preview checks with synthetic state; no sockets."""
import unittest
from dataclasses import replace
from types import SimpleNamespace

from scripts.relative_ground_preview import validate_pair, snapshot, pair_snapshot, FRAME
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


if __name__ == "__main__":
    unittest.main(verbosity=2)
