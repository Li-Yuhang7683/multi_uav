"""Read-only recorded localization adapter regression. Synthetic inputs only."""
from dataclasses import replace
import unittest

from localization.adapters import indoor_observation, outdoor_observation, RecordedGlobalPosition
from localization.models import MissionFrame, LocalizationAssignment, LocalizationObservation
from localization.configuration import LocalizationCatalog
from localization.geodesy import GeodeticPoint, GeographicOrigin
from state.vehicle_state import (VehicleState, WorldKinematicState, DataTimestamp,
                                 Vector3, EstimatorState, ResetState)
from vehicles.profiles import VehicleProfile, VehicleRegistry


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.profile = VehicleProfile("id-a","candidate-a",11,1,"192.0.2.11",
                                      14550,15011,True,"indoor_mocap","cal-a")
        self.registry = VehicleRegistry([self.profile], source_system_id=245)
        self.inside = MissionFrame("inside","indoor_mocap","WORLD_FLU","inside-origin","SITE_RELATIVE")
        self.outside = MissionFrame("outside","outdoor_rtk","ENU","outside-origin","ELLIPSOID")
        self.catalog = LocalizationCatalog((self.inside,self.outside),(
            LocalizationAssignment("id-a","inside","cal-a"),
            LocalizationAssignment("id-a","outside")))
        self.state = VehicleState("candidate-a",11,1,
            world=WorldKinematicState(Vector3(1,2,3),Vector3(0,0,0),"WORLD_FLU",True,DataTimestamp(123)),
            estimator=EstimatorState(horizontal_position_valid=True,vertical_position_valid=True),
            reset=ResetState(7,DataTimestamp(123)))
        self.origin = GeographicOrigin("outside-origin",
            GeodeticPoint(0,0,10,"ELLIPSOID"),"MISSION_ORIGIN")
        self.record = RecordedGlobalPosition("id-a","SYNTHETIC",
            GeodeticPoint(0,0,13,"ELLIPSOID"),456,8)

    def indoor(self, **kwargs):
        args = dict(vehicle_id="id-a",frame_id="inside",state=self.state)
        args.update(kwargs)
        return indoor_observation(self.catalog,self.registry,**args)

    def outdoor(self, **kwargs):
        args = dict(vehicle_id="id-a",frame_id="outside",origin=self.origin,record=self.record)
        args.update(kwargs)
        return outdoor_observation(self.catalog,self.registry,**args)

    def test_indoor_preserves_recorded_world_and_timestamp(self):
        before = self.state.world
        obs = self.indoor()
        self.assertIsInstance(obs, LocalizationObservation)
        self.assertEqual(obs.position_m,Vector3(1,2,3))
        self.assertEqual(obs.velocity_mps,Vector3(0,0,0))
        self.assertEqual((obs.vehicle_id,obs.frame_id,obs.source,obs.received_ns,obs.reset_counter),
                         ("id-a","inside","PX4_EKF_LOCAL",123,7))
        self.assertEqual(obs.quality,"UNVERIFIED")
        self.assertIs(self.state.world,before)

    def test_indoor_rejects_identity_frame_and_transform_mismatch(self):
        for changed in (
            replace(self.state,sys_id=12),
            replace(self.state,comp_id=2),
            replace(self.state,world=replace(self.state.world,frame="ENU")),
            replace(self.state,world=replace(self.state.world,transform_valid=False)),
            replace(self.state,world=replace(self.state.world,position=None)),
            replace(self.state,world=replace(self.state.world,timestamp=DataTimestamp())),
        ):
            with self.subTest(changed=changed),self.assertRaises(ValueError):
                self.indoor(state=changed)
        with self.assertRaises(ValueError):
            self.indoor(frame_id="outside")

    def test_indoor_reports_unknown_estimator_flags_without_readiness(self):
        obs = self.indoor(state=replace(self.state,estimator=EstimatorState()))
        self.assertEqual(obs.quality,"DEGRADED")
        self.assertEqual(obs.received_ns,123)

    def test_indoor_rejects_different_calibration_reference(self):
        self.catalog = replace(self.catalog,assignments=(
            LocalizationAssignment("id-a","inside","other-cal"),))
        with self.assertRaises(ValueError):
            self.indoor()

    def test_outdoor_uses_explicit_origin_and_common_contract(self):
        obs = self.outdoor()
        self.assertEqual(obs.vehicle_id,self.indoor().vehicle_id)
        self.assertEqual((obs.frame_id,obs.source,obs.received_ns,obs.reset_counter),
                         ("outside","SYNTHETIC",456,8))
        self.assertEqual(obs.position_m,Vector3(0,0,3))
        self.assertIsNone(obs.velocity_mps)
        self.assertEqual(obs.quality,"UNVERIFIED")

    def test_outdoor_rejects_bad_reference_and_height(self):
        for origin in (replace(self.origin,kind="EKF_ORIGIN"),
                       replace(self.origin,kind="HOME_REFERENCE"),
                       replace(self.origin,origin_ref="wrong")):
            with self.subTest(origin=origin),self.assertRaises(ValueError):
                self.outdoor(origin=origin)
        for datum in ("ORTHOMETRIC","UNKNOWN"):
            record = replace(self.record,point=replace(self.record.point,height_reference=datum))
            with self.assertRaises(ValueError):
                self.outdoor(record=record)
        with self.assertRaises(ValueError):
            self.outdoor(record=replace(self.record,vehicle_id="id-b"))
        with self.assertRaises(ValueError):
            self.outdoor(frame_id="inside")

    def test_outdoor_record_rejects_raw_gnss_and_invalid_time(self):
        for changes in ({"source":"RAW_GNSS"},{"received_ns":True},{"reset_counter":-1}):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                replace(self.record,**changes)

    def test_disabled_profile_rejects_both_adapters(self):
        self.registry = VehicleRegistry([replace(self.profile,enabled=False)],source_system_id=245)
        with self.assertRaises(ValueError):
            self.indoor()
        with self.assertRaises(ValueError):
            self.outdoor()


if __name__ == "__main__":
    unittest.main(verbosity=2)
