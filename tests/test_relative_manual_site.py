"""Relative coordinate and manual-site permission checks, with no hardware."""
from types import SimpleNamespace
import unittest

from safety.relative_coordinate_validator import RelativeCoordinateValidator
from safety.relative_flight_authorization import evaluate_relative_flight_authorization
from safety.target_guard import FlightBounds, TargetGuard
from state.vehicle_state import Vector3


class RelativeManualSiteTests(unittest.TestCase):
    def setUp(self):
        self.validator=RelativeCoordinateValidator()
        self.state=SimpleNamespace(estimator=SimpleNamespace(heading_valid=True))
        self.feedback=SimpleNamespace(armed=True,airborne=True,offboard=False,
                                      main_mode=3,heartbeat_fresh=True,landed_state_fresh=True)
        self.safety=SimpleNamespace(ready=True)
        self.coordinates=self.validator.check_target(Vector3(0,0,2.3))
        self.confirmations=dict(site_confirmed=True,heading_confirmed=True,
                                manual_authorized=True,reset_monitor_verified=True,
                                handover_verified=True,stable_hover=True)

    def authorize(self,**overrides):
        return evaluate_relative_flight_authorization(
            self.state,self.feedback,self.safety,self.coordinates,
            **{**self.confirmations,**overrides})

    def test_finite_world_coordinates_are_not_a_geofence(self):
        for point in (Vector3(0,0,2.3),Vector3(-100,200,-25),Vector3(0,0,0)):
            self.assertTrue(self.validator.check_target(point).accepted)
        legacy=TargetGuard(FlightBounds(Vector3(-3,-3,0),Vector3(3,3,2),.05))
        self.assertFalse(legacy.check_target(Vector3(0,0,2.3)).accepted)

    def test_nonfinite_and_frame_errors_remain_rejected(self):
        for point in (Vector3(float("nan"),0,0),Vector3(0,float("inf"),0),
                      Vector3(0,0,None)):
            self.assertIn("TARGET_NOT_FINITE",self.validator.check_target(point).reasons)
        self.assertIn("TARGET_FRAME_MISMATCH",
                      self.validator.check_target(Vector3(0,0,2.3),frame="LOCAL_NED").reasons)
        self.assertIn("TARGET_NOT_VECTOR3",self.validator.check_target(None).reasons)

    def test_explicit_manual_site_confirmation_is_required(self):
        self.assertTrue(self.authorize().authorized)
        for key,reason in (
            ("site_confirmed","MANUAL_PHYSICAL_SITE_CONFIRMATION_REQUIRED"),
            ("manual_authorized","MANUAL_AUTHORIZATION_REQUIRED"),
            ("heading_confirmed","HEADING_NOT_VERIFIED"),
            ("reset_monitor_verified","RESET_MONITOR_UNVERIFIED"),
            ("handover_verified","FAILSAFE_HANDOVER_UNVERIFIED"),
            ("stable_hover","STABLE_HOVER_REQUIRED")):
            with self.subTest(key=key):
                result=self.authorize(**{key:False})
                self.assertFalse(result.authorized)
                self.assertIn(reason,result.reasons)

    def test_invalid_feedback_and_state_still_reject(self):
        for key,reason in (
            ("armed","VEHICLE_NOT_ARMED"),("airborne","VEHICLE_NOT_AIRBORNE"),
            ("heartbeat_fresh","FLIGHT_FEEDBACK_NOT_READY"),
            ("landed_state_fresh","FLIGHT_FEEDBACK_NOT_READY")):
            setattr(self.feedback,key,False)
            self.assertIn(reason,self.authorize().reasons)
            setattr(self.feedback,key,True)
        self.feedback.main_mode=2
        self.assertIn("INITIAL_MODE_INVALID",self.authorize().reasons)
        self.feedback.main_mode=3
        self.feedback.offboard=True
        self.assertIn("INITIAL_MODE_INVALID",self.authorize().reasons)
        self.feedback.offboard=False
        self.state.estimator.heading_valid=False
        self.assertIn("HEADING_NOT_VERIFIED",self.authorize().reasons)
        self.state.estimator.heading_valid=True
        self.safety.ready=False
        self.assertIn("STATE_NOT_READY",self.authorize().reasons)
        self.safety.ready=True
        self.coordinates=self.validator.check_target(Vector3(0,0,float("nan")))
        self.assertIn("POSITION_COORDINATES_INVALID",self.authorize().reasons)

    def test_auto_takeoff_needs_explicit_support_and_hover_proof(self):
        self.feedback.main_mode = 4
        self.feedback.sub_mode = 2
        self.assertFalse(self.authorize().authorized)
        self.assertTrue(self.authorize(allow_takeoff=True).authorized)
        self.assertFalse(self.authorize(allow_takeoff=True, stable_hover=False).authorized)
        for sub in (None, 0, 1, 3, 4, 5, 6, 8):
            self.feedback.sub_mode = sub
            self.assertFalse(self.authorize(allow_takeoff=True).authorized)


if __name__=="__main__":
    unittest.main()
