"""Offline reference and geodesy regression; synthetic fixtures only."""
from dataclasses import replace
import math
import unittest

from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog
from localization.geodesy import GeodeticPoint, GeographicOrigin, LocalTangentPlane, to_ecef
from localization.references import reference_manifest, reference_digest
from state.vehicle_state import Vector3


class GeodesyTests(unittest.TestCase):
    def assert_vector(self, actual, expected, places=7):
        for a,b in zip(actual.as_tuple(), expected):
            self.assertAlmostEqual(a,b,places=places)

    def origin(self, lat=0, lon=0):
        return GeographicOrigin("origin", GeodeticPoint(lat,lon,0,"ELLIPSOID"),
                                "MISSION_ORIGIN")

    def test_wgs84_axis_fixtures(self):
        # Independent defining/semi-minor axis values, no real test site.
        self.assert_vector(to_ecef(GeodeticPoint(0,0,0,"ELLIPSOID")), (6378137,0,0))
        self.assert_vector(to_ecef(GeodeticPoint(0,90,0,"ELLIPSOID")), (0,6378137,0))
        self.assert_vector(to_ecef(GeodeticPoint(90,0,0,"ELLIPSOID")), (0,0,6356752.314245179))
        self.assert_vector(to_ecef(GeodeticPoint(0,0,100,"ELLIPSOID")), (6378237,0,0))

    def test_enu_axes_and_zero(self):
        plane = LocalTangentPlane(self.origin())
        self.assert_vector(plane.ecef_to_enu(Vector3(6378137,0,0)), (0,0,0))
        self.assert_vector(plane.ecef_to_enu(Vector3(6378140,1,2)), (1,2,3))
        self.assert_vector(plane.enu_to_ecef(Vector3(1,2,3)), (6378140,1,2))

    def test_roundtrip_arbitrary_angles_and_antimeridian(self):
        for lat,lon in ((25,120),(-35,-170),(0,180),(80,30)):
            plane = LocalTangentPlane(self.origin(lat,lon))
            v = Vector3(12.3,-4.5,0.7)
            self.assert_vector(plane.ecef_to_enu(plane.enu_to_ecef(v)), v.as_tuple())
        a = to_ecef(GeodeticPoint(0,180,0,"ELLIPSOID"))
        b = to_ecef(GeodeticPoint(0,-180,0,"ELLIPSOID"))
        self.assert_vector(a,b.as_tuple())

    def test_mission_reference_not_home_or_ekf(self):
        origin = self.origin()
        frame = MissionFrame("site","outdoor_rtk","ENU","origin","ELLIPSOID")
        origin.check_mission_frame(frame)
        for kind in ("HOME_REFERENCE","EKF_ORIGIN"):
            other = replace(origin,kind=kind)
            with self.assertRaises(ValueError):
                other.check_mission_frame(frame)
            with self.assertRaises(ValueError):
                LocalTangentPlane(other)
        with self.assertRaises(ValueError):
            origin.check_mission_frame(replace(frame,origin_ref="different"))

    def test_invalid_datum_coordinates_and_poles(self):
        for datum in ("UNKNOWN","ORTHOMETRIC"):
            point = GeodeticPoint(0,0,0,datum)
            with self.assertRaises(ValueError):
                to_ecef(point)
            with self.assertRaises(ValueError):
                LocalTangentPlane(GeographicOrigin("origin",point,"MISSION_ORIGIN"))
        for args in ((91,0,0),(0,181,0),(True,0,0),(0,0,float("nan")),
                     (0,0,10**400)):
            with self.assertRaises(ValueError):
                GeodeticPoint(*args,"ELLIPSOID")
        with self.assertRaises(ValueError):
            LocalTangentPlane(self.origin(90,0))
        with self.assertRaises(ValueError):
            self.origin().check_mission_frame(
                MissionFrame("site","outdoor_rtk","ENU","origin","UNKNOWN"))

    def test_invalid_cartesian_inputs(self):
        plane = LocalTangentPlane(self.origin())
        for point in (Vector3(float("inf"),0,0), Vector3(True,0,0), None):
            for fn in (plane.ecef_to_enu,plane.enu_to_ecef):
                with self.assertRaises(ValueError):
                    fn(point)


class ReferenceTests(unittest.TestCase):
    def fixture(self):
        frame = MissionFrame("site","indoor_mocap","WORLD_FLU","site-origin","SITE_RELATIVE")
        catalog = LocalizationCatalog((frame,),(
            LocalizationAssignment("id-a","site","cal-a"),
            LocalizationAssignment("id-b","site","cal-b")))
        contents = {("origin","site-origin"):b"synthetic origin",
                    ("calibration","cal-a"):b"synthetic A",
                    ("calibration","cal-b"):b"synthetic B"}
        return catalog,contents

    def test_digest_includes_external_content(self):
        catalog,contents = self.fixture()
        before = reference_digest(catalog,contents)
        self.assertEqual(before, reference_digest(catalog,dict(reversed(list(contents.items())))))
        changed = dict(contents)
        changed["calibration","cal-a"] = b"changed synthetic A"
        self.assertNotEqual(before,reference_digest(catalog,changed))
        changed = dict(contents)
        changed["origin","site-origin"] = b"changed origin"
        self.assertNotEqual(before,reference_digest(catalog,changed))
        self.assertEqual(len(reference_manifest(catalog,contents)["references"]),3)

    def test_reject_incomplete_or_invalid_content(self):
        catalog,contents = self.fixture()
        for value in (b"", "claimed hash", None):
            changed = dict(contents)
            changed["calibration","cal-a"] = value
            with self.assertRaises(ValueError):
                reference_manifest(catalog,changed)
        changed = dict(contents)
        changed.pop(("origin","site-origin"))
        with self.assertRaises(ValueError):
            reference_manifest(catalog,changed)
        changed = dict(contents)
        changed["origin","extra"] = b"unexpected"
        with self.assertRaises(ValueError):
            reference_manifest(catalog,changed)


if __name__ == "__main__":
    unittest.main(verbosity=2)
