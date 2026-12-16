"""Offline WGS84 geodesy for inspecting reference data, not a flight adapter."""
from dataclasses import dataclass
import math

from state.vehicle_state import Vector3
from .models import finite_number, identifier, MissionFrame

# WGS84 defining ellipsoid constants (meters and inverse flattening).
A = 6378137.0
F = 1.0 / 298.257223563
E2 = F * (2.0 - F)


@dataclass(frozen=True)
class GeodeticPoint:
    latitude_deg: float
    longitude_deg: float
    height_m: float
    height_reference: str

    def __post_init__(self):
        if not all(finite_number(v) for v in
                   (self.latitude_deg, self.longitude_deg, self.height_m)):
            raise ValueError("Nonfinite geographic coordinate")
        if not -90 <= self.latitude_deg <= 90 or not -180 <= self.longitude_deg <= 180:
            raise ValueError("Geographic angle out of range")
        if self.height_reference not in ("ELLIPSOID", "ORTHOMETRIC", "UNKNOWN"):
            raise ValueError("Unsupported geographic height reference")


def to_ecef(point):
    """Convert explicitly ellipsoidal WGS84 coordinates to ECEF meters."""
    if not isinstance(point, GeodeticPoint) or point.height_reference != "ELLIPSOID":
        raise ValueError("Explicit WGS84 ellipsoid height required")
    lat = math.radians(point.latitude_deg)
    lon = math.radians(point.longitude_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    n = A / math.sqrt(1.0 - E2 * sin_lat ** 2)
    h = point.height_m
    xyz = Vector3((n + h) * cos_lat * math.cos(lon),
                  (n + h) * cos_lat * math.sin(lon),
                  (n * (1.0 - E2) + h) * sin_lat)
    if not all(finite_number(v) for v in xyz.as_tuple()):
        raise ValueError("Nonfinite ECEF result")
    return xyz


@dataclass(frozen=True)
class GeographicOrigin:
    origin_ref: str
    point: GeodeticPoint
    kind: str

    def __post_init__(self):
        identifier(self.origin_ref, "origin_ref")
        if not isinstance(self.point, GeodeticPoint):
            raise ValueError("Expected geographic point")
        if self.kind not in ("MISSION_ORIGIN", "EKF_ORIGIN", "HOME_REFERENCE"):
            raise ValueError("Unknown origin kind")

    def check_mission_frame(self, frame):
        """Check declared references, not actual geographic accuracy."""
        if not isinstance(frame, MissionFrame) or frame.environment != "outdoor_rtk":
            raise ValueError("Outdoor mission frame required")
        if self.kind != "MISSION_ORIGIN" or self.origin_ref != frame.origin_ref:
            raise ValueError("Mission origin reference mismatch")
        if (frame.height_reference != "ELLIPSOID"
                or self.point.height_reference != frame.height_reference):
            raise ValueError("Explicit matching ellipsoid height required")


@dataclass(frozen=True)
class LocalTangentPlane:
    """Pure ECEF/ENU rotation and translation, not PX4 local-frame conversion."""
    origin: GeographicOrigin

    def __post_init__(self):
        if not isinstance(self.origin, GeographicOrigin):
            raise ValueError("Expected geographic origin")
        if self.origin.kind != "MISSION_ORIGIN":
            raise ValueError("A mission origin must be selected explicitly")
        to_ecef(self.origin.point)
        # Longitude at a geographic pole cannot specify a unique local east
        # direction without an additional convention.
        if abs(self.origin.point.latitude_deg) == 90:
            raise ValueError("Polar tangent frame not supported")

    def _basis(self):
        lat = math.radians(self.origin.point.latitude_deg)
        lon = math.radians(self.origin.point.longitude_deg)
        s, c = math.sin(lat), math.cos(lat)
        t, u = math.sin(lon), math.cos(lon)
        return ((-t, u, 0.0), (-s*u, -s*t, c), (c*u, c*t, s))

    @staticmethod
    def _values(vector):
        if not isinstance(vector, Vector3) or not all(
            finite_number(v) for v in vector.as_tuple()
        ):
            raise ValueError("Invalid Cartesian vector")
        return vector.as_tuple()

    def ecef_to_enu(self, point):
        xyz = self._values(point)
        origin = to_ecef(self.origin.point).as_tuple()
        delta = tuple(x-y for x,y in zip(xyz, origin))
        result = Vector3(*(sum(a*b for a,b in zip(row, delta)) for row in self._basis()))
        self._values(result)
        return result

    def enu_to_ecef(self, point):
        enu = self._values(point)
        origin = to_ecef(self.origin.point).as_tuple()
        basis = self._basis()
        result = Vector3(*(origin[i] + sum(basis[j][i]*enu[j] for j in range(3))
                           for i in range(3)))
        self._values(result)
        return result
