"""Offline localization metadata and observation contracts, not flight authority."""
from dataclasses import dataclass
import math
import re

from state.vehicle_state import Vector3

_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}")


def identifier(value, label):
    if not isinstance(value, str) or not _ID.fullmatch(value):
        raise ValueError(f"Invalid {label}")


def finite_number(value):
    if type(value) not in (int, float):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


@dataclass(frozen=True)
class MissionFrame:
    """Named, environment-specific Cartesian frame in meters, Z upward.

    origin_ref is a declaration, not a verified origin. For outdoor ENU the
    vertical datum describes the underlying reference heights, not AGL.
    """
    frame_id: str
    environment: str
    axes: str
    origin_ref: str
    height_reference: str

    def __post_init__(self):
        identifier(self.frame_id, "frame_id")
        identifier(self.origin_ref, "origin_ref")
        if self.environment == "indoor_mocap":
            if self.axes != "WORLD_FLU" or self.height_reference != "SITE_RELATIVE":
                raise ValueError("Indoor frame requires WORLD_FLU and site-relative height")
        elif self.environment == "outdoor_rtk":
            if self.axes != "ENU" or self.height_reference not in (
                "ELLIPSOID", "ORTHOMETRIC", "UNKNOWN"
            ):
                raise ValueError("Outdoor frame requires ENU and explicit height reference")
        elif self.environment == "sitl":
            if self.axes not in ("WORLD_FLU", "ENU") or self.height_reference != "SITE_RELATIVE":
                raise ValueError("SITL frame requires declared axes and site-relative height")
        else:
            raise ValueError("Unsupported environment")


@dataclass(frozen=True)
class LocalizationAssignment:
    """A separate localization declaration for one stable aircraft ID and site."""
    vehicle_id: str
    frame_id: str
    calibration_ref: str | None = None

    def __post_init__(self):
        identifier(self.vehicle_id, "vehicle_id")
        identifier(self.frame_id, "frame_id")
        if self.calibration_ref is not None:
            identifier(self.calibration_ref, "calibration_ref")


@dataclass(frozen=True)
class LocalizationObservation:
    """Read-only candidate observation in a named mission frame.

    A value is not necessarily trustworthy. No method declares flight readiness.
    Receive time is ground monotonic nanoseconds; the reset counter is optional
    and scoped to the source/session. No comparison across different clocks.
    """
    vehicle_id: str
    frame_id: str
    source: str
    received_ns: int
    position_m: Vector3 | None = None
    velocity_mps: Vector3 | None = None
    reset_counter: int | None = None
    quality: str = "UNVERIFIED"

    def __post_init__(self):
        identifier(self.vehicle_id, "vehicle_id")
        identifier(self.frame_id, "frame_id")
        if self.source not in ("PX4_EKF_LOCAL", "PX4_EKF_GLOBAL", "SYNTHETIC"):
            raise ValueError("Unsupported observation source")
        if type(self.received_ns) is not int or self.received_ns < 0:
            raise ValueError("Invalid monotonic receive time")
        if self.reset_counter is not None and (
            type(self.reset_counter) is not int or self.reset_counter < 0
        ):
            raise ValueError("Invalid reset counter")
        if self.quality not in ("UNVERIFIED", "DEGRADED", "INVALID"):
            raise ValueError("Only non-authorizing quality labels are defined")
        for vector in (self.position_m, self.velocity_mps):
            if vector is not None and (
                not isinstance(vector, Vector3)
                or not all(finite_number(v) for v in vector.as_tuple())
            ):
                raise ValueError("Invalid observation vector")
