"""Offline task declaration, not a route generator or execution authority."""
from dataclasses import dataclass

from localization.models import finite_number, identifier


@dataclass(frozen=True)
class HorizontalOffset:
    """Declared horizontal offset in leader-heading forward/left axes, meters."""
    forward_m: float
    left_m: float

    def __post_init__(self):
        if not all(finite_number(v) for v in (self.forward_m,self.left_m)):
            raise ValueError("Invalid horizontal offset")


@dataclass(frozen=True)
class RelativeTask:
    """Unverified operator inputs for a rehearsal.

    Heights are relative to the declared leader reference, with up positive.
    No default heights, implicit heading, live target construction or safety
    clearance. The two offsets do not encode separate vertical coordinates.
    """
    leader_vehicle_id: str
    follower_vehicle_id: str
    frame_id: str
    relative_yaw_deg: float
    upper_height_m: float
    first_horizontal: HorizontalOffset
    lower_height_m: float
    final_horizontal: HorizontalOffset

    def __post_init__(self):
        for label in ("leader_vehicle_id","follower_vehicle_id","frame_id"):
            identifier(getattr(self,label),label)
        if self.leader_vehicle_id == self.follower_vehicle_id:
            raise ValueError("Distinct aircraft required")
        if not all(finite_number(v) for v in (
            self.relative_yaw_deg,self.upper_height_m,self.lower_height_m
        )):
            raise ValueError("Invalid task number")
        if not -180 <= self.relative_yaw_deg <= 180:
            raise ValueError("Relative yaw outside declared range")
        if self.upper_height_m <= 0 or self.lower_height_m >= self.upper_height_m:
            raise ValueError("Inconsistent declared height order")
        if not all(isinstance(p,HorizontalOffset) for p in (
            self.first_horizontal,self.final_horizontal
        )):
            raise ValueError("Expected horizontal offsets")

    def validate_references(self, localization, registry):
        """Check declarations only; not actual identity, origin or readiness."""
        from localization.configuration import LocalizationCatalog
        from vehicles.profiles import VehicleRegistry
        if not isinstance(localization,LocalizationCatalog) or not isinstance(registry,VehicleRegistry):
            raise ValueError("Expected localization catalog and vehicle registry")
        for vehicle_id in (self.leader_vehicle_id,self.follower_vehicle_id):
            localization.resolve(registry,vehicle_id=vehicle_id,frame_id=self.frame_id)


@dataclass(frozen=True)
class RelativeWaypoint:
    """Display-only point in leader-heading FLU, not a displacement from the last point.

    Z is relative to leader height, not AGL. No implied path or clearance.
    """
    forward_m: float
    left_m: float
    up_m: float
    relative_yaw_deg: float

    def __post_init__(self):
        if not all(finite_number(v) for v in (
            self.forward_m, self.left_m, self.up_m, self.relative_yaw_deg
        )):
            raise ValueError("Invalid relative waypoint number")
        if not -180 <= self.relative_yaw_deg <= 180:
            raise ValueError("Relative yaw outside declared range")


@dataclass(frozen=True)
class RelativeWaypointTask:
    """Ordered static waypoint declarations; no execution authority."""
    leader_vehicle_id: str
    follower_vehicle_id: str
    frame_id: str
    waypoints: tuple[RelativeWaypoint, ...]

    def __post_init__(self):
        for label in ("leader_vehicle_id", "follower_vehicle_id", "frame_id"):
            identifier(getattr(self, label), label)
        if self.leader_vehicle_id == self.follower_vehicle_id:
            raise ValueError("Distinct aircraft required")
        if (not isinstance(self.waypoints, tuple) or not self.waypoints
                or not all(isinstance(p, RelativeWaypoint) for p in self.waypoints)):
            raise ValueError("Expected nonempty immutable relative waypoint tuple")

    def validate_references(self, localization, registry):
        """Check declarations only, reusing the legacy reference contract."""
        RelativeTask.validate_references(self, localization, registry)


@dataclass(frozen=True)
class MixedReviewPlan:
    """Immutable display-only declaration for the mixed-reference rehearsal.

    Initial four stages share one relative heading. Descent reuses the
    first horizontal offset; later points have independent XYZ and heading.
    No actual altitude, path, clearance or execution approval is implied.
    """
    leader_vehicle_id: str
    follower_vehicle_id: str
    frame_id: str
    relative_yaw_deg: float
    upper_height_m: float
    first_horizontal: HorizontalOffset
    lower_height_m: float
    waypoints: tuple[RelativeWaypoint, ...]

    def __post_init__(self):
        for label in ("leader_vehicle_id", "follower_vehicle_id", "frame_id"):
            identifier(getattr(self, label), label)
        if self.leader_vehicle_id == self.follower_vehicle_id:
            raise ValueError("Distinct aircraft required")
        if not all(finite_number(v) for v in (
                self.relative_yaw_deg, self.upper_height_m, self.lower_height_m)):
            raise ValueError("Invalid mixed review number")
        if not -180 <= self.relative_yaw_deg <= 180:
            raise ValueError("Relative yaw outside declared range")
        if self.upper_height_m <= 0 or self.lower_height_m >= self.upper_height_m:
            raise ValueError("Inconsistent declared height order")
        if not isinstance(self.first_horizontal, HorizontalOffset):
            raise ValueError("Expected first horizontal offset")
        if (not isinstance(self.waypoints, tuple)
                or not all(isinstance(p, RelativeWaypoint) for p in self.waypoints)):
            raise ValueError("Expected immutable relative waypoint tuple")

    def validate_references(self, localization, registry):
        RelativeTask.validate_references(self, localization, registry)
