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
