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
    """Immutable four-stage route with optional subsequent waypoints.

    Alignment, transit and descent share one relative heading. Ascent
    retains the heading measured on entering that stage. Descent defaults
    to the first horizontal offset unless a distinct endpoint is supplied.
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
    descent_horizontal: HorizontalOffset | None = None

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
        if self.descent_horizontal is not None and not isinstance(self.descent_horizontal, HorizontalOffset):
            raise ValueError("Expected descent horizontal offset")
        if (not isinstance(self.waypoints, tuple)
                or not all(isinstance(p, RelativeWaypoint) for p in self.waypoints)):
            raise ValueError("Expected immutable relative waypoint tuple")

    @property
    def descent_xy(self):
        return self.descent_horizontal or self.first_horizontal

    def validate_references(self, localization, registry):
        RelativeTask.validate_references(self, localization, registry)


VISUAL_DOCKING_PLAN = MixedReviewPlan(
    "body_5", "body_4", "WORLD_FLU", relative_yaw_deg=161.445046,
    upper_height_m=1.3, first_horizontal=HorizontalOffset(-.5, -1),
    lower_height_m=.314868, waypoints=(),
    descent_horizontal=HorizontalOffset(.049894, -.485999),
)


HOLD = "hold"


@dataclass(frozen=True)
class RoutePoint:
    """Leader-relative forward/left/up (m) and yaw (deg), or hold at entry.

    Independent axes are available to the shared calculation without widening
    the numeric-only RelativeWaypoint contract of the flight candidate.
    """
    x: float | str
    y: float | str
    z: float | str
    yaw: float | str

    def __post_init__(self):
        if not all(v == HOLD or finite_number(v) for v in (self.x, self.y, self.z, self.yaw)):
            raise ValueError("Expected finite waypoint components or hold")
        if self.yaw != HOLD and not -180 <= self.yaw <= 180:
            raise ValueError("Relative yaw outside declared range")

    @classmethod
    def from_record(cls, point):
        # Names and other presentation metadata never determine axis semantics.
        if not isinstance(point, dict) or not {"x", "y", "z", "yaw"} <= point.keys():
            raise ValueError("Incomplete waypoint")
        return cls(point["x"], point["y"], point["z"], point["yaw"])


@dataclass(frozen=True)
class SavedRelativeRoute:
    """An ordered snapshot of the independently editable workbench axes."""
    leader_vehicle_id: str
    follower_vehicle_id: str
    frame_id: str
    points: tuple[RoutePoint, ...]

    def __post_init__(self):
        for field in ("leader_vehicle_id", "follower_vehicle_id", "frame_id"):
            identifier(getattr(self, field), field)
        if self.leader_vehicle_id == self.follower_vehicle_id:
            raise ValueError("Distinct aircraft required")
        if not isinstance(self.points, tuple) or not self.points or not all(
                isinstance(point, RoutePoint) for point in self.points):
            raise ValueError("Expected a nonempty immutable route")


def mixed_route(plan):
    """Expand the reviewed stages once. Only an entry measurement resolves HOLD."""
    if not isinstance(plan, MixedReviewPlan):
        raise ValueError("Expected mixed review plan")
    h, yaw = plan.first_horizontal, plan.relative_yaw_deg
    final = plan.descent_xy
    return (
        RoutePoint(HOLD, HOLD, HOLD, yaw),
        RoutePoint(HOLD, HOLD, plan.upper_height_m, HOLD),
        RoutePoint(h.forward_m, h.left_m, plan.upper_height_m, yaw),
        RoutePoint(final.forward_m, final.left_m, plan.lower_height_m, yaw),
        *(RoutePoint(p.forward_m, p.left_m, p.up_m, p.relative_yaw_deg) for p in plan.waypoints),
    )
