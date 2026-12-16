"""Site-fixed fence declarations for offline inspection, not flight enforcement."""
from dataclasses import dataclass
from fractions import Fraction

from localization.models import identifier, finite_number
from localization.configuration import LocalizationCatalog
from vehicles.profiles import VehicleRegistry


@dataclass(frozen=True)
class Point2:
    x: float
    y: float

    def __post_init__(self):
        if not all(finite_number(v) for v in (self.x, self.y)):
            raise ValueError("Invalid horizontal coordinate")


@dataclass(frozen=True)
class Rectangle:
    minimum: Point2
    maximum: Point2

    def __post_init__(self):
        if not isinstance(self.minimum, Point2) or not isinstance(self.maximum, Point2):
            raise ValueError("Expected rectangle corners")
        if not (self.minimum.x < self.maximum.x and self.minimum.y < self.maximum.y):
            raise ValueError("Degenerate rectangle")


@dataclass(frozen=True)
class Circle:
    center: Point2
    radius_m: float

    def __post_init__(self):
        if not isinstance(self.center, Point2):
            raise ValueError("Expected circle center")
        if not finite_number(self.radius_m) or self.radius_m <= 0:
            raise ValueError("Invalid circle radius")


def _cross(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1]) - (b[1]-a[1])*(c[0]-a[0])


def _on_segment(a, b, c):
    return (min(a[0], b[0]) <= c[0] <= max(a[0], b[0])
            and min(a[1], b[1]) <= c[1] <= max(a[1], b[1]))


def _intersects(a, b, c, d):
    p, q, r, s = _cross(a,b,c), _cross(a,b,d), _cross(c,d,a), _cross(c,d,b)
    if ((p > 0 > q or q > 0 > p) and (r > 0 > s or s > 0 > r)):
        return True
    return ((p == 0 and _on_segment(a,b,c)) or (q == 0 and _on_segment(a,b,d))
            or (r == 0 and _on_segment(c,d,a)) or (s == 0 and _on_segment(c,d,b)))


@dataclass(frozen=True)
class Polygon:
    """Simple horizontal polygon, either winding, implicit closing edge.

    Exact predicates on the represented numeric values avoid float sign
    ambiguity during declaration validation. No holes or self-touching rings.
    Collinear adjacent triples are rejected as a conservative schema policy.
    """
    vertices: tuple[Point2, ...]

    def __post_init__(self):
        if (type(self.vertices) is not tuple or not 3 <= len(self.vertices) <= 256
                or any(not isinstance(p, Point2) for p in self.vertices)):
            raise ValueError("Expected 3 to 256 immutable polygon vertices")
        points = tuple((Fraction(p.x), Fraction(p.y)) for p in self.vertices)
        n = len(points)
        if len(set(points)) != n:
            raise ValueError("Duplicate polygon vertex")
        for i in range(n):
            if _cross(points[i-1], points[i], points[(i+1)%n]) == 0:
                raise ValueError("Collinear adjacent polygon edges")
        area2 = sum(points[i][0]*points[(i+1)%n][1]
                    - points[i][1]*points[(i+1)%n][0] for i in range(n))
        if area2 == 0:
            raise ValueError("Degenerate polygon")
        for i in range(n):
            for j in range(i+1,n):
                if j == i+1 or (i == 0 and j == n-1):
                    continue
                if _intersects(points[i],points[(i+1)%n],points[j],points[(j+1)%n]):
                    raise ValueError("Self-intersecting or self-touching polygon")


@dataclass(frozen=True)
class FenceRegion:
    """Vertical prism in a named mission frame, not a PX4 native fence.

    z_min_m/z_max_m refer to mission Cartesian Z, not MSL/AGL.
    vehicle_id=None denotes a task-wide declaration. Inclusion/exclusion
    are labels only; no membership, combination or boundary policy here.
    """
    region_id: str
    mission_id: str
    frame_id: str
    kind: str
    footprint: Rectangle | Circle | Polygon
    z_min_m: float
    z_max_m: float
    vehicle_id: str | None = None

    def __post_init__(self):
        for label in ("region_id","mission_id","frame_id"):
            identifier(getattr(self,label),label)
        if self.vehicle_id is not None:
            identifier(self.vehicle_id,"vehicle_id")
        if self.kind not in ("INCLUSION","EXCLUSION"):
            raise ValueError("Unsupported region kind")
        if not isinstance(self.footprint,(Rectangle,Circle,Polygon)):
            raise ValueError("Unsupported footprint")
        if not all(finite_number(v) for v in (self.z_min_m,self.z_max_m)):
            raise ValueError("Invalid height interval")
        if self.z_min_m >= self.z_max_m:
            raise ValueError("Degenerate height interval")


@dataclass(frozen=True)
class FenceCatalog:
    regions: tuple[FenceRegion, ...]

    def __post_init__(self):
        if (type(self.regions) is not tuple or not self.regions
                or any(not isinstance(r,FenceRegion) for r in self.regions)):
            raise ValueError("Expected nonempty immutable fence regions")
        keys = {(r.mission_id,r.frame_id,r.region_id) for r in self.regions}
        if len(keys) != len(self.regions):
            raise ValueError("Duplicate region ID in mission/frame")

    def validate_references(self, localization, registry):
        if not isinstance(localization,LocalizationCatalog) or not isinstance(registry,VehicleRegistry):
            raise ValueError("Expected localization catalog and vehicle registry")
        localization.validate_registry(registry)
        assignments = {(a.vehicle_id,a.frame_id) for a in localization.assignments}
        for region in self.regions:
            localization.frame(region.frame_id)
            if region.vehicle_id is not None:
                registry.get(region.vehicle_id)
                if (region.vehicle_id,region.frame_id) not in assignments:
                    raise ValueError("Fence aircraft/frame assignment missing")

    def select(self, localization, registry, *, mission_id, frame_id, vehicle_id):
        """Return all matching task and aircraft declarations without merging them."""
        identifier(mission_id,"mission_id")
        self.validate_references(localization,registry)
        localization.resolve(registry,vehicle_id=vehicle_id,frame_id=frame_id)
        result = tuple(r for r in self.regions if r.mission_id == mission_id
                       and r.frame_id == frame_id and r.vehicle_id in (None,vehicle_id))
        if not result:
            raise ValueError("No matching fence declaration")
        return result
