"""Exact point classification of declared fences for offline inspection only.

No envelope, swept path, margin, verified localization or flight authorization.
"""
from dataclasses import dataclass
from fractions import Fraction

from localization.models import finite_number
from state.vehicle_state import Vector3
from .fences import FenceCatalog, FenceRegion, Point2, Rectangle, Circle, Polygon, _cross, _on_segment


def _xy(point):
    return Fraction(point.x), Fraction(point.y)


def classify_footprint(footprint, point):
    """INSIDE, BOUNDARY or OUTSIDE on the represented numeric coordinates."""
    if not isinstance(point, Point2):
        raise ValueError("Expected Point2")
    x,y = _xy(point)
    if isinstance(footprint, Rectangle):
        a,b = _xy(footprint.minimum), _xy(footprint.maximum)
        if not (a[0] <= x <= b[0] and a[1] <= y <= b[1]):
            return "OUTSIDE"
        if x in (a[0],b[0]) or y in (a[1],b[1]):
            return "BOUNDARY"
        return "INSIDE"
    if isinstance(footprint, Circle):
        cx,cy = _xy(footprint.center)
        d2 = (x-cx)**2 + (y-cy)**2
        r2 = Fraction(footprint.radius_m)**2
        return "INSIDE" if d2 < r2 else "BOUNDARY" if d2 == r2 else "OUTSIDE"
    if isinstance(footprint, Polygon):
        vertices = tuple(_xy(p) for p in footprint.vertices)
        inside = False
        for a,b in zip(vertices, vertices[1:] + vertices[:1]):
            if _cross(a,b,(x,y)) == 0 and _on_segment(a,b,(x,y)):
                return "BOUNDARY"
            # Half-open ray crossing avoids counting vertices twice.
            if (a[1] > y) != (b[1] > y):
                crossing_x = a[0] + (y-a[1])*(b[0]-a[0])/(b[1]-a[1])
                if x < crossing_x:
                    inside = not inside
        return "INSIDE" if inside else "OUTSIDE"
    raise ValueError("Unsupported footprint")


def classify_region(region, point):
    if not isinstance(region,FenceRegion):
        raise ValueError("Expected fence region")
    if not isinstance(point,Vector3) or not all(finite_number(v) for v in point.as_tuple()):
        raise ValueError("Invalid Cartesian point")
    z = Fraction(point.z)
    low,high = Fraction(region.z_min_m),Fraction(region.z_max_m)
    horizontal = classify_footprint(region.footprint,Point2(point.x,point.y))
    if horizontal == "OUTSIDE" or not low <= z <= high:
        return "OUTSIDE"
    if horizontal == "BOUNDARY" or z in (low,high):
        return "BOUNDARY"
    return "INSIDE"


@dataclass(frozen=True)
class RegionFinding:
    region_id: str
    kind: str
    scope: str
    relation: str


@dataclass(frozen=True)
class PointInspection:
    """Only an offline point report. No positive execution authorization."""
    mission_id: str
    frame_id: str
    vehicle_id: str
    findings: tuple[RegionFinding, ...]
    reasons: tuple[str, ...]
    status: str


def inspect_point(catalog, localization, registry, *, mission_id, frame_id, vehicle_id, point):
    """Select named declarations and inspect one point.

    A union of strict interiors within each scope; intersection across scopes
    with inclusion declarations. Exclusions include their boundaries. At least
    one inclusion declaration is required. No margin or whole-body guarantee.
    """
    if not isinstance(catalog,FenceCatalog):
        raise ValueError("Expected fence catalog")
    regions = catalog.select(localization,registry,mission_id=mission_id,
                             frame_id=frame_id,vehicle_id=vehicle_id)
    findings = tuple(RegionFinding(
        r.region_id,r.kind,"TASK" if r.vehicle_id is None else "VEHICLE",
        classify_region(r,point)) for r in regions)
    reasons = []
    if not any(f.kind == "INCLUSION" for f in findings):
        reasons.append("INCLUSION_MISSING")
    for scope in ("TASK","VEHICLE"):
        inclusions = tuple(f for f in findings if f.kind == "INCLUSION" and f.scope == scope)
        if inclusions and not any(f.relation == "INSIDE" for f in inclusions):
            reasons.append(scope + "_INCLUSION_NOT_INTERIOR")
    for finding in findings:
        if finding.kind == "EXCLUSION" and finding.relation != "OUTSIDE":
            reasons.append("EXCLUSION_CONTACT:" + finding.region_id)
    return PointInspection(mission_id,frame_id,vehicle_id,findings,tuple(reasons),
                           "POINT_CONSTRAINT_VIOLATION" if reasons else "POINT_MATCH_UNVERIFIED")
