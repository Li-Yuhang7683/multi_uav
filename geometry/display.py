"""Offline body-local geometry for display; no telemetry or safety decisions."""
from dataclasses import dataclass
import math

from state.vehicle_state import Vector3
from localization.models import finite_number
from .models import BodyEnvelope, BoxComponent


# Corner order: bottom face then top face; same connectivity for every box.
_SIGNS = ((-1,-1,-1),(1,-1,-1),(1,1,-1),(-1,1,-1),
          (-1,-1,1),(1,-1,1),(1,1,1),(-1,1,1))
BOX_EDGES = ((0,1),(1,2),(2,3),(3,0),(4,5),(5,6),(6,7),(7,4),
             (0,4),(1,5),(2,6),(3,7))


@dataclass(frozen=True)
class DisplayBox:
    component_id: str
    corners_m: tuple[Vector3, ...]


@dataclass(frozen=True)
class EnvelopeDisplay:
    vehicle_id: str
    body_reference: str
    body_axes: str
    boxes: tuple[DisplayBox, ...]


def _rotation(component):
    values = component.orientation_wxyz.as_tuple()
    norm = math.hypot(*values)
    w,x,y,z = (v/norm for v in values)
    return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
            (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
            (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))


def component_corners(component):
    """Generate display vertices in declared BODY_FLU, not a world pose."""
    if not isinstance(component, BoxComponent):
        raise ValueError("Expected box component")
    rotation = _rotation(component)
    half = tuple(v/2 for v in component.size_m.as_tuple())
    center = component.center_m.as_tuple()
    if any(v <= 0 for v in half):
        raise ValueError("Box size not representable for display")
    corners = []
    for signs in _SIGNS:
        local = tuple(s*h for s,h in zip(signs,half))
        values = tuple(c+sum(a*b for a,b in zip(row,local))
                       for c,row in zip(center,rotation))
        if not all(finite_number(v) for v in values):
            raise ValueError("Nonfinite display corner")
        corners.append(Vector3(*values))
    if len(set(corners)) != 8:
        raise ValueError("Collapsed display vertices")
    return tuple(corners)


def envelope_display(envelope):
    """Retain each component's vertices and identity, including concave voids.

    The display is a local preview, not a verified physical shape, global
    position, collision detector, or permission to execute any movement.
    """
    if not isinstance(envelope, BodyEnvelope):
        raise ValueError("Expected body envelope")
    return EnvelopeDisplay(
        envelope.vehicle_id,envelope.body_reference,envelope.body_axes,
        tuple(DisplayBox(c.component_id,component_corners(c))
              for c in envelope.components),
    )
