"""Immutable offline geometry declarations, not a collision or flight authority."""
from dataclasses import dataclass
import math

from state.vehicle_state import Vector3, Quaternion
from localization.models import finite_number, identifier
from vehicles.profiles import VehicleRegistry

PURPOSES = ("PHYSICAL_OCCUPANCY", "PROTECTION", "VIRTUAL_INTERACTION")


@dataclass(frozen=True)
class BoxComponent:
    """Box full side lengths in meters; center relative to declared body origin.

    orientation_wxyz rotates component-local axes into BODY_FLU. No actual
    measurement, collision clearance or overlap permission is implied.
    """
    component_id: str
    purpose: str
    size_m: Vector3
    center_m: Vector3
    orientation_wxyz: Quaternion

    def __post_init__(self):
        identifier(self.component_id, "component_id")
        if self.purpose not in PURPOSES:
            raise ValueError("Unsupported component purpose")
        for vector in (self.size_m, self.center_m):
            if not isinstance(vector, Vector3) or not all(
                finite_number(v) for v in vector.as_tuple()
            ):
                raise ValueError("Invalid component vector")
        if any(v <= 0 for v in self.size_m.as_tuple()):
            raise ValueError("Box side lengths must be positive")
        q = self.orientation_wxyz
        if not isinstance(q, Quaternion) or not all(
            finite_number(v) for v in q.as_tuple()
        ):
            raise ValueError("Invalid component quaternion")
        if not math.isclose(math.hypot(*q.as_tuple()), 1.0,
                            rel_tol=0.0, abs_tol=1e-9):
            raise ValueError("Component quaternion must be unit length")


@dataclass(frozen=True)
class BodyEnvelope:
    """Union of declared boxes attached to a stable aircraft identity.

    The body reference is an explicit label, not a measured FC origin.
    BODY_FLU: forward, left, up. Not PX4 FRD. Components with different
    purposes remain separate; an interaction volume grants no permission.
    """
    vehicle_id: str
    body_reference: str
    body_axes: str
    components: tuple[BoxComponent, ...]

    def __post_init__(self):
        identifier(self.vehicle_id, "vehicle_id")
        identifier(self.body_reference, "body_reference")
        if self.body_axes != "BODY_FLU":
            raise ValueError("Explicit BODY_FLU geometry required")
        if type(self.components) is not tuple or not self.components or any(
            not isinstance(c, BoxComponent) for c in self.components
        ):
            raise ValueError("Expected nonempty immutable box components")
        if len({c.component_id for c in self.components}) != len(self.components):
            raise ValueError("Duplicate component ID")
        if not any(c.purpose == "PHYSICAL_OCCUPANCY" for c in self.components):
            raise ValueError("Physical occupancy declaration required")

    def by_purpose(self, purpose):
        if purpose not in PURPOSES:
            raise ValueError("Unsupported component purpose")
        return tuple(c for c in self.components if c.purpose == purpose)


@dataclass(frozen=True)
class EnvelopeCatalog:
    """Geometry metadata for several independent aircraft, not role-specific."""
    envelopes: tuple[BodyEnvelope, ...]

    def __post_init__(self):
        if type(self.envelopes) is not tuple or not self.envelopes or any(
            not isinstance(e, BodyEnvelope) for e in self.envelopes
        ):
            raise ValueError("Expected nonempty immutable envelope declarations")
        if len({e.vehicle_id for e in self.envelopes}) != len(self.envelopes):
            raise ValueError("Duplicate aircraft envelope")

    def validate_registry(self, registry):
        if not isinstance(registry, VehicleRegistry):
            raise ValueError("Expected vehicle registry")
        for envelope in self.envelopes:
            registry.get(envelope.vehicle_id)

    def resolve(self, registry, *, vehicle_id):
        self.validate_registry(registry)
        profile = registry.get(vehicle_id)
        if not profile.enabled:
            raise ValueError("Disabled vehicle")
        for envelope in self.envelopes:
            if envelope.vehicle_id == vehicle_id:
                return envelope
        raise ValueError("No geometry declaration for selected aircraft")
