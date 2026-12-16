"""Versioned companion catalog for localization declarations.

Keep the V1 vehicle journal and legacy files unchanged. A catalog is metadata,
not a replacement for the existing flight entry-point binding or calibration.
"""
from dataclasses import asdict, dataclass, fields
from hashlib import sha256

from vehicles.configuration import require_keys, encode_json, parse_json
from vehicles.profiles import VehicleRegistry
from .models import MissionFrame, LocalizationAssignment

CATALOG_SCHEMA_VERSION = 1


@dataclass(frozen=True)
class LocalizationCatalog:
    frames: tuple[MissionFrame, ...]
    assignments: tuple[LocalizationAssignment, ...]

    def __post_init__(self):
        if type(self.frames) is not tuple or not self.frames or any(
            not isinstance(f, MissionFrame) for f in self.frames
        ):
            raise ValueError("Expected nonempty immutable frame declarations")
        if type(self.assignments) is not tuple or any(
            not isinstance(a, LocalizationAssignment) for a in self.assignments
        ):
            raise ValueError("Expected immutable localization assignments")
        frame_ids = {f.frame_id for f in self.frames}
        if len(frame_ids) != len(self.frames):
            raise ValueError("Duplicate mission frame ID")
        keys = set()
        for entry in self.assignments:
            key = (entry.vehicle_id, entry.frame_id)
            if key in keys:
                raise ValueError("Duplicate aircraft/frame assignment")
            if entry.frame_id not in frame_ids:
                raise ValueError("Unknown mission frame")
            keys.add(key)

    def frame(self, frame_id):
        for frame in self.frames:
            if frame.frame_id == frame_id:
                return frame
        raise ValueError("Unknown mission frame")

    def validate_registry(self, registry):
        if not isinstance(registry, VehicleRegistry):
            raise ValueError("Expected vehicle registry")
        for assignment in self.assignments:
            profile = registry.get(assignment.vehicle_id)
            frame = self.frame(assignment.frame_id)
            # Legacy environment remains unchanged. Physical aircraft can have
            # multiple physical site declarations; SITL stays separate.
            if (profile.environment == "sitl") != (frame.environment == "sitl"):
                raise ValueError("SITL/physical identity mismatch")

    def resolve(self, registry, *, vehicle_id, frame_id):
        """Explicit selection of declarations; not a runtime role/flight binding."""
        self.validate_registry(registry)
        profile = registry.get(vehicle_id)
        if not profile.enabled:
            raise ValueError("Disabled vehicle")
        frame = self.frame(frame_id)
        for assignment in self.assignments:
            if (assignment.vehicle_id, assignment.frame_id) == (vehicle_id, frame_id):
                return frame, assignment
        raise ValueError("No localization declaration for selected aircraft/frame")


def from_legacy_registry(registry, frame):
    """Copy only matching V1 environment declarations; never invent an RTK origin."""
    if not isinstance(registry, VehicleRegistry) or not isinstance(frame, MissionFrame):
        raise ValueError("Expected registry and explicit mission frame")
    catalog = LocalizationCatalog((frame,), tuple(
        LocalizationAssignment(p.vehicle_id, frame.frame_id, p.calibration_ref)
        for p in registry.profiles.values()
        if p.environment == frame.environment
    ))
    catalog.validate_registry(registry)
    return catalog


def export_catalog(catalog):
    if not isinstance(catalog, LocalizationCatalog):
        raise ValueError("Expected LocalizationCatalog")
    return encode_json({
        "schema_version": CATALOG_SCHEMA_VERSION,
        "frames": [asdict(f) for f in sorted(catalog.frames, key=lambda f: f.frame_id)],
        "assignments": [asdict(a) for a in sorted(
            catalog.assignments, key=lambda a: (a.vehicle_id, a.frame_id))],
    })


def import_catalog(data, registry):
    value = require_keys(parse_json(data), ("schema_version", "frames", "assignments"),
                         "localization catalog")
    if type(value["schema_version"]) is not int or value["schema_version"] != CATALOG_SCHEMA_VERSION:
        raise ValueError("Unsupported localization catalog version")
    if not isinstance(value["frames"], list) or not isinstance(value["assignments"], list):
        raise ValueError("Expected frame and assignment lists")
    def load(cls, records):
        keys = [field.name for field in fields(cls)]
        return tuple(cls(**require_keys(item, keys, cls.__name__)) for item in records)
    catalog = LocalizationCatalog(load(MissionFrame, value["frames"]),
                                  load(LocalizationAssignment, value["assignments"]))
    catalog.validate_registry(registry)
    return catalog


def catalog_digest(catalog):
    """Hash declaration content, not external calibration or origin files."""
    return sha256(export_catalog(catalog).encode("utf-8")).hexdigest()
