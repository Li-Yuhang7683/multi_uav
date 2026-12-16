"""Versioned offline geometry interchange. No activation or flight authority."""
from dataclasses import asdict, dataclass
from hashlib import sha256

from state.vehicle_state import Vector3, Quaternion
from localization.configuration import LocalizationCatalog, catalog_digest
from vehicles.configuration import require_keys, encode_json, parse_json
from vehicles.profiles import VehicleRegistry
from .models import BoxComponent, BodyEnvelope, EnvelopeCatalog
from .fences import Point2, Rectangle, Circle, Polygon, FenceRegion, FenceCatalog

SCHEMA_VERSION = 1


@dataclass(frozen=True)
class GeometryConfiguration:
    """Immutable declaration bundle, not a saved revision or measured geometry."""
    envelopes: EnvelopeCatalog
    fences: FenceCatalog
    localization_sha256: str

    def __post_init__(self):
        if not isinstance(self.envelopes, EnvelopeCatalog) or not isinstance(self.fences, FenceCatalog):
            raise ValueError("Expected geometry catalogs")
        digest = self.localization_sha256
        if (not isinstance(digest,str) or len(digest) != 64
                or any(c not in "0123456789abcdef" for c in digest)):
            raise ValueError("Invalid localization digest")

    def validate_references(self, localization, registry):
        if not isinstance(localization,LocalizationCatalog) or not isinstance(registry,VehicleRegistry):
            raise ValueError("Expected localization catalog and vehicle registry")
        if self.localization_sha256 != catalog_digest(localization):
            raise ValueError("Localization declaration digest mismatch")
        self.envelopes.validate_registry(registry)
        self.fences.validate_references(localization,registry)


def _footprint_to_dict(shape):
    if isinstance(shape,Rectangle):
        kind = "RECTANGLE"
    elif isinstance(shape,Circle):
        kind = "CIRCLE"
    elif isinstance(shape,Polygon):
        kind = "POLYGON"
    else:
        raise ValueError("Unsupported footprint")
    return {"shape":kind, **asdict(shape)}


def _region_to_dict(region):
    value = asdict(region)
    value["footprint"] = _footprint_to_dict(region.footprint)
    return value


def export_geometry(config, localization, registry):
    if not isinstance(config,GeometryConfiguration):
        raise ValueError("Expected GeometryConfiguration")
    config.validate_references(localization,registry)
    return encode_json({
        "schema_version":SCHEMA_VERSION,
        "localization_sha256":config.localization_sha256,
        "envelopes":[asdict(e) for e in config.envelopes.envelopes],
        "fences":[_region_to_dict(r) for r in config.fences.regions],
    })


def _list(value, label):
    if not isinstance(value,list):
        raise ValueError("Expected list: " + label)
    return value


def _vec3(value):
    return Vector3(**require_keys(value,("x","y","z"),"vector"))


def _quat(value):
    return Quaternion(**require_keys(value,("w","x","y","z"),"quaternion"))


def _point2(value):
    return Point2(**require_keys(value,("x","y"),"point"))


def _component(value):
    value = require_keys(value,("component_id","size_m","center_m","orientation_wxyz"),"component")
    return BoxComponent(value["component_id"],_vec3(value["size_m"]),
                        _vec3(value["center_m"]),_quat(value["orientation_wxyz"]))


def _envelope(value):
    value = require_keys(value,("vehicle_id","body_reference","body_axes","components"),"envelope")
    return BodyEnvelope(value["vehicle_id"],value["body_reference"],value["body_axes"],
                        tuple(_component(c) for c in _list(value["components"],"components")))


def _footprint(value):
    if not isinstance(value,dict):
        raise ValueError("Expected footprint")
    shape = value.get("shape")
    if shape == "RECTANGLE":
        require_keys(value,("shape","minimum","maximum"),"rectangle")
        return Rectangle(_point2(value["minimum"]),_point2(value["maximum"]))
    if shape == "CIRCLE":
        require_keys(value,("shape","center","radius_m"),"circle")
        return Circle(_point2(value["center"]),value["radius_m"])
    if shape == "POLYGON":
        require_keys(value,("shape","vertices"),"polygon")
        return Polygon(tuple(_point2(p) for p in _list(value["vertices"],"vertices")))
    raise ValueError("Unsupported footprint shape")


def _region(value):
    value = require_keys(value,("region_id","mission_id","frame_id","kind","footprint",
                               "z_min_m","z_max_m","vehicle_id"),"fence")
    return FenceRegion(**{**value,"footprint":_footprint(value["footprint"])})


def import_geometry(data, localization, registry):
    value = require_keys(parse_json(data),
                         ("schema_version","localization_sha256","envelopes","fences"),
                         "geometry configuration")
    if type(value["schema_version"]) is not int or value["schema_version"] != SCHEMA_VERSION:
        raise ValueError("Unsupported geometry schema version")
    config = GeometryConfiguration(
        EnvelopeCatalog(tuple(_envelope(e) for e in _list(value["envelopes"],"envelopes"))),
        FenceCatalog(tuple(_region(r) for r in _list(value["fences"],"fences"))),
        value["localization_sha256"],
    )
    config.validate_references(localization,registry)
    return config


def geometry_digest(config, localization, registry):
    """Fingerprint exported declaration bytes, preserving list order.

    Not an authenticated snapshot, persistence revision, or reference-content proof.
    """
    return sha256(export_geometry(config,localization,registry).encode("utf-8")).hexdigest()
