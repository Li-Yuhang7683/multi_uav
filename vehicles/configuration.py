"""Versioned, strictly validated configuration interchange. No runtime authority."""
from dataclasses import asdict, dataclass, fields
from ipaddress import IPv4Address
import json
import math

from .profiles import FormationBinding, VehicleProfile, VehicleRegistry
from .legacy import migrate_legacy

SCHEMA_VERSION = 1


def require_keys(value, keys, label):
    if not isinstance(value, dict) or set(value) != set(keys):
        raise ValueError(f"Invalid fields: {label}")
    return value


def require_version(value):
    if type(value) is not int or value != SCHEMA_VERSION:
        raise ValueError("Unsupported schema version")


def _unique_object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"Duplicate JSON key: {key}")
        result[key] = value
    return result


def _reject_constant(value):
    raise ValueError(f"Invalid JSON constant: {value}")


def parse_json(data):
    return json.loads(data, object_pairs_hook=_unique_object,
                      parse_constant=_reject_constant)


def encode_json(value):
    return json.dumps(value, ensure_ascii=False, allow_nan=False,
                      sort_keys=True, indent=2) + "\n"


@dataclass(frozen=True)
class VehicleConfiguration:
    ground_ip: str
    source_component_id: int
    heartbeat_rate_hz: float
    registry: VehicleRegistry
    binding: FormationBinding | None = None

    def __post_init__(self):
        if not isinstance(self.ground_ip, str):
            raise ValueError("ground_ip must be a string")
        IPv4Address(self.ground_ip)
        if type(self.source_component_id) is not int or not 1 <= self.source_component_id <= 255:
            raise ValueError("Invalid source_component_id")
        if (type(self.heartbeat_rate_hz) not in (int, float)
                or not 0 < self.heartbeat_rate_hz <= 1_000_000_000
                or not math.isfinite(self.heartbeat_rate_hz)):
            raise ValueError("Invalid heartbeat_rate_hz")
        if not isinstance(self.registry, VehicleRegistry):
            raise ValueError("Expected VehicleRegistry")
        if self.binding is not None:
            if not isinstance(self.binding, FormationBinding):
                raise ValueError("Expected FormationBinding")
            self.binding.resolve(self.registry)


def to_dict(config):
    if not isinstance(config, VehicleConfiguration):
        raise ValueError("Expected VehicleConfiguration")
    data = {
        "schema_version": SCHEMA_VERSION,
        "ground": {
            "ip": config.ground_ip,
            "source_system_id": config.registry.source_system_id,
            "source_component_id": config.source_component_id,
            "heartbeat_rate_hz": config.heartbeat_rate_hz,
        },
        "vehicles": [asdict(p) for p in config.registry.profiles.values()],
        "binding": asdict(config.binding) if config.binding is not None else None,
    }
    # Validate the serialized snapshot even if caller internals were modified.
    from_dict(data)
    return data


def from_dict(data):
    require_keys(data, ("schema_version", "ground", "vehicles", "binding"), "configuration")
    require_version(data["schema_version"])
    ground = require_keys(data["ground"], ("ip", "source_system_id",
                          "source_component_id", "heartbeat_rate_hz"), "ground")
    if not isinstance(data["vehicles"], list):
        raise ValueError("Expected vehicles list")
    keys = [f.name for f in fields(VehicleProfile)]
    profiles = [VehicleProfile(**require_keys(p, keys, "profile")) for p in data["vehicles"]]
    registry = VehicleRegistry(profiles, source_system_id=ground["source_system_id"])
    binding = data["binding"]
    if binding is not None:
        binding = FormationBinding(**require_keys(
            binding, [f.name for f in fields(FormationBinding)], "binding"))
    return VehicleConfiguration(ground["ip"], ground["source_component_id"],
                                ground["heartbeat_rate_hz"], registry, binding)


def export_json(config):
    return encode_json(to_dict(config))


def import_json(data):
    return from_dict(parse_json(data))


def migrate_configuration(legacy, transforms, *, environment):
    """Preserve existing ground settings and profile references, not calibration authority."""
    registry = migrate_legacy(legacy, transforms, environment=environment)
    if not {"ground_ip", "source_component_id"} <= legacy.keys():
        raise ValueError("Missing legacy ground settings")
    return VehicleConfiguration(
        legacy["ground_ip"], legacy["source_component_id"],
        legacy.get("heartbeat_rate_hz", 1), registry,
    )
