"""Pure configuration model; no connection, flight authority or runtime activation."""
from dataclasses import dataclass
from ipaddress import IPv4Address
from types import MappingProxyType
import re

_ENVIRONMENTS = {"indoor_mocap", "outdoor_rtk", "sitl"}
_ID = re.compile(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,63}")


def _identifier(value, label):
    if not isinstance(value, str) or not _ID.fullmatch(value):
        raise ValueError(f"Invalid {label}")
    return value


def _integer(value, low, high, label):
    if type(value) is not int or not low <= value <= high:
        raise ValueError(f"Invalid {label}")
    return value


@dataclass(frozen=True)
class VehicleProfile:
    vehicle_id: str
    name: str
    sys_id: int
    comp_id: int
    ip: str
    remote_port: int
    local_port: int
    enabled: bool
    environment: str
    calibration_ref: str | None = None

    def __post_init__(self):
        _identifier(self.vehicle_id, "vehicle_id")
        _identifier(self.name, "name")
        _integer(self.sys_id, 1, 255, "sys_id")
        _integer(self.comp_id, 1, 255, "comp_id")
        _integer(self.remote_port, 1, 65535, "remote_port")
        _integer(self.local_port, 1, 65535, "local_port")
        if not isinstance(self.ip, str):
            raise ValueError("IP must be a string")
        IPv4Address(self.ip)
        if type(self.enabled) is not bool:
            raise ValueError("enabled must be boolean")
        if not isinstance(self.environment, str) or self.environment not in _ENVIRONMENTS:
            raise ValueError("Unsupported environment")
        if self.calibration_ref is not None:
            _identifier(self.calibration_ref, "calibration_ref")


class VehicleRegistry:
    """Immutable registry snapshot. Disabled entries retain reserved identities."""
    def __init__(self, profiles, *, source_system_id):
        self._source_system_id = _integer(source_system_id, 1, 255, "source_system_id")
        entries = {}
        names, systems, ports, endpoints = set(), set(), set(), set()
        for p in profiles:
            if not isinstance(p, VehicleProfile):
                raise ValueError("Expected VehicleProfile")
            endpoint = (p.ip, p.remote_port)
            if (p.vehicle_id in entries or p.name in names
                    or p.sys_id in systems or p.local_port in ports
                    or endpoint in endpoints or p.sys_id == self._source_system_id):
                raise ValueError(f"Conflicting profile: {p.vehicle_id}")
            entries[p.vehicle_id] = p
            names.add(p.name)
            systems.add(p.sys_id)
            ports.add(p.local_port)
            endpoints.add(endpoint)
        if not entries:
            raise ValueError("Empty vehicle registry")
        self._profiles = MappingProxyType(entries)

    @property
    def source_system_id(self):
        return self._source_system_id

    @property
    def profiles(self):
        return self._profiles

    def get(self, vehicle_id):
        _identifier(vehicle_id, "vehicle_id")
        try:
            return self._profiles[vehicle_id]
        except KeyError as exc:
            raise ValueError(f"Unknown vehicle: {vehicle_id}") from exc


@dataclass(frozen=True)
class FormationBinding:
    """Proposed pair only: validation is not flight authorization."""
    leader_vehicle_id: str
    follower_vehicle_id: str
    environment: str

    def __post_init__(self):
        _identifier(self.leader_vehicle_id, "leader_vehicle_id")
        _identifier(self.follower_vehicle_id, "follower_vehicle_id")
        if self.leader_vehicle_id == self.follower_vehicle_id:
            raise ValueError("Leader and follower must differ")
        if not isinstance(self.environment, str) or self.environment not in _ENVIRONMENTS:
            raise ValueError("Unsupported environment")

    def resolve(self, registry):
        pair = (registry.get(self.leader_vehicle_id),
                registry.get(self.follower_vehicle_id))
        for p in pair:
            if not p.enabled:
                raise ValueError(f"Disabled vehicle: {p.vehicle_id}")
            if p.environment != self.environment:
                raise ValueError(f"Environment mismatch: {p.vehicle_id}")
        return pair

    def swapped(self, registry):
        candidate = FormationBinding(
            self.follower_vehicle_id, self.leader_vehicle_id, self.environment)
        candidate.resolve(registry)
        return candidate

    def replaced(self, registry, *, leader_vehicle_id=None, follower_vehicle_id=None):
        candidate = FormationBinding(
            self.leader_vehicle_id if leader_vehicle_id is None else leader_vehicle_id,
            self.follower_vehicle_id if follower_vehicle_id is None else follower_vehicle_id,
            self.environment,
        )
        candidate.resolve(registry)
        return candidate
