"""Read-only mission role metadata. Does not authorize or execute flight."""
from dataclasses import dataclass
from hashlib import sha256

from vehicles.configuration import VehicleConfiguration, export_json
from vehicles.profiles import VehicleProfile


def ordered_role_labels(names):
    """Describe the existing ordered pair without inferring roles from names."""
    if isinstance(names, str):
        raise ValueError("Expected two distinct vehicle names")
    pair = tuple(names)
    if (len(pair) != 2 or any(not isinstance(n, str) or not n.strip() for n in pair)
            or pair[0] == pair[1]):
        raise ValueError("Expected two distinct vehicle names")
    return (("leader", pair[0]), ("follower", pair[1]))


@dataclass(frozen=True)
class MissionRoleSnapshot:
    """Immutable metadata for an offline proposed mission, not an active binding."""
    configuration_revision: int
    configuration_digest: str
    environment: str
    leader: VehicleProfile
    follower: VehicleProfile

    @classmethod
    def from_configuration(cls, config, *, revision):
        if type(revision) is not int or revision < 1:
            raise ValueError("Expected saved configuration revision")
        if not isinstance(config, VehicleConfiguration) or config.binding is None:
            raise ValueError("Explicit formation binding required")
        leader, follower = config.binding.resolve(config.registry)
        digest = sha256(export_json(config).encode("utf-8")).hexdigest()
        return cls(revision, digest, config.binding.environment, leader, follower)

    @property
    def names(self):
        return (self.leader.name, self.follower.name)

    @property
    def vehicle_ids(self):
        return (self.leader.vehicle_id, self.follower.vehicle_id)

    @property
    def role_labels(self):
        return ordered_role_labels(self.names)

    def matches_configuration(self, config, *, revision):
        """Compare proposed configuration content and revision, not physical identity."""
        other = type(self).from_configuration(config, revision=revision)
        return self == other
