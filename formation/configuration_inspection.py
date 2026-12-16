"""Read-only configuration inspection; not a flight preflight or authorization."""
from dataclasses import asdict, replace
from hashlib import sha256
from pathlib import Path
import argparse
import math

from vehicles.configuration import (
    encode_json, export_json, migrate_configuration, parse_json,
)
from vehicles.profiles import FormationBinding
from vehicles.store import ConfigurationStore
from formation.mission_roles import MissionRoleSnapshot


def read_json(path):
    return parse_json(Path(path).read_bytes())


def _finite_number(value):
    return (type(value) in (int, float)
            and (type(value) is int or math.isfinite(value)))


def calibration_metadata(profile, transforms):
    """Inspect declaration shape only, never validate a physical calibration."""
    entries = transforms.get("transforms") if isinstance(transforms, dict) else None
    entry = entries.get(profile.calibration_ref) if isinstance(entries, dict) else None
    if not isinstance(entry, dict):
        return "REFERENCE_MISSING"
    if entry.get("calibrated") is not True:
        return "NOT_DECLARED_CALIBRATED"
    translation = entry.get("translation_m")
    if not (_finite_number(entry.get("local_x_yaw_deg"))
            and isinstance(translation, list) and len(translation) == 3
            and all(_finite_number(v) for v in translation)):
        return "MALFORMED_DECLARATION"
    if transforms.get("world_frame") not in ("WORLD_FLU", "ENU"):
        return "UNSUPPORTED_DECLARED_FRAME"
    return "DECLARATION_PRESENT_UNVERIFIED"


def inspect_configuration(config, transforms, *, revision=None):
    """Return a static role report. No sender, fleet or runtime dependency."""
    if config.binding is None:
        raise ValueError("Explicit formation binding required")
    pair = config.binding.resolve(config.registry)
    digest = sha256(export_json(config).encode("utf-8")).hexdigest()
    if revision is not None:
        snapshot = MissionRoleSnapshot.from_configuration(config, revision=revision)
        digest = snapshot.configuration_digest
    roles = {}
    for role, profile in zip(("leader", "follower"), pair):
        roles[role] = {
            "profile": asdict(profile),
            "calibration_metadata": calibration_metadata(profile, transforms),
            "physical_identity": "UNVERIFIED",
        }
    return {
        "inspection": "CONFIGURATION_ONLY",
        "configuration_revision": revision,
        "configuration_digest": digest,
        "environment": config.binding.environment,
        "roles": roles,
        "declared_world_frame": transforms.get("world_frame") if isinstance(transforms, dict) else None,
        "runtime_binding": "NOT_ESTABLISHED",
        "flight_authorized": False,
        "legacy_live_entrypoint": "UNCHANGED_FIXED_PAIR",
    }


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Inspect proposed roles without opening network or changing configuration")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--legacy-vehicles", type=Path)
    source.add_argument("--journal", type=Path)
    parser.add_argument("--transforms", required=True, type=Path)
    parser.add_argument("--environment", choices=("indoor_mocap", "sitl"))
    parser.add_argument("--leader")
    parser.add_argument("--follower")
    args = parser.parse_args(argv)

    transforms = read_json(args.transforms)
    if args.legacy_vehicles is not None:
        if not all((args.environment, args.leader, args.follower)):
            parser.error("Legacy inspection requires environment, leader and follower")
        config = migrate_configuration(
            read_json(args.legacy_vehicles), transforms, environment=args.environment)
        config = replace(config, binding=FormationBinding(
            args.leader, args.follower, args.environment))
        report = inspect_configuration(config, transforms)
    else:
        if any((args.environment, args.leader, args.follower)):
            parser.error("Journal inspection uses the stored binding; overrides are forbidden")
        current = ConfigurationStore(args.journal).current()
        if current is None:
            raise ValueError("Configuration journal is empty or missing")
        report = inspect_configuration(current.config, transforms, revision=current.revision)
    print(encode_json(report), end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
