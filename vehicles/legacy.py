"""Read-only legacy migration: no settings are written or activated."""
from .profiles import VehicleProfile, VehicleRegistry

_REQUIRED = {"name", "sys_id", "comp_id", "ip", "remote_port", "local_port"}


def migrate_legacy(config, transforms, *, environment):
    if not isinstance(config, dict) or not isinstance(transforms, dict):
        raise ValueError("Expected configuration objects")
    if not isinstance(config.get("vehicles"), list):
        raise ValueError("Expected vehicles list")
    entries = transforms.get("transforms")
    if not isinstance(entries, dict):
        raise ValueError("Expected transforms object")
    profiles = []
    for entry in config["vehicles"]:
        if not isinstance(entry, dict) or not _REQUIRED <= entry.keys():
            raise ValueError("Incomplete legacy vehicle")
        name = entry["name"]
        # Preserve the legacy key as the initial stable identifier.
        # A reference is NOT evidence of valid calibration.
        if not isinstance(name, str):
            raise ValueError("Invalid legacy name")
        profiles.append(VehicleProfile(
            vehicle_id=name, name=name, sys_id=entry["sys_id"],
            comp_id=entry["comp_id"], ip=entry["ip"],
            remote_port=entry["remote_port"], local_port=entry["local_port"],
            enabled=entry.get("enabled", True), environment=environment,
            calibration_ref=name if name in entries else None,
        ))
    return VehicleRegistry(profiles, source_system_id=config.get("source_system_id"))
