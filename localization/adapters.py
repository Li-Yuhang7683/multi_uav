"""Read-only localization observation adapters for offline records.

No network, estimator activation, target conversion or flight authorization.
The caller supplies coherent recorded state and reference declarations.
"""
from dataclasses import dataclass

from state.vehicle_state import VehicleState, WorldKinematicState
from vehicles.profiles import VehicleProfile, VehicleRegistry
from .models import LocalizationObservation, MissionFrame, identifier
from .configuration import LocalizationCatalog
from .geodesy import GeodeticPoint, GeographicOrigin, LocalTangentPlane, to_ecef


def _selection(catalog, registry, vehicle_id, frame_id):
    if not isinstance(catalog, LocalizationCatalog) or not isinstance(registry, VehicleRegistry):
        raise ValueError("Expected localization catalog and vehicle registry")
    frame, assignment = catalog.resolve(registry, vehicle_id=vehicle_id, frame_id=frame_id)
    return registry.get(vehicle_id), frame, assignment


def indoor_observation(catalog, registry, *, vehicle_id, frame_id, state):
    """Inspect a coherent recorded legacy world state, never activate calibration."""
    profile, frame, assignment = _selection(catalog, registry, vehicle_id, frame_id)
    if frame.environment not in ("indoor_mocap", "sitl"):
        raise ValueError("Indoor or SITL world-state declaration required")
    if not isinstance(state, VehicleState):
        raise ValueError("Expected recorded VehicleState")
    if (state.name, state.sys_id, state.comp_id) != (profile.name, profile.sys_id, profile.comp_id):
        raise ValueError("Recorded identity metadata mismatch")
    if assignment.calibration_ref is None:
        raise ValueError("Missing calibration reference")
    # Legacy world state uses the legacy profile calibration reference; a
    # differently named site's declaration must not relabel this state.
    if (frame.environment != profile.environment
            or assignment.calibration_ref != profile.calibration_ref):
        raise ValueError("Legacy calibration reference mismatch")
    world = state.world
    if not isinstance(world, WorldKinematicState) or world.frame != frame.axes:
        raise ValueError("Recorded world axes mismatch")
    if world.transform_valid is not True:
        raise ValueError("Recorded world transform not active")
    if world.position is None:
        raise ValueError("Recorded world position missing")
    # Neither a transform flag nor matching IDs confirms origin provenance.
    # Estimator flags can indicate a problem but cannot establish readiness.
    quality = "UNVERIFIED" if state.estimator.position_valid() else "DEGRADED"
    return LocalizationObservation(
        vehicle_id, frame_id, "PX4_EKF_LOCAL", world.timestamp.receive_time_ns,
        world.position, world.velocity, state.reset.odometry_reset_counter, quality)


@dataclass(frozen=True)
class RecordedGlobalPosition:
    """Offline record of explicitly geodetic position, not a MAVLink decoder."""
    vehicle_id: str
    source: str
    point: GeodeticPoint
    received_ns: int
    reset_counter: int | None = None

    def __post_init__(self):
        identifier(self.vehicle_id, "vehicle_id")
        if self.source not in ("PX4_EKF_GLOBAL", "SYNTHETIC"):
            raise ValueError("Expected fused or synthetic position source")
        if not isinstance(self.point, GeodeticPoint):
            raise ValueError("Expected recorded geodetic point")
        if type(self.received_ns) is not int or self.received_ns < 0:
            raise ValueError("Invalid receive time")
        if self.reset_counter is not None and (
            type(self.reset_counter) is not int or self.reset_counter < 0
        ):
            raise ValueError("Invalid reset counter")


def outdoor_observation(catalog, registry, *, vehicle_id, frame_id, origin, record):
    """Inspect geodetic record in declared mission ENU; no local-NED mapping."""
    profile, frame, _ = _selection(catalog, registry, vehicle_id, frame_id)
    if frame.environment != "outdoor_rtk":
        raise ValueError("Outdoor mission frame required")
    if not isinstance(record, RecordedGlobalPosition) or record.vehicle_id != profile.vehicle_id:
        raise ValueError("Recorded vehicle ID mismatch")
    if not isinstance(origin, GeographicOrigin):
        raise ValueError("Explicit mission origin required")
    origin.check_mission_frame(frame)
    plane = LocalTangentPlane(origin)
    position = plane.ecef_to_enu(to_ecef(record.point))
    # No velocity, heading, estimator validity or RTK quality is inferred.
    return LocalizationObservation(vehicle_id, frame_id, record.source,
                                   record.received_ns, position, None,
                                   record.reset_counter, "UNVERIFIED")
