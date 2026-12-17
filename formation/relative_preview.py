"""Pure coordinate math and static rehearsal illustrations.

No telemetry, sender, aircraft control, route execution or safety authorization.
"""
from dataclasses import dataclass
import math

from localization.models import finite_number, identifier
from state.vehicle_state import Vector3
from state.yaw_state import wrap_angle
from .relative_task import RelativeTask, RelativeWaypointTask, HorizontalOffset
from .relative_sequence import Stage


def _vector(value):
    if not isinstance(value,Vector3) or not all(finite_number(v) for v in value.as_tuple()):
        raise ValueError("Invalid Cartesian vector")
    return value


@dataclass(frozen=True)
class IllustrativePose:
    """Synthetic pose in a common right-handed Z-up frame.

    Heading is measured from world +X toward +Y, in radians.
    This is not a validated measurement.
    """
    vehicle_id: str
    frame_id: str
    position_m: Vector3
    yaw_rad: float

    def __post_init__(self):
        identifier(self.vehicle_id,"vehicle_id")
        identifier(self.frame_id,"frame_id")
        _vector(self.position_m)
        if not finite_number(self.yaw_rad) or not -math.pi <= self.yaw_rad <= math.pi:
            raise ValueError("Expected normalized heading")

    def to_world(self, offset):
        offset = _vector(offset)
        c,s = math.cos(self.yaw_rad),math.sin(self.yaw_rad)
        p = self.position_m
        return _vector(Vector3(p.x+c*offset.x-s*offset.y,
                               p.y+s*offset.x+c*offset.y,
                               p.z+offset.z))

    def to_relative(self, position):
        position = _vector(position)
        p = self.position_m
        x,y,z = position.x-p.x,position.y-p.y,position.z-p.z
        c,s = math.cos(self.yaw_rad),math.sin(self.yaw_rad)
        return _vector(Vector3(c*x+s*y,-s*x+c*y,z))


@dataclass(frozen=True)
class StageIllustration:
    stage: Stage
    relative_position_m: Vector3
    world_position_m: Vector3
    world_yaw_rad: float


def illustrate(task, leader, follower, localization, registry):
    """Illustrate nominal stage endpoints only, using frozen synthetic poses.

    Assumes exact arrival at each preceding endpoint. Does not assess
    feasibility, clearance, state validity, time, or continuous paths.
    """
    if not isinstance(task,RelativeTask):
        raise ValueError("Expected relative task")
    task.validate_references(localization,registry)
    for pose,vehicle_id in ((leader,task.leader_vehicle_id),(follower,task.follower_vehicle_id)):
        if (not isinstance(pose,IllustrativePose) or pose.vehicle_id != vehicle_id
                or pose.frame_id != task.frame_id):
            raise ValueError("Illustration identity/frame mismatch")
    initial = leader.to_relative(follower.position_m)
    if initial.z > task.upper_height_m:
        raise ValueError("Declared ascent endpoint below initial height")
    first,final = task.first_horizontal,task.final_horizontal
    yaw = wrap_angle(leader.yaw_rad+math.radians(task.relative_yaw_deg))
    points = (
        (Stage.ALIGN_YAW,initial),
        (Stage.ASCEND,Vector3(initial.x,initial.y,task.upper_height_m)),
        (Stage.TRANSIT,Vector3(first.forward_m,first.left_m,task.upper_height_m)),
        (Stage.DESCEND,Vector3(first.forward_m,first.left_m,task.lower_height_m)),
        (Stage.FINAL_TRANSIT,Vector3(final.forward_m,final.left_m,task.lower_height_m)),
    )
    return tuple(StageIllustration(stage,p,
        follower.position_m if stage is Stage.ALIGN_YAW else leader.to_world(p),yaw)
        for stage,p in points)


@dataclass(frozen=True)
class WaypointIllustration:
    index: int
    relative_position_m: Vector3
    world_position_m: Vector3
    world_yaw_rad: float


def illustrate_waypoints(task, leader, follower, localization, registry):
    """Static endpoints against one frozen leader pose; no path or clearance review."""
    if not isinstance(task, RelativeWaypointTask):
        raise ValueError("Expected relative waypoint task")
    task.validate_references(localization, registry)
    for pose, vehicle_id in ((leader, task.leader_vehicle_id),
                             (follower, task.follower_vehicle_id)):
        if (not isinstance(pose, IllustrativePose) or pose.vehicle_id != vehicle_id
                or pose.frame_id != task.frame_id):
            raise ValueError("Illustration identity/frame mismatch")
    result = []
    for index, point in enumerate(task.waypoints, start=1):
        relative = Vector3(point.forward_m, point.left_m, point.up_m)
        result.append(WaypointIllustration(
            index, relative, leader.to_world(relative),
            wrap_angle(leader.yaw_rad + math.radians(point.relative_yaw_deg))))
    return tuple(result)


@dataclass(frozen=True)
class ReferenceIllustration:
    mode: str
    world_position_m: Vector3
    relative_position_m: Vector3
    world_yaw_rad: float


def illustrate_reference(leader, entry, *, mode, relative_yaw_deg,
                         horizontal=None, relative_height_m=None,
                         held_world_height_m=None):
    """Display arithmetic for one supplied leader pose and one fixed entry pose.

    No measurement acquisition, timing, motion, arrival or execution authority.
    Caller explicitly supplies the hypothetical held world height; this function
    never captures it, advances stages or decides what to hold at arrival.
    """
    if (not isinstance(leader, IllustrativePose)
            or not isinstance(entry, IllustrativePose)
            or leader.vehicle_id == entry.vehicle_id
            or leader.frame_id != entry.frame_id):
        raise ValueError("Illustration identity/frame mismatch")
    if not finite_number(relative_yaw_deg) or not -180 <= relative_yaw_deg <= 180:
        raise ValueError("Invalid relative yaw")
    required = {
        "ALIGN_YAW": (False, False, False),
        "ASCEND": (False, True, False),
        "TRANSIT": (True, False, True),
        "RELATIVE_XYZ": (True, True, False),
    }
    provided = (horizontal is not None, relative_height_m is not None,
                held_world_height_m is not None)
    if not isinstance(mode, str) or mode not in required or provided != required[mode]:
        raise ValueError("Invalid reference mode or inputs")
    if horizontal is not None and not isinstance(horizontal, HorizontalOffset):
        raise ValueError("Expected horizontal offset")
    for value in (relative_height_m, held_world_height_m):
        if value is not None and not finite_number(value):
            raise ValueError("Invalid reference height")
    if mode == "ALIGN_YAW":
        position = entry.position_m
    elif mode == "ASCEND":
        if relative_height_m <= 0:
            raise ValueError("Expected positive ascent height offset")
        position = Vector3(entry.position_m.x, entry.position_m.y,
                           leader.position_m.z + relative_height_m)
    elif mode == "TRANSIT":
        xy = leader.to_world(Vector3(horizontal.forward_m, horizontal.left_m, 0))
        position = Vector3(xy.x, xy.y, held_world_height_m)
    else:
        position = leader.to_world(Vector3(horizontal.forward_m, horizontal.left_m,
                                           relative_height_m))
    position = _vector(position)
    return ReferenceIllustration(
        mode, position, leader.to_relative(position),
        wrap_angle(leader.yaw_rad + math.radians(relative_yaw_deg)))
