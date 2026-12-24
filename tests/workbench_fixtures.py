"""Legacy input files and synthetic sensor poses used only in regression tests."""
from copy import deepcopy
import math
from unittest.mock import patch

from formation.relative_preview import IllustrativePose
from state.vehicle_state import Vector3
from tests.synthetic_profile import scenario_from_profile, vision_for_pair


def legacy_profile(current, version=4):
    if version == 10:
        old = dict(deepcopy(current), version=10)
        if "flight_xyz" in old:
            old["flight_xyz"]["tag_id"] = 0
        return old
    current = scenario_from_profile(current)
    if version in (8, 9):
        for key in ("hover", "limits", "simulation", "startup"):
            del current[key]
        current["version"] = version
        if version == 8:
            current["vision"] = dict(enabled=True, parameters=dict(sign=-1), position=dict(enabled=False))
        else:
            del current["vision"]
        for aircraft in current["aircraft"].values():
            if version == 9:
                del aircraft["camera"]["rpy_deg"], aircraft["camera"]["sensor_sign"]
            aircraft["camera"].update(device_id="", board_ip="", calibrated_on="", confirmed_for=None)
            aircraft["tag"].update(size_mm=None, rpy_deg=[0, 0, 0], calibrated_on="", confirmed_for=None)
        return current
    if version == 7:
        return current
    old = deepcopy(current)
    old["version"] = version
    if version == 4:
        old["vision"] = vision_for_pair(current)
    for a in old["aircraft"].values():
        if version in (5, 6):
            a["airframe"] = dict(model="旧机型", rotors=6, wheelbase_mm=350,
                                 dimensions_mm=[420, 400, None], reference_point="机身中心",
                                 localization="outdoor_rtk")
        if version == 6:
            continue
        a.pop("frame_check")
        a.update(calibrated=True, translation_m=[0, 0, 0], local_x_yaw_deg=0,
                 hover_local=[0, 0 if a["role"] == "leader" else 1.2, -1, 0])
        if version == 4:
            del a["camera"], a["tag"]
        else:
            a["camera"].update(arm_reference_mm=[20, -5, 15], arm_notes="旧记录")
    return old


def start_at(follower=(2, 0, 1.5, 90), leader=(0, 0, 1, 0)):
    """Supply measured WORLD_FLU poses without any task/profile override."""
    def pair(mother, child):
        return tuple(IllustrativePose(name, "WORLD_FLU", Vector3(x, y, z), math.radians(yaw))
                     for name, (x, y, z, yaw) in ((mother, leader), (child, follower)))
    return patch("tests.synthetic_navigation.example_pair", pair)
