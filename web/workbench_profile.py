"""Validate saved flight plans and import earlier workbench formats without writing them."""
from copy import deepcopy
from dataclasses import asdict
from ipaddress import IPv4Address
import json
import math
import re
from pathlib import Path
from tempfile import NamedTemporaryFile

from formation.relative_task import (
    HOLD, VISUAL_DOCKING_PLAN, HorizontalOffset, MixedReviewPlan, RoutePoint, mixed_route,
)
from vehicles.profiles import FormationBinding, VehicleProfile, VehicleRegistry
from web.flight_frames import TRANSFORM_KEYS, frame_check
from controller.capture_unload import UnloadSettings
from web.flight_tuning import (
    FlightHover, FlightTuning, arrival_rule, direction_deg, flight_hover, flight_tuning, flight_xyz, xyz_defaults,
)

ROOT = Path(__file__).resolve().parents[1]
PROFILE_PATH = ROOT / "web" / ".local" / "workbench.json"
DEFAULT_PAIR = ("body_5", "body_4")
NETWORK_KEYS = {"ip", "remote_port", "local_port", "sys_id", "comp_id", "enabled"}
LEGACY_AIRCRAFT_KEYS = NETWORK_KEYS | {*TRANSFORM_KEYS, "hover_local"}
AIRCRAFT_KEYS = NETWORK_KEYS | {"role", "label", "frame_check"}
VERSION = 11


def number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Expected finite number")
    return float(value)


def default_plan():
    return MixedReviewPlan("body_5", "body_4", "WORLD_FLU", 90, 1.3,
                           HorizontalOffset(2, 0), .5, ())


def initial_route(plan):
    labels = (("悬停对齐", "调整高度", "平移", "斜降对接")
              if plan == VISUAL_DOCKING_PLAN else ("航向对齐", "调整高度", "平移", "下降"))
    return [dict(name=labels[i] if i < len(labels) else f"航点 {i+1}", **asdict(p))
            for i, p in enumerate(mixed_route(plan))]


def default_profile(*, visual_docking=False):
    ground = json.loads((ROOT / "config/vehicles.json").read_text(encoding="utf-8"))
    network = {v["name"]: v for v in ground.pop("vehicles")}
    transforms = json.loads((ROOT / "config/transforms.json").read_text(encoding="utf-8"))
    aircraft = {}
    leader, follower = DEFAULT_PAIR
    for name in DEFAULT_PAIR:
        aircraft[name] = {
            "role": "leader" if name == leader else "follower", "label": "",
            **{k: network[name][k] for k in NETWORK_KEYS},
            "frame_check": frame_check(transforms["transforms"][name]),
        }
    profile = dict(version=VERSION, ground=ground, aircraft=aircraft, leader=leader, follower=follower)
    profile["points"] = initial_route(VISUAL_DOCKING_PLAN if visual_docking else default_plan())
    return validate_profile(profile)


def _keys(record, keys, label):
    if not isinstance(record, dict) or set(record) != set(keys):
        raise ValueError(f"{label}字段不完整或包含未知字段")


def validate_points(points, *, allow_hold=True):
    if not isinstance(points, list) or not points:
        raise ValueError("至少保留一个相对航点")
    points = deepcopy(points)
    for i, point in enumerate(points, 1):
        fields = ("name", "x", "y", "z", "yaw")
        if isinstance(point, dict) and "arrival" in point:
            arrival_rule(point["arrival"])
            fields += ("arrival",)
        _keys(point, fields, f"航点 {i}")
        if not isinstance(point["name"], str) or not 1 <= len(point["name"].strip()) <= 20:
            raise ValueError(f"请填写航点 {i} 的名称，最多 20 个字符")
        try:
            if point["yaw"] != HOLD:
                point["yaw"] = direction_deg(point["yaw"])
            RoutePoint.from_record(point)
            if not allow_hold and any(point[k] == HOLD for k in ("x", "y", "z", "yaw")):
                raise ValueError("Legacy points require numeric components")
        except (ValueError, OverflowError) as exc:
            raise ValueError(f"请检查航点 {i} 的 XYZ 和 Yaw，指定值须为有限数") from exc
    return points


def _upgrade_legacy(data):
    """Discard retired fields without using them as live control settings."""
    version = data["version"]
    if version <= 9:
        data.pop("vision", None)
    if version == 10 and isinstance(data.get("flight_xyz"), dict):
        # The WebUI uses a fixed marker. Do not carry a v10 selection forward.
        data["flight_xyz"].pop("tag_id", None)
    common = ("version", "ground", "aircraft", "leader", "startup", "limits", "points")
    if version <= 4:
        fields = common if version <= 2 else (*common, "hover", "simulation")
        _keys(data, (*fields, "follower") if version == 4 else fields, "旧版方案")
        if version <= 3:
            _keys(data["aircraft"], DEFAULT_PAIR, "旧版飞机")
            if data["leader"] not in DEFAULT_PAIR:
                raise ValueError("旧方案母机编号无效")
            data["follower"] = next(n for n in DEFAULT_PAIR if n != data["leader"])
            for name, a in data["aircraft"].items():
                _keys(a, LEGACY_AIRCRAFT_KEYS, name)
                a.update(label="", role="leader" if name == data["leader"] else "follower")

        fleet = data["aircraft"]
        if (not isinstance(fleet, dict)
                or any(not isinstance(data[r], str) or data[r] not in fleet for r in ("leader", "follower"))):
            raise ValueError("旧方案飞机配置无效")
        for name, a in fleet.items():
            _keys(a, LEGACY_AIRCRAFT_KEYS | {"role", "label"}, name)
        if version <= 2:
            validate_points(data["points"], allow_hold=version == 2)
    elif version <= 7:
        optional = {"flight_hover", "flight_tuning", "flight_xyz", "flight_unload"}
        _keys(data, (*common, "hover", "simulation", "follower", *(optional & data.keys())), "旧版方案")

    if version <= 7:
        for key in ("startup", "simulation", "limits", "hover"):
            data.pop(key, None)
    _upgrade_aircraft(data, version)
    data["version"] = VERSION
    return data


def _upgrade(data):
    if (not isinstance(data, dict) or type(data.get("version")) is not int
            or not 1 <= data["version"] <= VERSION):
        raise ValueError("不支持此方案版本")
    if data["version"] < VERSION:
        data = _upgrade_legacy(data)
    common = ("version", "ground", "aircraft", "leader", "follower", "points")
    hover, tuning, unload = FlightHover(), FlightTuning(), UnloadSettings()
    if "flight_hover" in data:
        hover = flight_hover(data["flight_hover"])
        common += ("flight_hover",)
    if "flight_tuning" in data:
        tuning = flight_tuning(data["flight_tuning"])
        common += ("flight_tuning",)
    if "flight_xyz" in data:
        common += ("flight_xyz",)
    if "flight_unload" in data:
        unload = UnloadSettings.parse(data["flight_unload"])
        common += ("flight_unload",)
    tuning.validate_plan(hover, unload)
    _keys(data, common, "实机方案")
    return data


def _upgrade_aircraft(data, version):
    """Normalize a private legacy copy without granting new calibration."""
    if not isinstance(data.get("aircraft"), dict):
        raise ValueError("旧版飞机配置无效")
    for name, aircraft in data["aircraft"].items():
        if not isinstance(aircraft, dict):
            raise ValueError("旧版飞机配置无效")
        if version >= 5:
            aircraft.pop("camera", None)
            aircraft.pop("tag", None)
        if version <= 6:
            aircraft.pop("airframe", None)
        if version <= 5:
            _keys(aircraft, LEGACY_AIRCRAFT_KEYS | {"role", "label"}, name)
            aircraft["frame_check"] = frame_check(aircraft)
            for key in (*TRANSFORM_KEYS, "hover_local"):
                del aircraft[key]


def validate_profile(data):
    data = _upgrade(deepcopy(data))
    ground = data["ground"]
    _keys(ground, ("ground_ip", "source_system_id", "source_component_id",
                   "heartbeat_rate_hz"), "电脑")
    if not isinstance(ground["ground_ip"], str):
        raise ValueError("请填写电脑 IPv4 地址")
    IPv4Address(ground["ground_ip"])
    if (type(ground["source_component_id"]) is not int
            or not 1 <= ground["source_component_id"] <= 255
            or number(ground["heartbeat_rate_hz"]) <= 0):
        raise ValueError("请检查电脑组件 ID 和心跳频率")
    aircraft = data["aircraft"]
    if not isinstance(aircraft, dict) or len(aircraft) < 2:
        raise ValueError("双机方案至少需要两架飞机")
    try:
        pair = FormationBinding(data["leader"], data["follower"], "indoor_mocap")
    except ValueError as exc:
        raise ValueError("母机与子机必须选择两架不同的飞机") from exc
    profiles = []
    for name, a in aircraft.items():
        # Vue intercepts this key on reactive objects, even if it is an own
        # property. A profile using it would lose an aircraft on serialization.
        if name == "hasOwnProperty":
            raise ValueError("hasOwnProperty 是界面保留名称，请换一个飞机编号")
        _keys(a, AIRCRAFT_KEYS, name)
        if a["role"] not in ("leader", "follower"):
            raise ValueError(f"{name} 的角色必须为母机或子机")
        if not isinstance(a["label"], str) or len(a["label"]) > 32:
            raise ValueError(f"{name} 的显示名称最多 32 个字符")
        try:
            profiles.append(VehicleProfile(name, name, environment=pair.environment,
                                           **{k: a[k] for k in NETWORK_KEYS}))
        except ValueError as exc:
            raise ValueError(f"请检查 {name} 的编号、网络地址、端口和系统 ID") from exc
        check = a["frame_check"]
        if check is not None and (not isinstance(check, str) or not re.fullmatch("[0-9a-f]{64}", check)):
            raise ValueError(f"{name} 的坐标系核对记录无效")
    for role, name in (("leader", pair.leader_vehicle_id), ("follower", pair.follower_vehicle_id)):
        if name not in aircraft or aircraft[name]["role"] != role:
            raise ValueError("本次母机或子机未配置，或与所选飞机的角色不一致")
    try:
        VehicleRegistry(profiles, source_system_id=ground["source_system_id"])
    except ValueError as exc:
        raise ValueError("请检查系统 ID、电脑本地端口或飞机 IP 与端口组合是否冲突") from exc
    data["points"] = validate_points(data["points"])
    # A plan without explicit visual settings uses the same Yaw-only defaults
    # as FlightRun.
    xyz = flight_xyz(data["flight_xyz"] if "flight_xyz" in data else xyz_defaults(), data["points"])
    # Keep the exact field set of legacy profiles when normalizing directions.
    if "flight_xyz" in data:
        for key in ("yaw_target_deg", "camera_rpy_deg"):
            if key in data["flight_xyz"]:
                data["flight_xyz"][key] = xyz[key]
    return data


def save_profile(path, profile, *, previous=None):
    """Atomically replace local data, preserving the timestamp of an identical save."""
    raw = json.dumps(profile, ensure_ascii=False, indent=2, allow_nan=False).encode("utf-8")
    if raw == previous:
        return previous
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="wb", dir=path.parent, delete=False) as tmp:
        tmp_path = Path(tmp.name)
        try:
            tmp.write(raw)
            tmp.flush()
            tmp_path.replace(path)
        finally:
            tmp_path.unlink(missing_ok=True)
    return raw
