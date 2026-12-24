"""Lock the selected links and their own handover records, independent of role."""
from dataclasses import dataclass
from ipaddress import IPv4Address
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from formation.relative_task import SavedRelativeRoute
from scripts.run_uav_target import EXPECTED_ENDPOINTS, HANDOVER_VERIFIED
from web.flight_frames import TRANSFORM_KEYS, frame_check
from web.workbench_profile import ROOT, NETWORK_KEYS


def project_aircraft():
    network = json.loads((ROOT / "config/vehicles.json").read_text(encoding="utf-8"))
    world = json.loads((ROOT / "config/transforms.json").read_text(encoding="utf-8"))
    if world["world_frame"] != "WORLD_FLU":
        raise ValueError("实机须使用 WORLD_FLU 标定")
    rows = network.pop("vehicles")
    aircraft = {v["name"]: dict(v, **world["transforms"].get(v["name"], {})) for v in rows}
    if len(rows) != len(aircraft):
        raise ValueError("项目飞机编号重复")
    for name, expected in EXPECTED_ENDPOINTS.items():
        a = aircraft.get(name)
        if not a or (a["local_port"], a["sys_id"]) != expected or a["comp_id"] != 1:
            raise ValueError(f"{name} 项目基准身份不一致")
    return network, aircraft


def verified(a):
    return (a["enabled"] is True and a.get("calibrated") is True
            and HANDOVER_VERIFIED.get(a["name"]) is True)


def verified_airframes():
    _, aircraft = project_aircraft()
    return {name: {k: a[k] for k in NETWORK_KEYS} for name, a in aircraft.items() if verified(a)}


def project_frame(name, a, project):
    """Resolve only previously approved project values, never values from a plan."""
    candidates = (project[name],) if name in project else project.values()
    for ref in candidates:
        if (ref["enabled"] and ref.get("calibrated") is True
                and a["comp_id"] == ref["comp_id"] and a["remote_port"] == ref["remote_port"]
                and a.get("frame_check") == frame_check(ref)):
            return {k: ref[k] for k in TRANSFORM_KEYS}
    return None


def handover_identity(name, aircraft, project):
    # Keep the existing identity format, including the actual resolved frame.
    frame = project_frame(name, aircraft, project)
    if frame is None:
        raise ValueError(f"{name} 的项目坐标系未核对")
    return dict(name=name, **{k: aircraft[k] for k in sorted(NETWORK_KEYS)}, **frame)


def link_problem(name, a, ground, project):
    addr = IPv4Address(a["ip"])
    if any(k in a for k in TRANSFORM_KEYS):
        return "方案不能指定实机坐标变换"
    if not a["enabled"] or not a.get("frame_check"):
        return "请先启用飞机并核对动捕标定"
    if (addr.is_loopback or addr.is_multicast or addr.is_unspecified or addr.is_reserved
            or a["ip"] in (ground["ground_ip"], "255.255.255.255")):
        return "请核对飞机单播 IP"
    if any(name != other and any(a[k] == b[k] for k in ("sys_id", "ip", "local_port"))
           for other, b in project.items()):
        return "系统 ID、IP 或本地端口与其他项目飞机冲突"
    known = project.get(name)
    if known and (not verified(known) or known["local_port"] != a["local_port"]):
        return "请核对项目接管验证记录和原本地端口"
    # Keep the reviewed transport and WORLD_FLU settings. These are not
    # evidence that a newly added airframe has passed handover testing.
    if project_frame(name, a, project) is None:
        return "组件 ID、远端端口或动捕坐标变换不符合项目实机配置"
    return ""


@dataclass(frozen=True)
class Handover:
    name: str
    source: str
    verified: bool = False
    at: str | None = None
    problem: str = ""


def handover_state(name, a, ground, project, records):
    problem = link_problem(name, a, ground, project)
    if problem:
        return Handover(name, "blocked", problem=problem)
    record = records.get(name)
    if record:
        if record["identity"] != handover_identity(name, a, project):
            return Handover(name, "changed")
        return Handover(name, "manual" if record["verified"] else "revoked",
                        record["verified"], record["at"])
    known = project.get(name)
    if known and all(a[k] == known[k] for k in NETWORK_KEYS):
        return Handover(name, "project", True)
    return Handover(name, "pending")


@dataclass(frozen=True)
class WebRoute(SavedRelativeRoute):
    network_json: str
    world_json: str
    handovers: tuple[Handover, Handover]

    def require_handovers(self):
        names = (self.leader_vehicle_id, self.follower_vehicle_id)
        if tuple(item.name for item in self.handovers) != names:
            raise ValueError("接管验证记录与本次机组不一致")
        for item in self.handovers:
            if item.verified is not True:
                raise ValueError(f"{item.name} 尚未登记当前配置的人工接管验证")

    def managers(self, runner):
        # Reuse the production loaders. Both load eagerly, before any socket opens.
        with TemporaryDirectory(prefix="multi-uav-pair-") as folder:
            network, world = (Path(folder) / f for f in ("vehicles.json", "transforms.json"))
            network.write_text(self.network_json, encoding="utf-8")
            world.write_text(self.world_json, encoding="utf-8")
            fleet = runner.FleetManager(str(network))
            state = runner.WorldStateManager(runner.StateManager(fleet), str(world))
        return fleet, state


def flight_route(profile, points, records=None):
    ground, project = project_aircraft()
    if profile["ground"] != ground:
        raise ValueError("地面站配置与项目实机配置不一致")
    pair = (profile["leader"], profile["follower"])
    rows, transforms, handovers = [], {}, []
    for name in pair:
        a = profile["aircraft"][name]
        state = handover_state(name, a, ground, project, records or {})
        if state.problem:
            raise ValueError(f"{name} {state.problem}")
        handovers.append(state)
        rows.append(dict(name=name, **{k: a[k] for k in NETWORK_KEYS}))
        transforms[name] = project_frame(name, a, project)
    if rows[0]["ip"] == rows[1]["ip"]:
        raise ValueError("两架实机不能使用同一 IP")
    return WebRoute(*pair, "WORLD_FLU", points, json.dumps(dict(ground, vehicles=rows)),
                    json.dumps(dict(world_frame="WORLD_FLU", transforms=transforms)),
                    tuple(handovers))
