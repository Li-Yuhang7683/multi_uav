"""Synthetic stimuli for deterministic controller tests. Never imported by the WebUI."""
from copy import deepcopy
from dataclasses import asdict, dataclass
from controller.airborne_entry_readiness import (
    DUAL_HOVER_MAX_DISPLACEMENT_M, DUAL_HOVER_MAX_SPEED_MPS,
)
from controller.final_arrival import FinalArrivalLimits
from localization.models import finite_number
from controller.hover_readiness import HoverReadiness
from controller.relative_mission import RelativeLimits, TICK_NS
from controller.relative_visual_yaw import VISION_WAIT_NS
from controller.visual_yaw_hover import HOLD_TRACKING_LIMIT_M
from vision.yaw_alignment_preview import VisualYawParameters
from web.workbench_profile import (
    _keys, number, default_profile as flight_profile, validate_profile as validate_flight,
)

TICK_MS = TICK_NS // 1_000_000


@dataclass(frozen=True)
class PreviewLimits:
    speed_mps: float = .3
    yaw_rate_deg_s: float = 20
    xy_tolerance_m: float = .05
    z_tolerance_m: float = .03
    yaw_tolerance_deg: float = 5
    feedback_age_ms: float = 200

    def __post_init__(self):
        if (not all(number(v) > 0 for v in asdict(self).values())
                or self.yaw_tolerance_deg > 180):
            raise ValueError("Invalid preview limits")


def hover_defaults():
    base = HoverReadiness()
    return dict(dwell_s=base.dwell_ns / 1e9, max_speed_mps=DUAL_HOVER_MAX_SPEED_MPS,
                max_displacement_m=DUAL_HOVER_MAX_DISPLACEMENT_M,
                max_gap_ms=base.max_gap_ns / 1e6)


def simulation_defaults():
    return dict(climb_speed_mps=.6, leader_speed_mps=.6, leader_yaw_rate_deg_s=30,
                step_xy_m=.2, step_z_m=.1, step_yaw_deg=15, feedback_delay_ms=0,
                vision_delay_ms=0)


def _position_settings():
    return dict(enabled=False, axes=[True, True, True], target_mode="waypoint",
                target_mm=[0, -500, 2000], bias_mm=[20, -10, 30],
                gain_per_s=1.2, filter_tau_s=.15, deadband_mm=1, max_rate_mm_s=30,
                max_offset_mm=100, tolerance_mm=3, dwell_s=.5)


def position_defaults():
    """Complete synthetic geometry for standalone previews and pre-v5 profiles."""
    return dict(_position_settings(), camera_offset_mm=[0, 0, 0],
                camera_rpy_deg=[0, 0, 0], tag_below_mm=0)


def vision_defaults():
    return dict(duration_s=15, wait_s=VISION_WAIT_NS / 1e9,
                final_arrival=asdict(FinalArrivalLimits()),
                tracking_limit_m=HOLD_TRACKING_LIMIT_M, position=_position_settings())


def navigation_limits(profile):
    limits = profile["limits"]
    return RelativeLimits.from_degrees(
        limits["speed_mps"], limits["yaw_rate_deg_s"], limits["xy_tolerance_m"],
        limits["z_tolerance_m"], limits["yaw_tolerance_deg"])


def final_arrival_limits(profile):
    settings = profile["vision"]["final_arrival"]
    dwell = max(settings["dwell_s"], profile["limits"]["arrival_dwell_s"])
    return FinalArrivalLimits(**dict(settings, dwell_s=dwell))


def _values(seq, size):
    if not isinstance(seq, list) or len(seq) != size or not all(map(finite_number, seq)):
        raise ValueError("请完整填写坐标和航向")


def _validate_position(p):
    _keys(p, _position_settings(), "视觉位置")
    axes = p["axes"]
    if (type(p["enabled"]) is not bool or not isinstance(axes, list) or len(axes) != 3
            or any(type(v) is not bool for v in axes) or (p["enabled"] and not any(axes))):
        raise ValueError("启用视觉位置时应至少选择一个修正轴")
    if p["target_mode"] not in ("waypoint", "camera"):
        raise ValueError("请选择视觉位置目标来源")
    for field in ("target_mm", "bias_mm"):
        _values(p[field], 3)
    if p["target_mm"][2] <= 0:
        raise ValueError("指定的 Tag 必须在相机前方，光轴 Z 应为正")
    if any(number(p[k]) < 0 for k in ("filter_tau_s", "deadband_mm", "dwell_s")):
        raise ValueError("位置滤波、死区和稳定时间不能为负数")
    if (any(number(p[k]) <= 0 for k in ("gain_per_s", "max_rate_mm_s", "max_offset_mm", "tolerance_mm"))
            or p["deadband_mm"] > p["tolerance_mm"]):
        raise ValueError("位置增益、速率、限幅和精度容差须为正，死区不能大于精度容差")


def _validate_tuning(data):
    h = data["hover"]
    _keys(h, hover_defaults(), "悬停判定")
    if any(number(v) <= 0 for v in h.values()) or h["max_gap_ms"] < TICK_MS:
        raise ValueError("悬停参数须为正，20 Hz 仿真的最大采样间隔至少为 50 ms")
    HoverReadiness(**h)
    sim = data["simulation"]
    _keys(sim, simulation_defaults(), "仿真参数")
    for k, v in sim.items():
        if k in ("feedback_delay_ms", "vision_delay_ms"):
            if not 0 <= number(v) <= 60000:
                raise ValueError("仿真延迟须在 0 至 60000 ms 之间")
        elif number(v) <= 0:
            raise ValueError("仿真速度和步长须为正数")
    if sim["step_yaw_deg"] > 180:
        raise ValueError("母机转向步长不能超过 180°")
    limits = data["limits"]
    _keys(limits, (*asdict(PreviewLimits()), "arrival_dwell_s"), "导航参数")
    if number(limits["arrival_dwell_s"]) < 0:
        raise ValueError("航点到达稳定时间不能为负数")
    PreviewLimits(**{k: limits[k] for k in PreviewLimits.__dataclass_fields__})
    navigation_limits(data)
    v = data["vision"]
    _keys(v, ("enabled", "error_deg", "parameters", *vision_defaults()), "视觉")
    arrival = v["final_arrival"]
    _keys(arrival, FinalArrivalLimits.__dataclass_fields__, "末点判稳")
    if any(number(x) <= 0 for x in arrival.values()) or arrival["max_gap_ms"] < TICK_MS:
        raise ValueError("末点判稳参数须为正，20 Hz 仿真的最大采样间隔至少为 50 ms")
    FinalArrivalLimits(**arrival)
    final_arrival_limits(data)
    if type(v["enabled"]) is not bool or not -180 < number(v["error_deg"]) < 180:
        raise ValueError("合成视觉误差必须大于 −180° 且小于 180°")
    if not 0 < number(v["duration_s"]) <= 30:
        raise ValueError("视觉演练时长须大于 0 且不超过 30 秒")
    if number(v["wait_s"]) <= 0 or number(v["tracking_limit_m"]) <= 0:
        raise ValueError("等待 Tag 时长和跟踪偏差上限须为正数")
    _keys(v["parameters"], VisualYawParameters.__dataclass_fields__, "视觉参数")
    VisualYawParameters(**v["parameters"])
    _validate_position(v["position"])


def vision_for_pair(profile):
    """Resolve a private runtime copy from the selected aircraft only."""
    camera = profile["aircraft"][profile["leader"]]["camera"]
    tag = profile["aircraft"][profile["follower"]]["tag"]
    result = deepcopy(profile["vision"])
    result.update(tag_id=tag["tag_id"], sensor_sign=camera["sensor_sign"])
    result["position"].update(camera_offset_mm=list(camera["offset_mm"]),
                              camera_rpy_deg=list(camera["rpy_deg"]),
                              tag_below_mm=tag["below_mm"])
    return result


def synthetic_geometry():
    """Projection inputs for the synthetic camera, never used by real flight."""
    return dict(camera=dict(offset_mm=[0, 0, 0], rpy_deg=[0, 0, 0], sensor_sign=-1),
                tag=dict(tag_id=0, below_mm=0))


def scenario_from_profile(current, *, yaw=False):
    """Generate the old test-only format without relying on live visual defaults."""
    if current["version"] == 7:
        return deepcopy(current)
    p = deepcopy(current)
    for aircraft in p["aircraft"].values():
        aircraft.update(synthetic_geometry())
    p.update(version=7, startup="manual", hover=hover_defaults(), simulation=simulation_defaults(),
             limits=dict(asdict(PreviewLimits()), arrival_dwell_s=0),
             vision=dict(vision_defaults(), enabled=yaw, error_deg=8,
                         parameters=asdict(VisualYawParameters(-1, 1, .25, .5, 5, 15))))
    return p


def default_profile(**kwargs):
    return scenario_from_profile(flight_profile(**kwargs), yaw=kwargs.get("visual_docking", False))


def _restore_test_geometry(data, p):
    # Synthetic stimuli deliberately exercise both sensor directions. These
    # values are never taken from or written to the live flight_xyz block.
    for name, aircraft in p["aircraft"].items():
        camera, tag = aircraft["camera"], aircraft["tag"]
        if data["version"] >= 5:
            source = data["aircraft"][name]
            for key in ("camera", "tag"):
                for field in aircraft[key]:
                    aircraft[key][field] = deepcopy(source[key][field])
        elif data["version"] >= 3:
            old = data["vision"]
            if name == p["leader"]:
                camera.update(rpy_deg=deepcopy(old["position"]["camera_rpy_deg"]),
                              offset_mm=deepcopy(old["position"]["camera_offset_mm"]),
                              sensor_sign=old.get("sensor_sign", -1))
            elif name == p["follower"]:
                tag.update(tag_id=old["tag_id"], below_mm=old["position"]["tag_below_mm"])
        _values(camera["offset_mm"], 3)
        if number(tag["below_mm"]) < 0 or type(tag["tag_id"]) is not int or not 0 <= tag["tag_id"] < 2**53:
            raise ValueError("Invalid synthetic tag")
        if type(camera["sensor_sign"]) is not int or camera["sensor_sign"] not in (-1, 1):
            raise ValueError("Invalid synthetic sensor sign")
        _values(camera["rpy_deg"], 3)
        if any(abs(angle) > 180 for angle in camera["rpy_deg"]):
            raise ValueError("Invalid synthetic camera orientation")


def validate_profile(data):
    # Exercise the real importer and aircraft checks first. Synthetic data
    # are then added back to a private copy only for these unit tests.
    p = scenario_from_profile(validate_flight(data))
    _restore_test_geometry(data, p)
    for key in ("startup", "hover", "simulation", "limits"):
        if key in data:
            if key == "limits":
                p[key].update(deepcopy(data[key]))
            else:
                p[key] = deepcopy(data[key])
    if p["startup"] not in ("manual", "auto"):
        raise ValueError("invalid test startup")
    v = deepcopy(data["vision"])
    if data["version"] <= 4:
        v.pop("tag_id", None)
        v.pop("sensor_sign", None)
        for field in ("tag_below_mm", "camera_offset_mm", "camera_rpy_deg"):
            v.get("position", {}).pop(field, None)
        p["vision"].update(v)
    else:
        p["vision"] = v
    _validate_tuning(p)
    return p
