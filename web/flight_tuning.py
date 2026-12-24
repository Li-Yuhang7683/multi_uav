"""Versioned flight-only inputs. Rehearsal gains and simulated data never flow here."""
from dataclasses import asdict, dataclass
import math
from threading import TIMEOUT_MAX

from controller.capture_unload import UnloadProtection, UnloadSettings
from controller.final_arrival import FinalYawLimits
from controller.hover_readiness import HoverReadiness
from controller.relative_mission import PointArrival, TARGET_UPDATE_HZ
from controller.relative_visual_yaw import VISION_DURATION_S, VISION_WAIT_S, visual_timing_ns
from controller.visual_yaw_hover import HOLD_TRACKING_LIMIT_M, TAKEOVER_TIMEOUT_S
from controller.visual_yaw_limit import NO_PROGRESS_NS
from localization.models import finite_number
from state.odometry_reset import MAX_RESET_POSITION_JUMP_M, MAX_RESET_YAW_JUMP_DEG
from vision.target_stream import DEFAULT_MAX_AGE_MS


XYZ_LIMIT_DEFAULTS = dict(max_offset_mm=100., max_error_mm=100.)
VISUAL_TIMER_DEFAULTS = dict(limit_wait=False, limit_duration=False)


def direction_deg(deg):
    """Canonicalize a direction, never a tolerance, rate or accumulated offset."""
    if not finite_number(deg):
        raise ValueError("航向和安装角须为有限数")
    return deg if -180 <= deg <= 180 else math.remainder(deg, 360.)


def _check_time(value, scale, label):
    if not 1 <= value * scale < math.inf:
        raise ValueError(f"实机时间 {label} 须能换算为至少 1 纳秒")


@dataclass(frozen=True)
class NavigationTuning(UnloadProtection):
    """Numeric flight limits. Never replace the boolean flight interlocks."""
    heartbeat_timeout_ms: float = 3000
    landed_timeout_ms: float = 3000
    estimator_timeout_ms: float = 3000
    reset_timeout_ms: float = 3000
    reset_pair_gap_ms: float = 1000
    reset_position_m: float = MAX_RESET_POSITION_JUMP_M
    reset_yaw_deg: float = MAX_RESET_YAW_JUMP_DEG
    prepare_timeout_s: float = 20
    hover_timeout_s: float = 60
    ground_review_ms: float = 1000
    trim_review_ms: float = 1000
    unload_review_ms: float = 1000
    setpoint_hz: float = TARGET_UPDATE_HZ
    send_gap_ms: float = 200
    prestream_duration_s: float = 1.5
    prestream_count: int = 30
    prestream_timeout_s: float = 5
    auto_confirm_s: float = 3
    speed: float = .3
    yaw_rate: float = 20
    entry_xy_m: float = .05
    entry_z_m: float = .03
    entry_yaw_deg: float = 5
    final_yaw_max_age_ms: float = FinalYawLimits.max_age_ms
    final_yaw_max_gap_ms: float = FinalYawLimits.max_gap_ms

    def final_yaw_limits(self):
        return FinalYawLimits(max_age_ms=self.final_yaw_max_age_ms, max_gap_ms=self.final_yaw_max_gap_ms)

    @property
    def period_ns(self):
        return round(1e9 / self.setpoint_hz)

    def validate_navigation(self):
        self.final_yaw_limits()
        # All scalar entries have already passed the finite, positive check.
        for key in NavigationTuning.__dataclass_fields__:
            scale = 1e6 if key.endswith("_ms") else 1e9 if key.endswith("_s") else None
            if scale is not None:
                _check_time(getattr(self, key), scale, key)
        if type(self.prestream_count) is not int or self.prestream_count > 2**53-1:
            raise ValueError("预发送次数须为正整数")
        if self.setpoint_hz <= 2 or self.period_ns < 1:
            raise ValueError("控制频率须大于 2 Hz，且发送周期须能表示为正整数纳秒")
        if self.period_ns >= round(self.send_gap_ms * 1e6):
            raise ValueError("最大发送间隔须大于一个控制周期")
        duration = round(self.prestream_duration_s * 1e9)
        if duration <= 1_000_000_000:
            raise ValueError("预发送时长须大于 1 秒")
        ticks = max(self.prestream_count-1, (duration+self.period_ns-1)//self.period_ns)
        if round(self.prestream_timeout_s * 1e9) <= ticks*self.period_ns:
            raise ValueError("预发送超时须大于按当前频率完成时长和次数所需的时间")
        if self.reset_position_m < .000001:
            raise ValueError("重置位置跳变须至少 0.000001 m")

    def validate_plan(self, hover, unload):
        if hover.hover_dwell_s >= self.hover_timeout_s:
            raise ValueError("悬停稳定时间须小于起飞及悬停总窗口")
        if unload.enabled and round(unload.duration_s * 1e9) < 2*self.period_ns:
            raise ValueError("卸力时间不能短于当前控制频率的两个发送周期")


@dataclass(frozen=True)
class FlightTuning(NavigationTuning):
    """One immutable set of live limits per saved plan, shared by both roles."""
    position_age_ms: float = 1000
    yaw_age_ms: float = 1000
    vision_rx_ms: float = DEFAULT_MAX_AGE_MS
    vision_age_ms: float = DEFAULT_MAX_AGE_MS
    vision_gap_ms: float = DEFAULT_MAX_AGE_MS
    integration_gap_ms: float = DEFAULT_MAX_AGE_MS
    sse_timeout_s: float = 1.
    sse_reconnect_s: float = .5
    tracking_limit_m: float = HOLD_TRACKING_LIMIT_M
    takeover_timeout_s: float = TAKEOVER_TIMEOUT_S
    gain_per_s: float = .3
    filter_tau_s: float = .25
    deadband_deg: float = .5
    max_yaw_rate_deg_s: float = 2
    max_offset_deg: float = 15
    yaw_no_progress_s: float = NO_PROGRESS_NS / 1e9
    xyz_gain_per_s: float = 1.2
    xyz_filter_tau_s: float = .15
    xyz_deadband_mm: float = 1.
    xyz_max_rate_mm_s: float = 30.
    xyz_tolerance_mm: float = 3.
    xyz_dwell_s: float = .5

    def __post_init__(self):
        for name in FlightTuning.__dataclass_fields__:
            value = getattr(self, name)
            if not finite_number(value) or value <= 0:
                raise ValueError(f"实机参数 {name} 须为有限正数")
        self.validate_navigation()
        for key in ("vision_rx_ms", "vision_age_ms", "vision_gap_ms", "integration_gap_ms"):
            _check_time(getattr(self, key), 1e6, key)
        for key in ("takeover_timeout_s", "yaw_no_progress_s"):
            _check_time(getattr(self, key), 1e9, key)
        if not all(.001 <= sec <= TIMEOUT_MAX for sec in (self.sse_timeout_s, self.sse_reconnect_s)):
            raise ValueError("视觉网络超时和重连间隔至少为 0.001 秒且须在系统计时范围内")
        if self.integration_gap_ms < 50:
            raise ValueError("视觉积分间隔上限须至少 50 ms")
        # Yaw integration uses the navigation tick. Longer periods would re-prime
        # the filter on every update even with a continuous stream of fresh frames.
        if self.period_ns > self.integration_gap_ms * 1e6:
            raise ValueError("控制周期不能超过视觉积分间隔上限，请提高控制频率或调整积分间隔")
        if self.filter_tau_s < .25 or self.deadband_deg < .5:
            raise ValueError("视觉 Yaw 滤波时间常数须至少 0.25 s，死区须至少 0.5°")
        if self.xyz_deadband_mm > self.xyz_tolerance_mm:
            raise ValueError("XYZ 死区不能大于达标容差")

    def frame_limits(self):
        return dict(max_age_ms=self.vision_age_ms, max_rx_ms=self.vision_rx_ms,
                    max_gap_ms=self.vision_gap_ms)


LEGACY_TUNING_KEYS = FlightTuning.__dataclass_fields__.keys() - NavigationTuning.__dataclass_fields__.keys()
FINAL_YAW_KEYS = {"final_yaw_max_age_ms", "final_yaw_max_gap_ms"}
PRE_YAW_TUNING_KEYS = FlightTuning.__dataclass_fields__.keys() - FINAL_YAW_KEYS


def flight_tuning(data):
    # Upgrade only an exact old field set. A partially submitted new section is invalid.
    if not isinstance(data, dict) or data.keys() not in (
            LEGACY_TUNING_KEYS, PRE_YAW_TUNING_KEYS, FlightTuning.__dataclass_fields__.keys()):
        raise ValueError("实机导航、视觉和反馈参数缺失或含未知字段，请刷新页面核对")
    return FlightTuning(**data)


def _visual_options():
    return dict(polarity=[1, 1, 1, -1], camera_axes=[True]*3,
                yaw_enabled=True, yaw_target_deg=0., yaw_verified=False)


def xyz_defaults():
    # Never infer camera geometry, Tag targets or activation from a Yaw-only plan.
    return dict(_visual_options(), enabled=False, target_mm=[None]*3, camera_rpy_deg=[None]*3,
                axes=[True, True, False], camera_axes=[True, True, False], verified=False,
                wait_s=VISION_WAIT_S, duration_s=VISION_DURATION_S, **VISUAL_TIMER_DEFAULTS, **XYZ_LIMIT_DEFAULTS)


def flight_xyz(data, points):
    """Validate JSON before saving and again before opening any transport."""
    options = _visual_options()
    # Fill a missing pair only for older plans. Partial pairs fail validation.
    if isinstance(data, dict) and data.keys().isdisjoint(XYZ_LIMIT_DEFAULTS):
        data = dict(data, **XYZ_LIMIT_DEFAULTS)
    if isinstance(data, dict) and data.keys().isdisjoint(("wait_s", "duration_s")):
        data = dict(data, wait_s=VISION_WAIT_S, duration_s=VISION_DURATION_S)
    if isinstance(data, dict) and data.keys().isdisjoint(VISUAL_TIMER_DEFAULTS):
        # Keep old durations available as presets only, without changing the saved version.
        data = dict(data, **VISUAL_TIMER_DEFAULTS)
    if isinstance(data, dict) and data.keys() == xyz_defaults().keys() - options.keys():
        data = dict(options, **data)  # old plans used all three camera measurements
    if (not isinstance(data, dict) or data.keys() != xyz_defaults().keys()
            or type(data["enabled"]) is not bool or type(data["verified"]) is not bool
            or any(type(data[key]) is not bool for key in VISUAL_TIMER_DEFAULTS)):
        raise ValueError("实机视觉 XYZ 设置无效")
    visual_timing_ns(data["wait_s"], data["duration_s"])
    if any(not finite_number(data[key]) or data[key] <= 0 for key in XYZ_LIMIT_DEFAULTS):
        raise ValueError("最大累计补偿和视觉误差门限须为有限正数，单位为 mm")
    for field in ("target_mm", "camera_rpy_deg", "axes", "camera_axes"):
        if not isinstance(data[field], list) or len(data[field]) != 3:
            raise ValueError("视觉目标、安装角和修正轴须各有三个分量")
    target, angles, axes = data["target_mm"], data["camera_rpy_deg"], data["axes"]
    signs = data["polarity"]
    if (not isinstance(signs, list) or len(signs) != 4
            or any(type(s) is not int or s not in (-1, 1) for s in signs)
            or any(type(v) is not bool for v in data["camera_axes"])
            or type(data["yaw_enabled"]) is not bool or type(data["yaw_verified"]) is not bool
            or not finite_number(data["yaw_target_deg"])):
        raise ValueError("极性只能为 +1 或 −1，Yaw 目标读数须为有限数")
    if data["yaw_enabled"] and signs[3] != -1 and not data["yaw_verified"]:
        raise ValueError("更改已验证的 Yaw 极性后须重新确认方向")
    if not data["yaw_enabled"] and not data["enabled"]:
        raise ValueError("末点至少保留一种视觉闭环")
    if (any(type(v) is not bool for v in axes)
            or any(v is not None and not finite_number(v) for v in target+angles)
            or (target[2] is not None and target[2]<=0)):
        raise ValueError("请核对相机目标和安装角，光轴 Z 须为正")
    data = dict(data, yaw_target_deg=direction_deg(data["yaw_target_deg"]),
                camera_rpy_deg=[direction_deg(a) if a is not None else None for a in angles])
    if data["enabled"] or data["verified"]:
        if (None in angles or not data["verified"] or not any(data["camera_axes"])
                or any(v is None and on for v,on in zip(target, data["camera_axes"]))):
            raise ValueError("请填写启用轴目标与安装角，并核对方向和极性")
    if data["enabled"] and (not points or not any(on and points[-1].get(k) != "hold"
                                                   for k, on in zip("xyz", axes))):
        raise ValueError("末点至少需要一个指定目标且启用精调的轴")
    if data["enabled"]:
        from vision.position_alignment import CameraAxes
        rotation = CameraAxes(data)
        outputs = [on and points[-1][k] != "hold" for k,on in zip("xyz", axes)]
        if not any(rotation.usable_inputs(outputs)):
            raise ValueError("所选相机轴无法作用于允许修正的母机轴，请核对安装角和保持轴")
    return data


@dataclass(frozen=True)
class FlightHover:
    hover_dwell_s: float = 1.5
    hover_max_speed_mps: float = .15
    hover_max_displacement_m: float = .05
    hover_max_gap_ms: float = 180
    hover_max_age_ms: float = 100
    handover_max_age_ms: float = 300
    hover_yaw_max_age_ms: float = 100
    handover_yaw_max_age_ms: float = 300
    offboard_wait_s: float = 60
    takeoff_height_m: float = 1.5
    takeoff_tolerance_m: float = .05

    def __post_init__(self):
        if not all(finite_number(v) and v > 0 for v in (getattr(self, k) for k in FlightHover.__dataclass_fields__)):
            raise ValueError("悬停和接管参数必须是有限正数")
        if self.hover_max_age_ms > self.hover_max_gap_ms:
            raise ValueError("判稳位置帧龄不能超过位置采样间隔")
        for key in ("hover_max_age_ms", "hover_max_gap_ms", "handover_max_age_ms",
                    "hover_yaw_max_age_ms", "handover_yaw_max_age_ms"):
            if getattr(self, key) < 1:
                raise ValueError("帧龄和采样间隔须至少 1 ms")
            _check_time(getattr(self, key), 1e6, key)
        if self.hover_dwell_s < .001:
            raise ValueError("悬停时间须至少 0.001 秒")
        _check_time(self.hover_dwell_s, 1e9, "hover_dwell_s")
        _check_time(self.offboard_wait_s, 1e9, "offboard_wait_s")
        if self.takeoff_tolerance_m >= self.takeoff_height_m:
            raise ValueError("Takeoff 高度容差须小于起飞高度")
        HoverReadiness(**self.limits())

    def limits(self):
        return dict(dwell_s=self.hover_dwell_s, max_speed_mps=self.hover_max_speed_mps,
                    max_displacement_m=self.hover_max_displacement_m, max_gap_ms=self.hover_max_gap_ms,
                    max_age_ms=self.hover_max_age_ms, handover_max_age_ms=self.handover_max_age_ms)


HOVER_YAW_KEYS = {"hover_yaw_max_age_ms", "handover_yaw_max_age_ms"}


def flight_hover(data):
    keys = FlightHover.__dataclass_fields__.keys()
    legacy = keys - {"takeoff_height_m", "takeoff_tolerance_m"}
    if not isinstance(data, dict) or data.keys() not in (
            keys, legacy, keys - HOVER_YAW_KEYS, legacy - HOVER_YAW_KEYS):
        raise ValueError("实机悬停参数缺失或含未知字段")
    return FlightHover(**data)


def arrival_rule(data):
    if not isinstance(data, dict) or data.keys() != PointArrival.__dataclass_fields__.keys():
        raise ValueError("航点判稳参数缺失或含未知字段")
    rule = PointArrival(**data)
    if min(rule.max_gap_ms, rule.max_age_ms) < 1:
        raise ValueError("航点位置帧龄和采样间隔须至少 1 ms")
    _check_time(rule.max_gap_ms, 1e6, "max_gap_ms")
    _check_time(rule.max_age_ms, 1e6, "max_age_ms")
    return rule


def point_rules(points):
    rules = tuple(arrival_rule(p["arrival"]) if "arrival" in p else
                  PointArrival(dwell_s=1 if i == len(points)-1 else 0)
                  for i, p in enumerate(points))
    if not rules or not rules[-1].dwell_s:
        raise ValueError("视觉末点需要连续判稳，请设置大于零的末点稳定时间")
    return rules


def flight_defaults():
    return dict(hover=asdict(FlightHover()), xyz=xyz_defaults(), unload=asdict(UnloadSettings()),
                tuning=asdict(FlightTuning()),
                intermediate=asdict(PointArrival()),
                final=asdict(PointArrival(dwell_s=1)))
