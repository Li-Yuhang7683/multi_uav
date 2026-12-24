"""Opt-in web operator adapter. No transport is opened on import.

The worker owns the PX4 loop. During a run HTTP reads snapshots and may
request a bounded trim or confirm a configured ground capture. The navigator
alone computes the outgoing reference.
"""
from dataclasses import asdict, dataclass, field, replace
import math
import json
from threading import Event, Lock
from types import SimpleNamespace
import time
from uuid import uuid4

from pymavlink.dialects.v20 import common as mav
from controller.capture_unload import CaptureRequest, UnloadSettings, LEADER_FRAME, WORLD_FRAME
from web.flight_unload import ThrustFeedback
from controller.flight_feedback import hover_mode_allowed, is_auto_takeoff
from controller.offboard_state_machine import OffboardPhase
from controller.relative_visual_yaw import VISION_DURATION_S, VISION_WAIT_S, VISUAL_TRIM_AXES, VisualTrim
from controller.relative_navigator import TargetTrim
from web.flight_tuning import (FlightHover, FlightTuning, flight_hover, flight_tuning, flight_xyz,
                               xyz_defaults, point_rules)
from vision.position_alignment import PositionAlignment
from formation.relative_task import HOLD, RoutePoint
from web.flight_pair import flight_route
from web.flight_archive import FlightArchive
from scripts import run_uav_relative_target as runner
from scripts.relative_console import OperatorCommand, RelativeStatus, display_phase
from scripts.run_uav_visual_yaw import parameters
from web.workbench_profile import validate_points, validate_profile


@dataclass(frozen=True)
class FlightSettings(FlightHover, FlightTuning):
    """Reviewed settings for one leader mode."""
    tolerance: tuple = field(init=False)
    # Runtime input for the shared vision controller, never supplied by a plan.
    tag_id: int = field(default=0, init=False)
    vision_sign: int = -1
    wait_s: float = VISION_WAIT_S
    duration_s: float = VISION_DURATION_S
    limit_wait: bool = False
    limit_duration: bool = False
    leader_on_ground: bool = True
    offboard_mode: str = "manual"

    def __post_init__(self):
        FlightHover.__post_init__(self)
        FlightTuning.__post_init__(self)
        object.__setattr__(self, "tolerance", (self.entry_xy_m, self.entry_z_m, self.entry_yaw_deg))

    @property
    def request_yaw_age_ms(self):
        return min(self.hover_yaw_max_age_ms, self.handover_yaw_max_age_ms, self.yaw_age_ms)


SETTINGS = FlightSettings()
CONFIRMATIONS = {"route", "site", "heading", "recovery", "rc"}
LEADER_MODES = ("ground", "airborne_position")
OFFBOARD_MODES = ("manual", "auto")
UNLOAD_MODES = ("manual", "auto")
# Compatibility constants for consumers of the original defaults.
AUTO_CONFIRM_NS = round(SETTINGS.auto_confirm_s * 1e9)
GROUND_REVIEW_MAX_NS = round(SETTINGS.ground_review_ms * 1e6)


def saved_route(profile, records=None):
    p = validate_profile(profile)
    point_rules(p["points"])
    if p["points"][-1]["yaw"] == HOLD:
        raise ValueError("视觉末点需指定相对航向")
    return flight_route(p, tuple(RoutePoint.from_record(row) for row in p["points"]), records)


def _pose(point, yaw_rad):
    return dict(x=point.x, y=point.y, z=point.z, yaw=math.degrees(yaw_rad))


def _aircraft(now, pose, state, feedback):
    return dict(**_pose(pose.position_m, pose.yaw_rad), mode=feedback.mode_name,
                armed=feedback.armed, airborne=feedback.airborne,
                position_ms=state.world.timestamp.age_ms(now),
                yaw_ms=state.attitude.euler_timestamp.age_ms(now))


class FlightRun:
    def __init__(self, plan, base, name, points, log_dir, *, hover=None, xyz=None,
                 leader_mode="ground", offboard_mode="manual", unload=None, tuning=None,
                 unload_mode="manual"):
        points = validate_points(points)
        if tuple(RoutePoint.from_record(row) for row in points) != plan.points:
            raise ValueError("显示航线与实机航线不一致")
        if leader_mode not in LEADER_MODES:
            raise ValueError("无效的母机工作模式")
        if offboard_mode not in OFFBOARD_MODES:
            raise ValueError("无效的子机 Offboard 切换方式")
        self.id = uuid4().hex
        self.unload = UnloadSettings() if unload is None else UnloadSettings.parse(unload)
        if unload_mode not in UNLOAD_MODES or (unload_mode == "auto" and not self.unload.enabled):
            raise ValueError("请先启用并保存抓取卸力，再选择本次任务的卸力方式")
        self.unload_mode = unload_mode
        self.unload_frame = None
        required = set(CONFIRMATIONS)
        if self.unload.enabled:
            required.add("unload")
            if unload_mode == "auto":
                required.add("auto_unload")
            self.unload_frame = WORLD_FRAME if leader_mode == "ground" else LEADER_FRAME
            if leader_mode == "airborne_position":
                required.add("airborne_unload")
        if leader_mode == "airborne_position":
            required.add("airborne_position")
        if offboard_mode == "auto":
            required.add("auto_offboard")
        self.required_confirmations = frozenset(required)
        self.settings = FlightSettings(**(asdict(flight_hover(hover)) if hover is not None else {}),
                                       **(asdict(flight_tuning(tuning)) if tuning is not None else {}))
        self.settings.validate_plan(self.settings, self.unload)
        self.point_rules = point_rules(points)
        xyz = flight_xyz(xyz_defaults() if xyz is None else xyz, points)
        self.yaw_enabled = xyz["yaw_enabled"]
        self.yaw_target_deg = xyz["yaw_target_deg"]
        self.settings = replace(self.settings, leader_on_ground=leader_mode == "ground",
                                offboard_mode=offboard_mode,
                                vision_sign=xyz["polarity"][3] if self.yaw_enabled else -1,
                                limit_wait=xyz["limit_wait"], limit_duration=xyz["limit_duration"],
                                wait_s=xyz["wait_s"], duration_s=xyz["duration_s"])
        self.verified_web_sign = self.settings.vision_sign if xyz["yaw_verified"] else None
        self.position_alignment = None
        if xyz["enabled"]:
            axes = tuple(on and points[-1][k] != "hold" for k, on in zip("xyz", xyz["axes"]))
            s = self.settings
            config = dict(target_mm=tuple(xyz["target_mm"]), camera_rpy_deg=tuple(xyz["camera_rpy_deg"]),
                          polarity=tuple(xyz["polarity"][:3]), camera_axes=tuple(xyz["camera_axes"]),
                          gain_per_s=s.xyz_gain_per_s, filter_tau_s=s.xyz_filter_tau_s,
                          deadband_mm=s.xyz_deadband_mm, max_rate_mm_s=s.xyz_max_rate_mm_s,
                          max_offset_mm=xyz["max_offset_mm"], max_error_mm=xyz["max_error_mm"],
                          tolerance_mm=s.xyz_tolerance_mm, dwell_s=s.xyz_dwell_s)
            self.position_alignment = PositionAlignment(config, axes)
        self._trim_lock = Lock()
        self._trim_request = None
        self._trim_revision = 0
        self._trim_result = ""
        self._unload_request = None
        self._unload_review = None
        self._unload_result = ""
        self._captured = False
        self._board_attempt = None
        self._board_floor_ns = 0
        self.auto_unload_state = "WAIT_FINAL" if unload_mode == "auto" else None
        self.plan, self.base = plan, base
        plan.require_handovers()
        links = json.loads(plan.network_json)["vehicles"]
        pair = {role: dict(link, airframe=item.name, handover=asdict(item)) for role, link, item in
                zip(("leader", "follower"), links, plan.handovers)}
        self.archive = FlightArchive(log_dir, self.id)
        self.thrust = ThrustFeedback(pair["follower"], self.settings) if self.unload.enabled else None
        self.stopped_ns = self.stop_request = None
        self.summary = dict(id=self.id, base=base, name=name, pair=pair, leader_mode=leader_mode,
                            offboard_mode=offboard_mode, unload=asdict(self.unload),
                            unload_frame=self.unload_frame, unload_mode=unload_mode,
                            points=points, log=None,
                            settings=asdict(self.settings), arrivals=[asdict(r) for r in self.point_rules])
        self.summary["xyz"] = {k:tuple(v) if isinstance(v,list) else v for k,v in xyz.items()}
        inputs = self.position_alignment.camera_axes if self.position_alignment else (False,)*3
        self.visual_axes = (*inputs, self.yaw_enabled)
        self.summary["visual_axes"] = self.visual_axes
        self.release = Event()
        self.abort = Event()
        self._switch_lock = Lock()
        self._requested_ns = None
        self._deadline_ns = None
        self._request_mode = None
        self.entry_yaw_limit_ms = min(self.settings.hover_yaw_max_age_ms, self.settings.yaw_age_ms)
        self.confirmations = frozenset()
        self.last_publish = 0
        self.last_advance = None
        self.completed = ()
        self.latest = dict(phase="CONNECTING", active=-1)
        self.log_result = None
        self.ground_z = None
        self.takeoff_height_ok = True
        self.takeoff_height_reached = False
        self.takeoff_landed_ns = None
        self.awaiting_in_air = False

    @property
    def log(self):
        return self.archive.csv

    @property
    def authorized(self):
        return self.release.is_set() and self.confirmations == self.required_confirmations and not self.cancelled()

    def cancelled(self):
        return self.abort.is_set()

    def cancel(self, source="WEB_TAKEOVER"):
        # Serialize operator cancellation with the single nonblocking send.
        with self._switch_lock:
            if not self.abort.is_set():
                self.stop_request = source
            self.abort.set()

    def check_entry_yaw(self, nav, ls, fs, now, hover, entry):
        """Apply both Euler clocks to the existing dwell before any Offboard entry."""
        s = self.settings
        if nav.fsm.phase is OffboardPhase.WAIT_OFFBOARD:
            # Only a qualified wait may use the handover allowance. Rebuilding
            # dwell and issuing a mode request still require fresh hover data.
            if nav.hover_ready and (s.offboard_mode == "manual" or self._requested_ns is not None):
                limit = min(s.handover_yaw_max_age_ms, s.yaw_age_ms)
            else:
                limit = s.request_yaw_age_ms
        elif nav.fsm.phase is OffboardPhase.PRESTREAM and nav.streamer.prestream_confirmed(now):
            # This very poll may open the switch window, even if the switch
            # age was configured tighter than the initial hover age.
            limit = s.request_yaw_age_ms
        else:
            limit = min(s.hover_yaw_max_age_ms, s.yaw_age_ms)
        self.entry_yaw_limit_ms = limit
        leader_ok = ls.attitude.euler_timestamp.is_fresh(limit, now)
        follower_ok = fs.attitude.euler_timestamp.is_fresh(limit, now)
        if not leader_ok:
            # A disarmed leader still supplies the heading of the route.
            (entry.leader_hover if entry else hover).reject("LEADER_HOVER_YAW_STALE")
        if not follower_ok:
            (entry.follower_hover if entry else hover).reject("FOLLOWER_HOVER_YAW_STALE")
        return leader_ok and follower_ok

    def request_offboard_if_ready(self, nav, client, leader, follower, ls, fs, ff, now):
        """Worker only, immediately after a successful scheduled hold setpoint."""
        if (self.settings.offboard_mode != "auto" or self._requested_ns is not None
                or nav.terminated or nav.entry is not None or not nav.hover_ready
                or nav.fsm.phase is not OffboardPhase.WAIT_OFFBOARD):
            return
        runner.check_hover_endpoints(self.plan, leader, follower, nav.guard)
        with self._switch_lock:
            if self.cancelled() or self._requested_ns is not None:
                return
            link = self.summary["pair"]["follower"]
            if (not self.authorized or "auto_offboard" not in self.confirmations
                    or client.name != self.plan.follower_vehicle_id or fs.name != client.name
                    or (client.target_system_id, client.target_component_id) != (link["sys_id"], link["comp_id"])
                    or ff.offboard is not False or ff.armed is not True or ff.airborne is not True
                    or not hover_mode_allowed(ff, allow_takeoff=self.settings.leader_on_ground)):
                raise RuntimeError("AUTO_OFFBOARD_NOT_AUTHORIZED")
            stamp = time.monotonic_ns()
            end = round((nav.fsm.phase_started_s + nav.fsm.mode_timeout_s)*1e9)
            if stamp < now or stamp >= end or not nav.streamer.prestream_confirmed(stamp):
                raise RuntimeError("AUTO_OFFBOARD_WINDOW_INVALID")
            # The longer age allowance for a manual switch cannot trigger a request.
            states = (fs,) if self.settings.leader_on_ground else (ls, fs)
            if not all(s.world.timestamp.is_fresh(self.settings.hover_max_age_ms, stamp) for s in states):
                return
            if not all(s.attitude.euler_timestamp.is_fresh(self.settings.request_yaw_age_ms, stamp)
                       for s in (ls, fs)):
                return
            self._requested_ns = stamp
            self._deadline_ns = min(end, stamp + round(self.settings.auto_confirm_s * 1e9))
            self._request_mode = (ff.main_mode, ff.sub_mode)
            if not client.request_px4_offboard():
                raise RuntimeError("AUTO_OFFBOARD_SEND_FAILED")

    def check_offboard_reply(self, client, messages, fs, ff, hover_ready, now):
        """Check before the navigator can accept the first Offboard heartbeat."""
        if self.settings.offboard_mode != "auto":
            return
        if self._requested_ns is None:
            if ff.offboard:
                raise RuntimeError("UNEXPECTED_OFFBOARD")
            return
        if now >= self._deadline_ns:
            raise RuntimeError("AUTO_OFFBOARD_TIMEOUT")
        if not hover_ready:
            raise RuntimeError("AUTO_OFFBOARD_HOVER_LOST")
        for rx in messages:
            msg = rx.message
            if (rx.vehicle_name == client.name and rx.receive_time_ns > self._requested_ns
                    and msg.get_type() == "COMMAND_ACK" and msg.command == mav.MAV_CMD_DO_SET_MODE
                    and msg.target_system in (0, client.source_system_id)
                    and msg.target_component in (0, client.source_component_id)
                    and msg.result not in (mav.MAV_RESULT_ACCEPTED, mav.MAV_RESULT_IN_PROGRESS)):
                raise RuntimeError(f"AUTO_OFFBOARD_REJECTED ({msg.result})")
        if ff.offboard:
            if fs.flight.heartbeat_timestamp.receive_time_ns <= self._requested_ns:
                raise RuntimeError("AUTO_OFFBOARD_STALE_HEARTBEAT")
        elif (ff.main_mode, ff.sub_mode) != self._request_mode:
            raise RuntimeError("AUTO_OFFBOARD_MODE_CHANGED")

    def snapshot(self):
        with self._trim_lock:
            state = self.latest
            trim = dict(revision=self._trim_revision, pending=self._trim_request is not None,
                        result=self._trim_result)
            capture = dict(pending=self._unload_request is not None, result=self._unload_result)
        stamp = state.get("stamp")
        age = None if stamp is None else max(0., (time.monotonic_ns()-stamp)/1e6)
        return dict(**self.summary, **state, age_ms=age, trim=trim, capture=capture,
                    review=str(stamp) if state.get("can_start") else None,
                    cancel_pending=self.cancelled(),
                    released=self.release.is_set(), csv=self.log_result, log_warning=self.archive.warning)

    def confirm(self, confirmations, review):
        state = self.snapshot()
        if (state["phase"] != "GROUND_REVIEW" or state["released"] or self.cancelled()
                or not state["can_start"] or not isinstance(review, str) or not review.isdecimal()
                or not 0 < int(review) <= state["stamp"]
                or time.monotonic_ns()-int(review) > round(self.settings.ground_review_ms * 1e6)):
            raise ValueError("地面检查未就绪或启动确认已失效")
        if ("airborne_unload" in self.required_confirmations and
                (not isinstance(confirmations, dict) or confirmations.get("airborne_unload") is not True)):
            raise ValueError("空中母机卸力须在起飞前单独授权本次任务")
        if ("auto_unload" in self.required_confirmations and
                (not isinstance(confirmations, dict) or confirmations.get("auto_unload") is not True)):
            raise ValueError("板卡自动卸力须在起飞前单独授权本次任务")
        if (not isinstance(confirmations, dict) or set(confirmations) != self.required_confirmations
                or any(value is not True for value in confirmations.values())):
            raise ValueError("请核对母机模式、子机切换方式、航线、场地、航向、视觉恢复和遥控接管")
        parameters(SimpleNamespace(**asdict(self.settings), flight_test=True, log=self.log,
                                   heading_confirmed=confirmations["heading"],
                                   site_confirmed=confirmations["site"],
                                   vision_recovery_confirmed=confirmations["recovery"]),
                   verified_web_sign=self.verified_web_sign, web_flight=True)
        self.confirmations = frozenset(confirmations)
        self.summary["airborne_unload_authorized"] = "airborne_unload" in self.confirmations
        self.summary["auto_unload_authorized"] = "auto_unload" in self.confirmations
        self.release.set()

    def request_trim(self, body):
        """Single outstanding, expiring intent. Never operate the controller on the HTTP thread."""
        with self._trim_lock:
            state = self.latest
            if (not self.authorized or self._trim_request is not None
                    or self._unload_request is not None or self._captured
                    or set(body) != {"id", "index", "phase", "revision", "stamp", "axis", "delta"}
                    or body["id"] != self.id or type(body["revision"]) is not int
                    or body["revision"] != self._trim_revision
                    or body["index"] != state["active"] or body["phase"] != state["phase"]
                    or state["phase"] not in ("NAVIGATING", "WAIT_VISUAL_TARGET", "VISUAL_YAW",
                                              "VISUAL_COMBINED", "VISUAL_POSITION")
                    or type(body["stamp"]) is not int
                    or not 0 < body["stamp"] <= state["stamp"] <= time.monotonic_ns()
                    or time.monotonic_ns()-body["stamp"] >= round(self.settings.trim_review_ms * 1e6)):
                raise ValueError("微调已过期、正在处理或当前阶段不允许微调")
            phase = "WAIT_FINAL_ARRIVAL" if body["phase"] == "NAVIGATING" else body["phase"]
            axis = body["axis"]
            if axis in VISUAL_TRIM_AXES:
                if (phase not in ("VISUAL_YAW","VISUAL_COMBINED","VISUAL_POSITION")
                        or not self.visual_axes[VISUAL_TRIM_AXES.index(axis)]):
                    raise ValueError("该视觉轴未参与闭环")
                trim = VisualTrim(body["index"], "VISUAL_YAW", axis, body["delta"])
            else:
                trim = TargetTrim(body["index"], phase, axis, body["delta"])
            self._trim_revision += 1
            self._unload_review = None
            self._trim_request = (trim, body["stamp"])
            self._trim_result = ""

    def request_unload(self, body):
        """HTTP can queue a one-shot confirmation, never a value or a sender."""
        with self._trim_lock:
            state = self.latest
            now = time.monotonic_ns()
            if (not self.authorized or not self.unload.enabled
                    or "unload" not in self.confirmations or self._captured
                    or self._trim_request is not None or self._unload_request is not None
                    or set(body) != {"id", "index", "phase", "stamp", "review", "confirmed"}
                    or body["confirmed"] is not True or body["id"] != self.id
                    or type(body["index"]) is not int or body["index"] != len(self.plan.points)-1
                    or body["index"] != state["active"] or body["phase"] != state["phase"]
                    or state["phase"] not in ("WAIT_VISUAL_TARGET", "VISUAL_YAW", "VISUAL_COMBINED", "VISUAL_POSITION")
                    or not self._unload_review or body["review"] != self._unload_review
                    or body["review"] != state.get("unload_review")
                    or type(body["stamp"]) is not int or not 0 < body["stamp"] <= state["stamp"] <= now
                    or now-body["stamp"] >= round(self.settings.unload_review_ms * 1e6)):
                raise ValueError("夹持确认已失效或当前阶段不能卸力，请核对末点和推力反馈")
            phase = "WAIT_VISUAL_TARGET" if body["phase"] == "WAIT_VISUAL_TARGET" else "VISUAL_YAW"
            self._unload_request = (phase, body["index"], now)
            self._unload_review = None
            self._unload_result = ""

    def _unload_problem(self, nav, fs, now, *, board=False):
        if nav.terminated or nav.visual.takeover_required or self.cancelled():
            return "已退出导航或请求接管，不能开始卸力"
        if nav.visual.recovery is not None and not board:
            return "等待视觉恢复期间禁止人工确认卸力，恢复后需重新确认"
        if not self.authorized or self.awaiting_in_air or not nav.can_capture(board=board):
            return "等待末点稳定到达"
        issue = self.thrust.check(now, fs)
        if issue:
            return issue
        if self.thrust.sample.receipt_ns < nav.visual.arrived_ns:
            return "等待末点后的新推力指令"
        try:
            self.unload.target(self.thrust.sample.value)
        except ValueError:
            return "当前推力与剩余比例无法生成有效指令"
        return ""

    def _board_confirmation(self, nav, now, observation):
        """One opportunity per rising edge, only on the scheduled owner tick."""
        if not self.authorized or "auto_unload" not in self.confirmations or nav.visual.takeover_required:
            self.auto_unload_state = "BLOCKED"
            return None
        if self.awaiting_in_air or not nav.can_capture(board=True):
            self._board_floor_ns = now
            self.auto_unload_state = "WAIT_FINAL"
            return None
        signal = observation.power_at(now) if observation is not None else None
        if signal is None:
            self.auto_unload_state = "WAIT_SIGNAL"
            return None
        floor = max(nav.visual.arrived_ns, self._board_floor_ns)
        if nav.visual.phase == "WAIT_VISUAL_TARGET":
            floor = max(floor, nav.final_arrival.qualified_ns)
        if signal.low_ns is None or signal.low_ns <= floor:
            self.auto_unload_state = "WAIT_FALSE"
            return None
        if not signal.value:
            self.auto_unload_state = "WAIT_TRUE"
            return None
        if signal.high_ns < self.unload.auto_hold_ns:
            self.auto_unload_state = "TIMING"
            return None
        if self._board_attempt == signal.high_since_ns:
            self.auto_unload_state = "REJECTED"
            return None
        self._board_attempt = signal.high_since_ns
        # A persistent high must not revive an expired or rejected request.
        if now - (signal.high_since_ns + self.unload.auto_hold_ns) > self.settings.unload_request_ns:
            self.auto_unload_state = "REJECTED"
            with self._trim_lock:
                self._unload_result = "板卡卸力请求已过期，请核对夹持状态"
            return None
        return nav.visual.phase, nav.sequence.active_index, signal.receipt_ns

    def update_navigation(self, nav, fs, ff, now, update, observation=None):
        """Serialize the one-way handoff with cancel and trim, on the worker only."""
        with self._switch_lock:
            if self.cancelled() and ff.offboard:
                nav.visual.request_takeover(now)
            if self.thrust is None or self._captured or now < nav.streamer.next_send_ns:
                return update()
            automatic = (self._board_confirmation(nav, now, observation)
                         if self.unload_mode == "auto" else None)
            if self._unload_request is None and automatic is None:
                return update()
            with self._trim_lock:
                board = self._unload_request is None
                phase, index, confirmed = self._unload_request or automatic
                self._unload_request = None
                problem = self._unload_problem(nav, fs, now, board=board)
                if self._trim_request is not None:
                    problem = "正在处理微调"
                request = None
                if (not problem and ff.offboard is True and phase == nav.visual.phase
                        and 0 <= now-confirmed <= self.settings.unload_request_ns):
                    sample = self.thrust.sample
                    request = CaptureRequest(phase, index, confirmed, sample.receipt_ns, sample.value,
                                             self.unload, "board" if board else "manual")
                sent = update(capture=request)
                self._captured = nav.unload is not None
                if self.unload_mode == "auto" and self._captured:
                    self.auto_unload_state = "CAPTURED" if board else "MANUAL"
                elif automatic is not None:
                    self.auto_unload_state = "REJECTED"
                if not self._captured:
                    self._unload_result = "未开始卸力 · " + (problem or "确认过期或控制状态已变化")
                else:
                    self._unload_review = None
                    self._unload_result = ""
                return sent

    def take_trim(self, nav, feedback, now):
        if self._trim_request is None or now < nav.streamer.next_send_ns:
            return None
        with self._trim_lock:
            trim, stamp = self._trim_request
            if (self.authorized and feedback.offboard is True and nav.entry is not None
                    and nav.takeover_pose is None and nav.visual.phase == trim.phase
                    and nav.sequence.active_index == trim.index and 0 <= now-stamp < round(self.settings.trim_review_ms * 1e6)):
                return trim
            self._trim_request = None
            self._trim_result = "微调已失效，目标未变"
            return None

    def finish_trim(self, applied):
        with self._trim_lock:
            if self._trim_request is not None:
                trim, _ = self._trim_request
                self._trim_request = None
                unit = "°" if trim.axis.endswith("yaw") else " mm" if isinstance(trim,VisualTrim) else " m"
                self._trim_result = (f"P{trim.index+1} · {trim.axis.upper()} {trim.delta:+g}{unit} 已应用"
                                     if applied else "微调未应用")

    def _publish(self, now, phase, leader, follower, ls, fs, lf, ff, obs, *, active=-1, **extra):
        # No mutable state managers or navigator objects escape the control thread.
        issue = obs.position_rejection(now, self.settings.vision_age_ms, self.settings.tag_id)
        power = obs.power_at(now)
        self.latest = dict(phase=phase, active=active, stamp=now,
                           child_power_off=power.value if power else None,
                           child_power_off_ms=power.high_ns/1e6 if power else None,
                           auto_unload_state=self.auto_unload_state,
                           tag_xyz_mm=None if issue else obs.sample.tag_xyz_mm, tag_xyz_reason=issue,
                           xyz_status=self.position_alignment.snapshot() if self.position_alignment else None,
                           leader=_aircraft(now, leader, ls, lf),
                           follower=_aircraft(now, follower, fs, ff),
                           lift_m=None if self.ground_z is None else follower.position_m.z-self.ground_z,
                           awaiting_in_air=self.awaiting_in_air,
                           sse=obs.connected, tag_reason=obs.yaw_rejection(
                               now, self.settings.vision_age_ms, self.settings.tag_id),
                           tag_age_ms=obs.rx_age_at_ms(now), tag_backlog_ms=obs.backlog_ms,
                           tag_capture_age_ms=obs.age_at_ms(now), tag_gap_ms=obs.receipt_gap_ms,
                           raw_error_deg=obs.sample.yaw_error_deg if obs.sample else None, **extra)
        self.last_publish = now
        self.archive.observe(self.latest)

    def review_ground(self, world, fleet, monitor, guard, prepared, vision):
        """Observe only. Recheck ground evidence after the operator's release."""
        runner.check_trial_endpoints(self.plan, prepared[0][0], prepared[1][0], guard)
        while not self.cancelled():
            packets = fleet.poll(timeout=.005)
            world.update_many(packets)
            if self.thrust is not None:
                self.thrust.receive(packets)
            obs = vision.observation()
            now = time.monotonic_ns()
            (leader, ls, lf, _), (follower, fs, ff, _) = runner.read_pair(
                world, fleet, self.plan, monitor, now, self.settings.position_age_ms, self.settings.yaw_age_ms)
            if not all(runner.leader_reference_ready(fb, on_ground=True) for fb in (lf, ff)):
                raise RuntimeError("GROUND_STATE_LOST")
            ready = (obs.connected and hover_mode_allowed(ff, allow_takeoff=self.settings.leader_on_ground)
                     and (self.settings.leader_on_ground or lf.main_mode == 3))
            if self.release.is_set():
                if not ready or not self.authorized:
                    raise RuntimeError("GROUND_REVIEW_INVALID")
                runner.check_trial_endpoints(self.plan, leader, follower, guard)
                self.ground_z = follower.position_m.z
                return
            if now - self.last_publish >= 100_000_000 or self.latest.get("can_start") != ready:
                self._publish(now, "GROUND_REVIEW", leader, follower, ls, fs, lf, ff, obs,
                              can_start=ready, unload_issue=self.thrust.check(now, fs) if self.thrust else None)
        raise RuntimeError("GROUND_CANCELLED")

    def entry_feedback(self, fs, ff, now):
        """Interpret TAKEOFF only for this follower after ground review.

        PX4 can keep publishing landed_state=TAKEOFF for the entire hover.
        Do not change the shared telemetry decoder or the leader's evidence.
        """
        flight = fs.flight
        self.awaiting_in_air = False
        self.takeoff_height_ok = True
        in_takeoff = is_auto_takeoff(ff)
        if not in_takeoff and not (ff.offboard and self.takeoff_height_reached):
            self.takeoff_landed_ns = None
            self.takeoff_height_reached = False
            return ff
        if self.ground_z is None:
            raise RuntimeError("Missing reviewed takeoff ground reference")
        if not (ff.armed is True and ff.heartbeat_fresh and ff.landed_state_fresh):
            self.takeoff_landed_ns = None
            self.takeoff_height_reached = False
            return ff
        lift = fs.world.position.z - self.ground_z
        at_height = (self.settings.takeoff_height_m - self.settings.takeoff_tolerance_m <= lift
                     <= self.settings.takeoff_height_m + self.settings.takeoff_tolerance_m)
        self.takeoff_height_ok = at_height
        if in_takeoff:
            self.takeoff_landed_ns = None
            if flight.landed_state not in (mav.MAV_LANDED_STATE_TAKEOFF, mav.MAV_LANDED_STATE_IN_AIR):
                self.takeoff_height_reached = False
                return ff
            self.takeoff_height_reached |= at_height
            if (flight.landed_state == mav.MAV_LANDED_STATE_TAKEOFF
                    and self.takeoff_height_reached and lift > 0):
                self.takeoff_landed_ns = flight.landed_timestamp.receive_time_ns
                return replace(ff, airborne=True)
            return ff

        # The first Offboard heartbeat can precede EXTENDED_SYS_STATE.
        # Only bridge the exact preceding sample for a bounded measured hold.
        # A new TAKEOFF report in Offboard is never accepted.
        if (at_height and self.takeoff_landed_ns is not None
                and flight.landed_state == mav.MAV_LANDED_STATE_TAKEOFF
                and self.takeoff_landed_ns == flight.landed_timestamp.receive_time_ns
                and self.takeoff_landed_ns <= flight.heartbeat_timestamp.receive_time_ns
                and flight.landed_timestamp.is_fresh(self.settings.handover_max_age_ms, now)):
            self.awaiting_in_air = True
            return replace(ff, airborne=True)
        self.takeoff_landed_ns = None
        return ff

    @staticmethod
    def _hover_pair(entry):
        if entry is None:
            return None
        return {role: dict(ready=h.stable, stable_s=h.stable_time_s, reason=h.last_rejection)
                for role, h in (("leader", entry.leader_hover), ("follower", entry.follower_hover))}

    def report_hover(self, now, deadline, leader, follower, ls, fs, lf, ff, hover, obs, *, entry=None):
        if self.latest["phase"] != "HOVER_CHECK" or now-self.last_publish >= 100_000_000:
            pair = self._hover_pair(entry)
            self._publish(now, "HOVER_CHECK", leader, follower, ls, fs, lf, ff, obs,
                          remaining_s=max(0, deadline-now/1e9), hover_pair=pair,
                          entry_yaw_limit_ms=self.entry_yaw_limit_ms,
                          stable_s=min(h["stable_s"] for h in pair.values()) if pair else hover.stable_time_s,
                          reason=None if pair else hover.last_rejection)

    def command(self, nav, ls, fs, ff, now):
        if self.cancelled():
            if not ff.offboard:
                return OperatorCommand.STOP if nav.entry is None else None
            nav.visual.request_takeover(now)
            return None
        # Request at most one transition per scheduled send. The navigator
        # still requires a post-HOLD measurement and checks arrival itself.
        if (self.awaiting_in_air or nav.entry is None or nav.sequence.next_stage is None or nav.takeover_pose is not None
                or now < nav.streamer.next_send_ns):
            return None
        pair = tuple(stamp.receive_time_ns for s in (ls, fs)
                     for stamp in (s.world.timestamp, s.attitude.euler_timestamp))
        if self.last_advance and any(t <= old for t, old in zip(pair, self.last_advance)):
            return None
        self.last_advance = pair
        return OperatorCommand.NEXT

    def report_navigation(self, now, leader, follower, ls, fs, lf, ff, nav, obs, *, entry=None, hover=None):
        index = nav.sequence.active_index
        phase = display_phase(nav)
        if phase == "HOLD" and index >= 0:
            phase = nav.visual.phase if nav.visual.phase != "WAIT_FINAL_ARRIVAL" else "NAVIGATING"
        if phase == "VISUAL_YAW" and self.position_alignment is not None:
            phase = "VISUAL_COMBINED" if self.yaw_enabled else "VISUAL_POSITION"
        unloading = nav.unload is not None
        if unloading and not nav.terminated:
            phase = nav.unload.phase
        if (now-self.last_publish < 50_000_000 and not nav.terminated and self._trim_request is None
                and self.latest["active"] == index and self.latest["phase"] == phase):
            return
        if index > len(self.completed):
            self.completed += (self.latest["target"],)
        status = RelativeStatus.capture(nav, follower)
        remaining = status.takeover_remaining_s
        issue = None
        if self.thrust is not None and not unloading:
            issue = self._unload_problem(nav, fs, now)
            with self._trim_lock:
                if issue or self._trim_request or self._unload_request:
                    self._unload_review = None
                elif not self._unload_review or phase != self.latest["phase"]:
                    self._unload_review = uuid4().hex
        if unloading:
            if nav.unload.interrupted:
                remaining = nav.visual.remaining_ns(now)/1e9
            elif phase == "UNLOADING":
                remaining = (nav.unload.duration_ns-nav.unload.elapsed_ns)/1e9
        completed = self.completed
        if unloading:
            # Freeze the final route for the 3D view without describing it as an active TX.
            completed += (_pose(nav.target, nav.target_yaw),)
        # HOVER_RECHECK hides the switch prompt, not the running deadline.
        if nav.fsm.phase.value == "WAIT_OFFBOARD":
            remaining = max(0., nav.fsm.mode_timeout_s - (now/1e9-nav.fsm.phase_started_s))
            if self._deadline_ns is not None:
                remaining = max(0., (self._deadline_ns-now)/1e9)
        if phase == "WAIT_VISUAL_TARGET" and nav.visual.wait_ns is not None:
            remaining = max(0., (nav.visual.arrived_ns+nav.visual.wait_ns-now)/1e9)
        if phase in ("VISUAL_YAW", "VISUAL_COMBINED", "VISUAL_POSITION") and nav.visual.duration_ns is not None:
            remaining = nav.visual.duration_remaining_ns(now)/1e9
        target = _pose(nav.target, nav.target_yaw) if nav.target and not unloading else None
        recovery = nav.visual.recovery.snapshot(now) if phase == "WAIT_VISUAL_RECOVERY" else None
        if recovery is not None:
            recovery["goal"] = target
        gate = nav.final_arrival if nav.checking_final_arrival else nav.mission.intermediate_gate
        arrival = None
        if index >= 0 and phase in ("NAVIGATING", "WAIT_VISUAL_TARGET", "WAIT_VISUAL_RECOVERY"):
            arrival = dict(reason=gate.reason if gate else ("STABLE" if nav.within else "OUTSIDE_TOLERANCE"),
                           stable_s=nav.mission.arrival_s, speed=gate.speed_mps if gate else None,
                           rate=gate.yaw_rate_deg_s if gate else None)
            if gate and gate.yaw_limits:
                arrival["yaw_gap_ms"] = gate.yaw_gap_ms
        self._publish(now, phase, leader, follower, ls, fs, lf, ff, obs,
                      offboard_requested=self._requested_ns is not None,
                      hover_pair=self._hover_pair(entry) if nav.entry is None else None,
                      entry_yaw_limit_ms=self.entry_yaw_limit_ms if nav.entry is None else None,
                      visual_targets=(*(self.position_alignment.config["target_mm"]
                                       if self.position_alignment else (None,)*3), nav.visual.yaw_target_deg),
                      arrival=arrival, offsets=nav.mission.trim, recovery=recovery,
                      active=index, completed=completed, remaining_s=remaining,
                      target=target,
                      reference=_pose(nav.reference, nav.reference_yaw) if nav.reference and not unloading else None,
                      unload_review=self._unload_review, unload_issue=issue,
                      unload_status=nav.unload.snapshot() if unloading else None,
                      thrust_sample=(self.thrust.sample.value if self.thrust and not issue
                                     and not unloading and self.thrust.sample else None),
                      stable_s=nav.final_arrival.stable_s,
                      reason=(hover.last_rejection if phase == "HOVER_RECHECK" and hover else nav.visual.reason),
                      takeover_detail=nav.visual.takeover_detail,
                      vision=None if unloading else asdict(status))

    def open_log(self):
        from scripts.relative_flight_log import RelativeFlightLog
        plan = {k: v for k, v in self.summary.items() if k != "log"}
        try:
            log = self.archive.start(plan, time.monotonic_ns(), RelativeFlightLog)
        except Exception as exc:
            self.archive.warning = f"飞行日志创建失败，任务未开始，{exc}"
            raise
        self.summary["log"] = self.log.relative_to(self.archive.root.parent).as_posix()
        return log

    def log_closed(self, log):
        self.log_result = dict(written=log.written, dropped=log.dropped, error=bool(log.error),
                               error_detail=log.error)

    def handover_verified(self, name):
        return any(item.name == name and item.verified is True and
                   (item.source == "manual" or runner.HANDOVER_VERIFIED.get(name) is True)
                   for item in self.plan.handovers)

    def execute(self):
        """Called once on the worker, after explicit ground-connection consent."""
        fleet, world = self.plan.managers(runner)
        pair = (self.plan.leader_vehicle_id, self.plan.follower_vehicle_id)
        config = json.loads(self.plan.network_json)
        if set(fleet.vehicle_names) != set(pair):
            raise ValueError("实机通信列表与锁定机组不一致")
        for link in config["vehicles"]:
            name = link["name"]
            client = fleet.get_client(name)
            if ((client.target_system_id, client.target_component_id) != (link["sys_id"], link["comp_id"])
                    or client.remote_address != (link["ip"], link["remote_port"])
                    or client.local_address != (config["ground_ip"], link["local_port"])):
                raise ValueError(f"{name} 的通信身份与锁定方案不一致")
        if world.world_frame != self.plan.frame_id or not all(world.has_calibration(n) for n in pair):
            raise ValueError("实机缺少 WORLD_FLU 标定")
        limits = runner.make_reference_limits(self.settings, web=True)
        # Use the existing parameter validator. Ground review separately
        # requires a live, one-use operator confirmation before flight.
        params = parameters(SimpleNamespace(**asdict(self.settings), flight_test=False), web_flight=True)
        error = None
        try:
            reason = runner._run_session(fleet, world, self.plan, runner.RelativeCoordinateValidator(),
                                         self.settings, limits, params, web_session=self)
            return reason
        except BaseException as exc:
            error = type(exc).__name__
            reason = str(exc) or error
            raise
        finally:
            # The runner has stopped setpoints and drained the CSV. A storage
            # failure must never replace the actual navigation exit reason.
            try:
                self.archive.finish(world=world, now=self.stopped_ns or time.monotonic_ns(),
                                    reason=reason, error=error, request=self.stop_request,
                                    latest=self.latest, csv=self.log_result)
            except Exception as exc:
                self.archive.warning = f"退出摘要写入失败，{exc}"
