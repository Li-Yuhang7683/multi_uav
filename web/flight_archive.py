"""Local WebUI mission archives. Only the worker holding flight_lock rotates them."""
from collections import deque
from dataclasses import asdict
from datetime import datetime, timedelta
from functools import cached_property
import json
import math
from pathlib import Path
import re
from tempfile import NamedTemporaryFile

from controller.flight_feedback import read_flight_feedback


KEEP = 5
SCHEMA = "multi-uav.web-flight.v1"
FOLDER = re.compile(r"[0-9]{8}_[0-9]{6}_([0-9a-f]{32})")
SUMMARY = "summary.json"
CSV = "telemetry.csv"
MESSAGES = {
    "MODE_EXIT": "子机已退出 Offboard。仅凭模式反馈无法确定切换来源。",
    "OPERATOR_STOP": "收到结束请求，已停止预发送。",
    "GROUND_CANCELLED": "收到结束请求，已取消悬停等待。",
    "Follower hover timeout": "子机悬停判稳超时。",
    "Dual Position hover timeout": "双机 Position 悬停判稳超时。",
    "Ground leader must remain disarmed and on ground": "母机未满足地面上锁条件。",
    "Ground leader state invalid": "母机地面状态或上锁反馈不符合要求。",
    "Leader must stay in Position before entry": "接管前母机未保持 Position。",
    "Leader Position feedback lost": "母机空中 Position 状态或反馈不符合要求。",
    "Unexpected follower mode before entry": "接管前子机模式异常。",
    "UNEXPECTED_OFFBOARD": "子机提前进入 Offboard。",
    "UNEXPECTED_MODE": "子机飞行模式不符合当前阶段要求。",
    "FLIGHT_FEEDBACK_INVALID": "子机飞行状态反馈无效。",
    "FOLLOWER_SAMPLE_TIME_INVALID": "子机位置采样时间异常。",
    "PRESTREAM_TIMEOUT": "预发送超时。",
    "PRESTREAM_LOST": "等待切换时预发送不再满足要求。",
    "OFFBOARD_MODE_TIMEOUT": "等待子机切换到 Offboard 超时。",
    "AUTO_OFFBOARD_TIMEOUT": "自动切换后未按时收到 Offboard 确认。",
    "AUTO_OFFBOARD_SEND_FAILED": "自动切换请求发送失败。",
    "AUTO_OFFBOARD_REJECTED": "飞控拒绝自动切换请求。",
    "AUTO_OFFBOARD_MODE_CHANGED": "等待自动切换时子机模式改变。",
    "AUTO_OFFBOARD_HOVER_LOST": "等待自动切换时悬停条件失效。",
    "AUTO_OFFBOARD_WINDOW_INVALID": "自动切换窗口或预发送条件失效。",
    "AUTO_OFFBOARD_STALE_HEARTBEAT": "自动切换确认心跳过期。",
    "AUTO_OFFBOARD_NOT_AUTHORIZED": "自动切换授权或子机身份核对失败。",
    "HANDOVER_HOVER_LOST": "切换时悬停复检未通过。",
    "VISUAL_TAKEOVER_TIMEOUT": "等待人工接管超时。",
    "OPERATOR_TAKEOVER": "收到接管请求。",
    "UNLOAD_DISARMED": "卸力阶段收到子机已上锁反馈，已停止发送。",
    "UNLOAD_TAKEOVER_TIMEOUT": "卸力中断，人工接管等待超时。",
    "UNLOAD_RELATIVE_DISPLACEMENT": "夹持后子机相对母机的位移超限，已冻结推力指令。",
    "VISION_WAIT_TIMEOUT_TAKEOVER": "等待有效 Tag 超时。",
    "VISION_LOST_TAKEOVER": "视觉闭环中目标数据失效。",
    "TRIAL_DURATION_TAKEOVER": "视觉闭环已达到设定时长。",
    "POSITION_TRACKING_DEVIATION_TAKEOVER": "子机位置跟踪偏差超限。",
    "VISION_CALCULATION_INVALID_TAKEOVER": "视觉补偿计算异常。",
    "YAW_SATURATION_TAKEOVER": "视觉 Yaw 补偿限幅后误差未收敛。",
    "XYZ_SATURATION_TAKEOVER": "视觉位置补偿达到限幅。",
    "RESET_POSITION_EXCEEDS_10CM": "估计器重置前后三维位置变化超过 10 cm。",
    "RESET_YAW_DISCONTINUITY": "估计器重置前后航向变化超过门限。",
    "RESET_POSITION_EXCEEDS_LIMIT": "估计器重置前后三维位置变化超过门限。",
    "RESET_ODOMETRY_MISSING": "缺少重置前的里程计样本。",
    "RESET_ODOMETRY_INVALID": "重置前后的里程计坐标系、位置或姿态无效。",
    "RESET_ODOMETRY_STALE": "重置前后里程计时间异常或间隔过长。",
}


def _finite(value):
    # Missing/stale sensor timestamps may have infinite ages.
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: _finite(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [_finite(v) for v in value]
    return value


def _write(folder, record):
    out = NamedTemporaryFile("w", dir=folder, encoding="utf-8", delete=False)
    temp = Path(out.name)
    try:
        with out:
            json.dump(_finite(record), out, ensure_ascii=False, allow_nan=False, indent=2)
            out.write("\n")
        temp.replace(folder / SUMMARY)
    finally:
        temp.unlink(missing_ok=True)


def _entries(root):
    if root.is_symlink():
        raise ValueError("飞行日志目录不能是符号链接")
    if not root.exists():
        return []
    entries = []
    for folder in root.iterdir():
        match = FOLDER.fullmatch(folder.name)
        path = folder / SUMMARY
        if (not match or folder.is_symlink() or not folder.is_dir() or (folder / CSV).is_symlink()
                or path.is_symlink() or not path.is_file()):
            continue
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if (isinstance(data, dict) and data.get("schema") == SCHEMA
                and data.get("id") == match[1] and type(data.get("sequence")) is int
                and data["sequence"] > 0 and data.get("telemetry") == CSV
                and isinstance(data.get("started_at"), str) and isinstance(data.get("name"), str)
                and data.get("status") in ("OPEN", "CLOSED")):
            entries.append((folder, data))
    return sorted(entries, key=lambda item: item[1]["sequence"], reverse=True)


def history(log_dir):
    """Small idle-only API payload. Never open telemetry files or accept client paths."""
    keys = ("name", "started_at", "elapsed_s", "status", "last_phase", "waypoint", "exit_reason",
            "exit_message", "takeover_reason", "takeover_message", "takeover_detail",
            "stop_request", "exit_mode", "csv", "warning")
    try:
        return [dict(folder=p.name, **{k: data.get(k) for k in keys})
                for p, data in _entries(Path(log_dir) / "flights")[:KEEP]]
    except (OSError, ValueError):
        return None


def _feedback(world, name, now, settings):
    state = world.get_state(name)
    ff = read_flight_feedback(state, now, heartbeat_timeout_ms=settings.get("heartbeat_timeout_ms", 3000),
                              landed_timeout_ms=settings.get("landed_timeout_ms", 3000))
    return dict(mode=ff.mode_name, main_mode=ff.main_mode, sub_mode=ff.sub_mode,
                armed=ff.armed, airborne=ff.airborne, heartbeat_fresh=ff.heartbeat_fresh,
                landed_state_fresh=ff.landed_state_fresh,
                position_ms=state.world.timestamp.age_ms(now),
                yaw_ms=state.attitude.euler_timestamp.age_ms(now))


class FlightArchive:
    def __init__(self, log_dir, session_id):
        self.root = Path(log_dir) / "flights"
        self.id = session_id
        self.record = None
        self.warning = None
        self.events = deque(maxlen=512)

    @cached_property
    def folder(self):
        # Resolve the planned path at flight confirmation, not at telemetry connection.
        return self.root / f"{datetime.now():%Y%m%d_%H%M%S}_{self.id}"

    @property
    def csv(self):
        return self.folder / CSV

    def start(self, plan, now, writer):
        self.started = datetime.now().astimezone()
        self.origin = now
        self.root.mkdir(parents=True, exist_ok=True)
        previous = _entries(self.root)
        sequence = previous[0][1]["sequence"] + 1 if previous else 1
        data = dict(schema=SCHEMA, id=self.id, sequence=sequence, status="OPEN", telemetry=CSV,
                    started_at=self.started.isoformat(timespec="milliseconds"), name=plan["name"],
                    plan=plan, exit_reason=None, exit_message="未记录结束事件，退出原因未知。")
        self.folder.mkdir()
        log = None
        try:
            log = writer(self.csv)
            _write(self.folder, data)
        except BaseException:
            if log is not None:
                log.close()
            (self.folder / CSV).unlink(missing_ok=True)
            self.folder.rmdir()
            raise
        self.record = data
        # Commit the new pair first. Never prune loose CSVs or recurse into other files.
        for folder, _ in previous[KEEP-1:]:
            try:
                for name in (CSV, SUMMARY):
                    (folder / name).unlink(missing_ok=True)
                if not any(folder.iterdir()):
                    folder.rmdir()
            except OSError as exc:
                self.warning = f"旧日志清理失败，{exc}"
                data["warning"] = self.warning
        return log

    def observe(self, state):
        """Bounded in-memory transitions only. No I/O on the navigation loop."""
        if self.record is None:
            return
        phase = state["phase"]
        point = state["active"] + 1 if state["active"] >= 0 else None
        if phase != "ABORTED":
            self.record.update(last_phase=phase, waypoint=point)
        if phase in ("TAKEOVER_HOLD", "UNLOAD_TAKEOVER") and "takeover_reason" not in self.record:
            reason = state.get("reason")
            self.record.update(takeover_reason=reason, takeover_message=MESSAGES.get(reason),
                               takeover_detail=state.get("takeover_detail"))
        event = dict(phase=phase, waypoint=point, leader=state["leader"]["mode"],
                     follower=state["follower"]["mode"], leader_armed=state["leader"]["armed"],
                     follower_armed=state["follower"]["armed"],
                     offboard_requested=state.get("offboard_requested", False))
        if phase == "WAIT_VISUAL_RECOVERY":
            event["vision_interruption"] = state.get("takeover_detail")
        if state.get("unload_status"):
            event["unload_source"] = state["unload_status"]["source"]
        if not self.events or self.events[-1]["state"] != event:
            self.events.append(dict(elapsed_s=round((state["stamp"]-self.origin)/1e9, 3), state=event))

    def finish(self, *, world, now, reason, error, request, latest, csv):
        if self.record is None:
            return
        code = reason.removeprefix("Relative session ended: ")
        message = MESSAGES.get(code.split(" (")[0], code)
        if "POSITION_STALE" in code:
            message = "位置反馈超时。"
        elif "YAW_STALE" in code:
            message = "航向反馈超时。"
        data = self.record
        review = getattr(world, "reset_review", None)
        if review is not None:
            data["reset_event_count"] = review.count
            data["reset_events"] = [
                dict(asdict(event), continued=event.continued,
                     elapsed_s=round((event.receive_ns-self.origin)/1e9, 6))
                for event in review.events
            ]
            name, _, reason_code = code.partition(": ")
            if reason_code.startswith("RESET_") and reason_code in MESSAGES:
                message = name + " " + MESSAGES[reason_code]
                if reason_code == "RESET_POSITION_EXCEEDS_LIMIT":
                    message = f"{name} 估计器重置前后三维位置变化超过 {review.position_m:g} m。"
                elif reason_code == "RESET_YAW_DISCONTINUITY":
                    message = f"{name} 估计器重置前后航向变化超过 {review.yaw_deg:g}°。"
        # Anchor the stop at the last poll, excluding receiver and CSV cleanup.
        elapsed = (now-self.origin)/1e9
        ended = self.started + timedelta(seconds=elapsed)
        data.update(status="CLOSED", ended_at=ended.isoformat(timespec="milliseconds"),
                    elapsed_s=round(elapsed, 3), exit_reason=code, exit_message=message,
                    original_reason=reason, exception_type=error, stop_request=request,
                    csv=csv, last_snapshot=latest, transitions=list(self.events))
        data["exit_feedback"] = {}
        for role, link in data["plan"]["pair"].items():
            try:
                data["exit_feedback"][role] = _feedback(world, link["name"], now,
                                                         data["plan"].get("settings", {}))
            except Exception as exc:
                data["exit_feedback"][role] = dict(unavailable=str(exc))
        data["exit_mode"] = data["exit_feedback"].get("follower", {}).get("mode")
        _write(self.folder, data)
