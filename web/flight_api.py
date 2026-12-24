"""Loopback-only flight API. Mounted only after operator opt-in at server start."""
import asyncio
from copy import deepcopy
import hmac
from threading import Thread
from uuid import uuid4

from fastapi import Depends, HTTPException, Request, Response

from web.flight_session import LEADER_MODES, OFFBOARD_MODES, UNLOAD_MODES, FlightRun, saved_route
from web.flight_archive import history
from web.flight_handover import HandoverRegistry
from web.flight_pair import verified_airframes
from web.flight_tuning import (FINAL_YAW_KEYS, HOVER_YAW_KEYS, LEGACY_TUNING_KEYS,
                               FlightTuning, flight_defaults, flight_tuning)
from web.vision_preview import VisionPreview
from web.workbench_profile import ROOT, DEFAULT_PAIR


class FlightService:
    """Commands are serialized on the ASGI loop. One worker owns one mission."""
    def __init__(self, workbench, log_dir=ROOT / "logs", *, receiver_factory):
        self.workbench = workbench
        self.log_dir = log_dir
        self.flight_logs = history(log_dir)
        self.run = self.thread = None
        self.generation = uuid4().hex
        self.closing = False
        self.airframes = verified_airframes()
        self.handovers = HandoverRegistry(workbench.library)
        self.preview = VisionPreview(receiver_factory)

    @property
    def busy(self):
        return self.thread is not None and self.thread.is_alive()

    def status(self):
        busy = self.busy
        return dict(enabled=True, busy=busy, generation=self.generation, leader_modes=LEADER_MODES,
                    offboard_modes=OFFBOARD_MODES, unload_modes=UNLOAD_MODES,
                    vision_preview=None if busy else self.preview.snapshot(),
                    flight_logs=None if busy else self.flight_logs,
                    handover=None if busy else self.handovers.snapshot(
                        self.workbench.edit_base(), self.workbench.profile),
                    airframes=None if busy else self.airframes,
                    defaults=None if busy else flight_defaults(),
                    session=self.run.snapshot() if self.run else None)

    def _worker(self, run):
        try:
            with self.workbench.library.flight_lock():
                self.handovers.check_current()
                reason = run.execute()
            phase = "ENDED"
        except Exception as exc:
            reason = str(exc) or type(exc).__name__
            phase = "ENDED" if reason == "GROUND_CANCELLED" else "FAULT"
        run.latest = dict(run.latest, phase=phase, reason=reason, remaining_s=None, can_start=False)
        run.finish_trim(False)
        self.flight_logs = history(self.log_dir)

    def _check_base(self, base):
        w = self.workbench
        if (w.warning or w.profile != w.library.profile
                or w.edit_base() != base or not base["version"]):
            raise ValueError("请保存方案并重新核对当前版本")

    def command(self, action, body):
        if self.closing:
            raise ValueError("服务正在关闭")
        if action in ("vision-start", "vision-stop"):
            if self.busy:
                raise ValueError("地面遥测或飞行任务已占用视觉板卡")
            saved = self.workbench.profile
            tuning = (flight_tuning(saved["flight_tuning"]) if saved and "flight_tuning" in saved
                      else FlightTuning())
            self.preview.command(action, body, tuning=tuning)
            return self.status()
        if action == "handover":
            if (self.busy or self.preview.active
                    or set(body) != {"base", "generation", "revision", "name", "verified", "confirmed"}
                    or body["generation"] != self.generation or body["revision"] != self.handovers.revision
                    or body["confirmed"] is not True):
                raise ValueError("请在断开设备后重新核对接管验证状态并明确确认")
            self._check_base(body["base"])
            self.handovers.update(body["name"], body["verified"])
            return self.status()
        if action == "configure":
            keys = {"base", "generation", "points", "hover"}
            if (self.busy or set(body) not in (keys, keys | {"xyz"}, keys | {"xyz", "unload"},
                                               keys | {"xyz", "unload", "tuning"})
                    or body["generation"] != self.generation):
                raise ValueError("实机会话期间不能保存，或方案已经更新")
            self._check_base(body["base"])
            if (not isinstance(body["points"], list) or
                    any(not isinstance(p, dict) or "arrival" not in p for p in body["points"])):
                raise ValueError("请逐点明确实机判稳门限")
            if (HOVER_YAW_KEYS <= self.workbench.profile.get("flight_hover", {}).keys()
                    and isinstance(body["hover"], dict) and not HOVER_YAW_KEYS <= body["hover"].keys()):
                raise ValueError("悬停与切换航向参数缺失，请刷新页面后重试")
            profile = dict(self.workbench.profile, points=body["points"], flight_hover=body["hover"])
            if "tuning" in body:
                if (FINAL_YAW_KEYS <= profile.get("flight_tuning", {}).keys()
                        and isinstance(body["tuning"], dict) and not FINAL_YAW_KEYS <= body["tuning"].keys()):
                    raise ValueError("末点航向判稳参数缺失，请刷新页面后重试")
                if ("setpoint_hz" in profile.get("flight_tuning", {}) and
                        isinstance(body["tuning"], dict) and body["tuning"].keys() == LEGACY_TUNING_KEYS):
                    raise ValueError("实机导航参数缺失，请刷新页面后重试")
                profile["flight_tuning"] = body["tuning"]
            elif "flight_tuning" in profile:
                raise ValueError("请刷新页面并核对实机视觉和反馈门限")
            if "unload" in body:
                if ("auto_hold_ms" in profile.get("flight_unload", {}) and
                        (not isinstance(body["unload"], dict) or "auto_hold_ms" not in body["unload"])):
                    raise ValueError("板卡连续确认时长缺失，请刷新页面后重试")
                profile["flight_unload"] = body["unload"]
            elif "flight_unload" in profile:
                raise ValueError("请刷新页面并核对抓取卸力设置")
            if "xyz" in body:
                if ("limit_wait" in profile.get("flight_xyz", {}) and
                        (not isinstance(body["xyz"], dict) or "limit_wait" not in body["xyz"])):
                    raise ValueError("请刷新页面并核对实机视觉时限开关")
                if ("wait_s" in profile.get("flight_xyz", {}) and
                        (not isinstance(body["xyz"], dict) or "wait_s" not in body["xyz"])):
                    raise ValueError("请刷新页面并核对实机视觉时限")
                if ("max_offset_mm" in profile.get("flight_xyz", {}) and
                        (not isinstance(body["xyz"], dict) or "max_offset_mm" not in body["xyz"])):
                    raise ValueError("请刷新页面并核对最大累计补偿和视觉误差门限")
                profile["flight_xyz"] = body["xyz"]
            elif "flight_xyz" in profile:
                raise ValueError("请刷新页面并核对末点视觉设置")
            saved_route(profile)
            self.workbench.action("save", dict(base=body["base"], revision=body["base"]["revision"],
                                               profile=profile))
            return self.workbench.snapshot()
        if action == "connect":
            if self.preview.active:
                raise ValueError("请先断开独立视觉预览，等待板卡连接释放")
            keys = {"base", "generation", "ground"}
            # Legacy clients can only request ground mode. An airborne request
            # must pin both displayed IDs, and still starts with disarmed review.
            paired = keys | {"pair"}
            modes = paired | {"leader_mode"}
            fields = set(body) - {"sources", "handover_revision"}
            full = modes | {"offboard_mode"}
            if (self.busy or fields not in (keys, paired, modes, full, full | {"unload_mode"})
                    or body.get("sources", {}) != {}
                    or body["generation"] != self.generation or body["ground"] is not True):
                raise ValueError("连接请求已失效或已有实机会话")
            self._check_base(body["base"])
            profile = self.workbench.library.profile
            self.handovers.check_current()
            plan = saved_route(profile, self.handovers.records)
            if body.get("pair", list(DEFAULT_PAIR)) != [plan.leader_vehicle_id, plan.follower_vehicle_id]:
                raise ValueError("页面显示的母机和子机与已保存方案不一致，请刷新核对")
            plan.require_handovers()
            if ("handover_revision" in body or any(h.source == "manual" for h in plan.handovers)):
                if "pair" not in body or body.get("handover_revision") != self.handovers.revision:
                    raise ValueError("接管验证记录已更新，请重新核对两机状态")
            self.run = FlightRun(plan, self.workbench.edit_base(), self.workbench.library.current()["name"],
                                 deepcopy(profile["points"]), self.log_dir, hover=profile.get("flight_hover"),
                                 tuning=profile.get("flight_tuning"),
                                 xyz=profile.get("flight_xyz"),
                                 unload=profile.get("flight_unload"),
                                 leader_mode=body.get("leader_mode", "ground"),
                                 unload_mode=body.get("unload_mode", "manual"),
                                 offboard_mode=body.get("offboard_mode", "manual"))
            self.generation = uuid4().hex
            self.thread = Thread(target=self._worker, args=(self.run,), name="web-relative-navigation")
            self.thread.start()
        elif not self.busy or body.get("id") != self.run.id:
            raise ValueError("实机会话已变化，请重新核对")
        elif action == "start" and set(body) == {"id", "confirmations", "review"}:
            self._check_base(self.run.base)
            self.run.confirm(body["confirmations"], body["review"])
        elif action == "trim":
            self.run.request_trim(body)
        elif action == "unload":
            self.run.request_unload(body)
        elif action == "takeover" and set(body) == {"id"}:
            self.run.cancel()
        else:
            raise ValueError("无效的实机操作")
        return self.status()

    async def close(self):
        self.closing = True
        await self.preview.close()
        if self.busy:
            self.run.cancel("SERVICE_SHUTDOWN")
            # Keep the control owner alive for the existing bounded RC hold.
            await asyncio.to_thread(self.thread.join)


def install_flight_api(app, workbench, token, *, local_ui=False, receiver_factory):
    if not local_ui and (not token or not token.isascii() or not token.isalnum() or len(token) < 32):
        raise ValueError("MULTI_UAV_FLIGHT_TOKEN 须为至少 32 位的随机英文字母或数字")
    service = FlightService(workbench, receiver_factory=receiver_factory)

    @app.middleware("http")
    async def local_only(request: Request, call_next):
        host = request.headers.get("host", "")
        origin = request.headers.get("origin")
        if (request.client is None or request.client.host not in ("127.0.0.1", "::1")
                or request.url.hostname not in ("localhost", "127.0.0.1", "::1")
                or ((request.method != "GET" or origin is not None)
                    and origin != f"{request.url.scheme}://{host}")):
            return Response(status_code=403)
        response = await call_next(request)
        response.headers["Content-Security-Policy"] = "frame-ancestors 'none'; connect-src 'self'; script-src 'self'"
        response.headers["X-Content-Type-Options"] = "nosniff"
        response.headers["Cache-Control"] = "no-store"
        return response

    async def authorize(request: Request):
        if local_ui:
            # Browser isolation only. Local processes are trusted in this opt-in mode.
            if (request.headers.get("sec-fetch-site") != "same-origin"
                    or request.headers.get("x-multi-uav-client") != "flight-workbench"):
                raise HTTPException(403, "仅允许本机同源实机工作台访问")
            return
        auth = request.headers.get("authorization", "")
        if not auth.isascii() or not hmac.compare_digest(auth, "Bearer " + token):
            raise HTTPException(403, "实机接口身份验证失败")

    @app.get("/api/flight", dependencies=[Depends(authorize)])
    async def flight_status():
        return service.status()

    @app.post("/api/flight/{action}", dependencies=[Depends(authorize)])
    async def flight_command(action: str, body: dict):
        try:
            return service.command(action, body)
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            raise HTTPException(409, str(exc)) from exc

    return service
