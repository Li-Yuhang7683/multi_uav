"""Named, versioned flight plans. One file, one atomic commit."""
from copy import deepcopy
from contextlib import contextmanager
from datetime import datetime, timezone
import json
import os
import re
from uuid import uuid4

from web.flight_tuning import FlightHover, FlightTuning
from web.workbench_profile import PROFILE_PATH, default_profile, save_profile, validate_profile


FORMAT = "multi-uav-workbench-plans/1"
PRIMARY = "main"
PRIMARY_NAME = "主方案"


class StaleEdit(ValueError):
    """The editor and the shared workbench no longer have the same base."""


def _name(value):
    if not isinstance(value, str):
        raise ValueError("请填写方案名称")
    value = value.strip()
    if (not value or len(value) > 64 or not value.isprintable()
            or value in (".", "..") or "/" in value or "\\" in value):
        raise ValueError("方案名称须为 1 至 64 个可显示字符，不能使用路径")
    return value


def _record(profile, timestamp):
    return dict(saved_at=timestamp, profile=profile)


def _summary(record, version):
    p = record["profile"]
    return dict(version=version, saved_at=record["saved_at"], leader=p["leader"],
                follower=p["follower"], point_count=len(p["points"]),
                speed_mps=p.get("flight_tuning", {}).get("speed", FlightTuning.speed),
                dwell_s=p.get("flight_hover", {}).get("hover_dwell_s", FlightHover.hover_dwell_s))


def _check_name(plans, name, exclude=None):
    if any(i != exclude and p["name"].casefold() == name.casefold() for i, p in plans.items()):
        raise ValueError("方案名称已存在，请换一个名称")


def changed_profile(current, changes):
    """Accept replacements at existing JSON keys only. Always validate the result."""
    if not isinstance(changes, list):
        raise ValueError("方案变更格式无效")
    result = deepcopy(current)
    paths = set()
    for change in changes:
        if not isinstance(change, dict) or set(change) != {"path", "value"}:
            raise ValueError("方案变更字段无效")
        path = change["path"]
        if (not isinstance(path, list) or not path or path[0] == "version"
                or not all(isinstance(k, str) for k in path)):
            raise ValueError("方案变更路径无效")
        node = result
        for key in path[:-1]:
            if not isinstance(node, dict) or key not in node:
                raise ValueError("方案中没有该参数")
            node = node[key]
        if not isinstance(node, dict) or path[-1] not in node:
            raise ValueError("方案中没有该参数")
        key = tuple(path)
        if key in paths:
            raise ValueError("方案字段重复")
        paths.add(key)
        node[path[-1]] = deepcopy(change["value"])
    if any(key[:i] in paths for key in paths for i in range(1, len(key))):
        raise ValueError("方案字段范围重叠")
    return validate_profile(result)


class PlanLibrary:
    """Validated snapshots. No history I/O on a state poll."""

    def __init__(self, path):
        self.path = path
        self.warning = ""
        self._disk = None
        self.bundled = False
        if path is not None and path.exists():
            try:
                self._disk = path.read_bytes()
                data = json.loads(self._disk.decode("utf-8-sig"))
                if isinstance(data, dict) and "format" in data:
                    self.plans, self.active = self._decode(data)
                    self.bundled = True
                    return
                profile = validate_profile(data)
                when = datetime.fromtimestamp(path.stat().st_mtime, timezone.utc).isoformat()
                self._initialize(profile, when)
                return
            except (ValueError, TypeError, KeyError, OverflowError, OSError, RecursionError):
                self.warning = "本地方案读取失败，已载入项目默认值。为保护原文件，暂时只能导出草稿。"
        self._initialize(default_profile(), None)

    def _initialize(self, profile, when):
        self.active = PRIMARY
        self.plans = {PRIMARY: dict(name=PRIMARY_NAME, versions=[_record(profile, when)])}

    @staticmethod
    def _decode(data):
        if (set(data) != {"format", "active", "plans"} or data["format"] != FORMAT
                or not isinstance(data["plans"], dict) or data["active"] not in data["plans"]):
            raise ValueError("方案库格式无效")
        validated = {}
        for key, item in data["plans"].items():
            if (not re.fullmatch(r"main|[0-9a-f]{32}", key) or not isinstance(item, dict)
                    or set(item) != {"name", "versions"} or not isinstance(item["versions"], list)
                    or not item["versions"]):
                raise ValueError("方案记录无效")
            name = _name(item["name"])
            _check_name(validated, name)
            versions = []
            for entry in item["versions"]:
                if not isinstance(entry, dict) or set(entry) != {"profile", "saved_at"}:
                    raise ValueError("方案历史记录无效")
                stamp = entry["saved_at"]
                if datetime.fromisoformat(stamp).tzinfo is None:
                    raise ValueError("历史记录缺少时区")
                versions.append(_record(validate_profile(entry["profile"]), stamp))
            validated[key] = dict(name=name, versions=versions)
        return validated, data["active"]

    def _lookup(self, key):
        if not isinstance(key, str) or key not in self.plans:
            raise ValueError("方案不存在，请刷新方案列表")
        return self.plans[key]

    @property
    def profile(self):
        return deepcopy(self.plans[self.active]["versions"][-1]["profile"])

    def current(self):
        item = self.plans[self.active]
        versions = item["versions"]
        return dict(id=self.active, name=item["name"], version=len(versions) if versions[-1]["saved_at"] else 0)

    @contextmanager
    def flight_lock(self):
        """Use the same WSL directory lock as saves, through transport cleanup."""
        if os.name != "posix" or self.path is None or self._disk is None:
            raise ValueError("实机任务需要 WSL 本地已保存的方案")
        import fcntl
        lock = os.open(self.path.parent, os.O_RDONLY)
        try:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError("其他工作台正在使用当前方案目录") from exc
            if self.path.read_bytes() != self._disk:
                raise ValueError("磁盘方案已变更，请重启工作台并重新核对")
            yield
        finally:
            os.close(lock)

    def catalog(self):
        result = []
        for key, plan in self.plans.items():
            history = [_summary(r, n) for n, r in enumerate(plan["versions"], 1) if r["saved_at"]]
            result.append(dict(id=key, name=plan["name"], history=history[::-1],
                               **_summary(plan["versions"][-1], len(history))))
        return result

    def read_version(self, key, version):
        versions = self._lookup(key)["versions"]
        if type(version) is not int or not 1 <= version <= len(versions) or not versions[version-1]["saved_at"]:
            raise ValueError("未找到该历史版本")
        return deepcopy(versions[version-1]["profile"])

    def _write(self, plans, active):
        # Keep a single first save compatible with the old workbench.json.
        # Names, selection and all versions then travel together in one file.
        bare = (not self.bundled and list(plans) == [PRIMARY] and plans[PRIMARY]["name"] == PRIMARY_NAME
                and len(plans[PRIMARY]["versions"]) == 1)
        data = (plans[PRIMARY]["versions"][0]["profile"] if bare else
                dict(format=FORMAT, active=active, plans=plans))
        if self.path is not None:
            if self.warning:
                raise ValueError(self.warning)
            try:
                self.path.parent.mkdir(parents=True, exist_ok=True)
                # WSL/Linux writers coordinate even across two local processes.
                lock = None
                try:
                    if os.name == "posix":
                        import fcntl
                        lock = os.open(self.path.parent, os.O_RDONLY)
                        # A second writer must not stall the service event loop.
                        try:
                            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                        except BlockingIOError as exc:
                            raise ValueError("其他工作台正在写入本地方案，请稍后重试。") from exc
                    raw = self.path.read_bytes() if self.path.exists() else None
                    if raw != self._disk:
                        raise ValueError("磁盘方案已被其他程序修改。请先导出本页草稿，重启工作台后读入最新方案。")
                    self._disk = save_profile(self.path, data, previous=raw)
                finally:
                    if lock is not None:
                        os.close(lock)
            except OSError as exc:
                raise ValueError("方案无法保存，请检查目录写入权限") from exc
        self.plans, self.active = plans, active
        self.bundled = not bare

    def update(self, action, body, profile=None):
        # Copy the index, then replace changed records. History is immutable.
        plans, active = self.plans.copy(), self.active
        now = datetime.now(timezone.utc).isoformat()
        item = plans[active]
        versions = item["versions"]
        initial = not versions[-1]["saved_at"]
        if initial:
            first = profile if action == "save" else versions[-1]["profile"]
            plans[active] = dict(item, versions=[_record(first, now)])
        if action == "save":
            if not initial and versions[-1]["profile"] != profile:
                plans[active] = dict(item, versions=[*versions, _record(profile, now)])
        elif action == "save_as":
            name = _name(body["name"])
            _check_name(plans, name)
            active = uuid4().hex
            plans[active] = dict(name=name, versions=[_record(profile, now)])
        else:
            key = body["plan_id"]
            self._lookup(key)
            if action == "select_plan":
                active = key
            elif action == "rename_plan":
                name = _name(body["name"])
                _check_name(plans, name, key)
                plans[key] = dict(plans[key], name=name)
            elif action == "delete_plan":
                if key == active:
                    raise ValueError("不能删除当前方案，请先切换方案")
                del plans[key]
            else:
                raise ValueError("未知的方案操作")
        self._write(plans, active)


class PlanWorkspace:
    """Saved plans only. Drafts stay in the browser until explicitly saved."""
    ACTIONS = ("save", "save_as", "select_plan", "rename_plan", "delete_plan")

    def __init__(self, profile_path=PROFILE_PATH):
        self.library = PlanLibrary(profile_path)
        self.session = uuid4().hex
        self.revision = 0
        self.warning = self.library.warning
        self.profile = self.library.profile

    def edit_base(self):
        current = self.library.current()
        return dict(session=self.session, revision=self.revision, plan_id=current["id"],
                    version=current["version"])

    def snapshot(self):
        # Static reference poses for the unconnected 3D route viewer only.
        return dict(plan=self.library.current(), base=self.edit_base(), revision=self.revision,
                    warning=self.warning, profile=deepcopy(self.profile),
                    preview=dict(leader=dict(x=0, y=0, z=1, yaw=0),
                                 follower=dict(x=0, y=-1.2, z=1, yaw=0)))

    def action(self, action, body):
        if action not in self.ACTIONS:
            raise ValueError("未知的方案操作")
        base = body.get("base")
        if (type(body.get("revision")) is not int or body["revision"] != self.revision
                or base != self.edit_base() or type(base["version"]) is not int
                or type(base["revision"]) is not int):
            raise StaleEdit("方案已更新，请核对最新版本后再试")
        profile = None
        if action in ("save", "save_as"):
            if "changes" in body:
                if action != "save" or "profile" in body:
                    raise ValueError("请单独提交本次参数修改")
                profile = changed_profile(self.profile, body["changes"])
            else:
                profile = validate_profile(body["profile"])
        self.library.update(action, body, profile)
        self.profile = self.library.profile
        self.revision += 1
        return self.snapshot()
