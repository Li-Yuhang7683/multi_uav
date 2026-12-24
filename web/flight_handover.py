"""Operator handover attestations, stored separately from editable route files."""
from dataclasses import asdict
from datetime import datetime
import json
from uuid import uuid4

from web.flight_frames import frame_options
from web.flight_pair import handover_identity, handover_state, project_aircraft
from web.workbench_profile import save_profile


FORMAT = "multi-uav.handover/1"


def _decode(raw):
    data = json.loads(raw)
    if (not isinstance(data, dict) or data.get("format") != FORMAT
            or not isinstance(data.get("records"), dict)):
        raise ValueError("接管验证文件格式错误")
    for name, record in data["records"].items():
        if (not isinstance(record, dict) or set(record) != {"verified", "at", "identity"}
                or type(record["verified"]) is not bool or not isinstance(record["identity"], dict)
                or record["identity"].get("name") != name
                or datetime.fromisoformat(record["at"]).tzinfo is None):
            raise ValueError("接管验证记录无效")
    return data["records"]


class HandoverRegistry:
    """One record per vehicle ID. Writes and flight startup share the plan lock."""
    def __init__(self, library):
        self.library = library
        self.path = library.path.with_suffix(".handover.json") if library.path else None
        self.revision = uuid4().hex
        self.records = {}
        self.warning = ""
        self._cache = None
        try:
            self._disk = self._read()
            if self._disk is not None:
                self.records = _decode(self._disk)
        except (OSError, ValueError, TypeError, RecursionError):
            self.warning = "接管验证文件读取失败，已暂停登记和实机连接，请检查本机记录"

    def _read(self):
        if self.path is None:
            return None
        if self.path.is_symlink():
            raise ValueError("接管验证文件不能是符号链接")
        return self.path.read_bytes() if self.path.exists() else None

    def check_current(self):
        if self.warning:
            raise ValueError(self.warning)
        try:
            if self._read() != self._disk:
                raise ValueError("本机接管验证记录已变更，请重启工作台重新核对")
        except OSError as exc:
            raise ValueError("无法核对本机接管验证记录") from exc

    def snapshot(self, base, profile):
        if self._cache is not None and self._cache["base"] == base:
            return self._cache
        ground, project = project_aircraft()
        warning = self.warning
        if profile["ground"] != ground:
            warning = "地面站配置与项目实机配置不一致"
        rows = {} if warning else {
            name: asdict(handover_state(name, a, ground, project, self.records))
            for name, a in profile["aircraft"].items()}
        self._cache = dict(base=base, revision=self.revision, aircraft=rows, warning=warning,
                           frames=frame_options(project) if not warning else None)
        return self._cache

    def update(self, name, verified):
        if not isinstance(name, str) or type(verified) is not bool:
            raise ValueError("请明确要登记或撤销的飞机编号和验证状态")
        with self.library.flight_lock():
            self.check_current()
            profile = self.library.profile
            a = profile["aircraft"].get(name)
            ground, project = project_aircraft()
            if a is None or profile["ground"] != ground:
                raise ValueError("请核对已保存的飞机和地面站配置")
            state = handover_state(name, a, ground, project, self.records)
            if state.problem:
                raise ValueError(f"{name} {state.problem}")
            if state.verified == verified:
                raise ValueError("验证状态未变化，请刷新核对")
            record = dict(identity=handover_identity(name, a, project), verified=verified,
                          at=datetime.now().astimezone().isoformat(timespec="seconds"))
            updated = {**self.records, name: record}
            try:
                self._disk = save_profile(self.path, dict(format=FORMAT, records=updated),
                                          previous=self._disk)
            except OSError as exc:
                raise ValueError("接管验证记录写入失败，原状态未变") from exc
            self.records = updated
            self.revision = uuid4().hex
            self._cache = None
