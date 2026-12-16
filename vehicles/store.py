"""Local Linux/WSL configuration journal, not a live configuration service."""
from dataclasses import dataclass
from pathlib import Path
from contextlib import contextmanager
from datetime import datetime, timezone
import fcntl
import os
import tempfile

from .configuration import (VehicleConfiguration, SCHEMA_VERSION, require_keys,
                            require_version, parse_json, encode_json, from_dict, to_dict)


class RevisionConflict(RuntimeError):
    pass


class ConfigurationInUse(RuntimeError):
    """A cooperating offline session holds the configuration lease."""


@dataclass(frozen=True)
class Revision:
    revision: int
    config: VehicleConfiguration
    actor: str
    reason: str
    timestamp: str
    rollback_from: int | None


def _metadata(value, label, limit):
    if not isinstance(value, str) or not value.strip() or len(value) > limit:
        raise ValueError(f"Invalid {label}")
    return value


class ConfigurationStore:
    """Atomic full-history snapshots; advisory lock for cooperating local writers.

    Caller must supply a dedicated file in an existing trusted local directory.
    Never operates on the existing legacy configuration files.
    Cooperative offline session leases only. No authentication or actual flight interlock.
    """
    def __init__(self, path):
        self.path = Path(path)
        self.lock_path = self.path.with_name(self.path.name + ".lock")
        self.session_lock_path = self.path.with_name(self.path.name + ".session.lock")

    @contextmanager
    def _lock(self):
        fd = os.open(self.lock_path, os.O_CREAT | os.O_RDWR, 0o600)
        with os.fdopen(fd, "r+b") as handle:
            fcntl.flock(handle, fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(handle, fcntl.LOCK_UN)

    @contextmanager
    def _session_lock(self, *, exclusive):
        # Shared writer lease permits the existing writer lock to serialize saves.
        # Exclusive offline session lease blocks writers and other sessions.
        fd = os.open(self.session_lock_path, os.O_CREAT | os.O_RDWR, 0o600)
        with os.fdopen(fd, "r+b") as handle:
            mode = fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH
            try:
                fcntl.flock(handle, mode | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ConfigurationInUse("Configuration session busy") from exc
            try:
                yield
            finally:
                fcntl.flock(handle, fcntl.LOCK_UN)

    @contextmanager
    def pin_revision(self, *, expected_revision):
        """Pin an existing revision for a cooperating offline session."""
        with self._session_lock(exclusive=True):
            history = self._read()
            self._check_expected(history, expected_revision)
            if not history:
                raise ValueError("No saved configuration to pin")
            yield self._revision(history[-1])

    def _read(self):
        try:
            data = parse_json(self.path.read_bytes())
        except FileNotFoundError:
            return []
        require_keys(data, ("schema_version", "history"), "journal")
        require_version(data["schema_version"])
        history = data["history"]
        if not isinstance(history, list) or not history:
            raise ValueError("Invalid revision history")
        for i, item in enumerate(history, 1):
            require_keys(item, ("revision", "config", "actor", "reason",
                                "timestamp", "rollback_from"), "revision")
            if type(item["revision"]) is not int or item["revision"] != i:
                raise ValueError("Invalid revision sequence")
            _metadata(item["actor"], "actor", 128)
            _metadata(item["reason"], "reason", 512)
            stamp = _metadata(item["timestamp"], "timestamp", 64)
            if datetime.fromisoformat(stamp).utcoffset() is None:
                raise ValueError("Timestamp must include offset")
            from_dict(item["config"])
            source = item["rollback_from"]
            if source is not None:
                if type(source) is not int or not 1 <= source < i:
                    raise ValueError("Invalid rollback source")
                if item["config"] != history[source-1]["config"]:
                    raise ValueError("Rollback snapshot mismatch")
        return history

    @staticmethod
    def _revision(item):
        return Revision(item["revision"], from_dict(item["config"]),
                        item["actor"], item["reason"], item["timestamp"],
                        item["rollback_from"])

    def history(self):
        return tuple(self._revision(item) for item in self._read())

    def current(self):
        history = self._read()
        return self._revision(history[-1]) if history else None

    @staticmethod
    def _check_expected(history, expected_revision):
        if type(expected_revision) is not int or expected_revision < 0:
            raise ValueError("Invalid expected revision")
        if len(history) != expected_revision:
            raise RevisionConflict("Configuration revision changed")

    def _write(self, history):
        data = encode_json({"schema_version": SCHEMA_VERSION, "history": history})
        fd, tmp = tempfile.mkstemp(prefix=".config-", suffix=".tmp", dir=self.path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                handle.write(data)
                handle.flush()
                os.fsync(handle.fileno())
            os.replace(tmp, self.path)
            # A failure after replace means the commit may be visible but not durable;
            # callers must reload rather than blindly retry.
            directory = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory)
            finally:
                os.close(directory)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)

    def _append(self, history, config, actor, reason, rollback_from=None):
        item = {
            "revision": len(history) + 1,
            "config": to_dict(config),
            "actor": _metadata(actor, "actor", 128),
            "reason": _metadata(reason, "reason", 512),
            "timestamp": datetime.now(timezone.utc).isoformat(),
            "rollback_from": rollback_from,
        }
        history.append(item)
        self._write(history)
        return self._revision(item)

    def save(self, config, *, expected_revision, actor, reason):
        with self._session_lock(exclusive=False), self._lock():
            history = self._read()
            self._check_expected(history, expected_revision)
            return self._append(history, config, actor, reason)

    def rollback(self, target_revision, *, expected_revision, actor, reason):
        with self._session_lock(exclusive=False), self._lock():
            history = self._read()
            self._check_expected(history, expected_revision)
            if type(target_revision) is not int or not 1 <= target_revision < len(history):
                raise ValueError("Rollback requires an earlier revision")
            config = from_dict(history[target_revision-1]["config"])
            return self._append(history, config, actor, reason, target_revision)
