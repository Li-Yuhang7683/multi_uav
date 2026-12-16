"""Offline localization health diagnostics; never a flight readiness signal."""
from dataclasses import dataclass
import re

from .models import LocalizationObservation, identifier


def _ns(value, label):
    if type(value) is not int or value < 0:
        raise ValueError(f"Invalid {label}")


@dataclass(frozen=True)
class DiagnosticContext:
    vehicle_id: str
    frame_id: str
    source: str
    session_id: str
    clock_id: str
    reference_digest: str
    reset_counter: int

    def __post_init__(self):
        for label in ("vehicle_id", "frame_id", "session_id", "clock_id"):
            identifier(getattr(self, label), label)
        if self.source not in ("PX4_EKF_LOCAL", "PX4_EKF_GLOBAL", "SYNTHETIC"):
            raise ValueError("Unsupported source")
        if not isinstance(self.reference_digest, str) or not re.fullmatch(
            r"[0-9a-f]{64}", self.reference_digest
        ):
            raise ValueError("Invalid reference digest")
        _ns(self.reset_counter, "reset counter")


@dataclass(frozen=True)
class RecordedEvidence:
    """Separate received timestamps for flags and reset evidence.

    All timestamps and labels are caller-supplied offline metadata.
    A true flag or matching digest does not authenticate a source.
    """
    context: DiagnosticContext
    estimator_received_ns: int | None
    reset_received_ns: int | None
    horizontal_valid: bool | None
    vertical_valid: bool | None

    def __post_init__(self):
        if not isinstance(self.context, DiagnosticContext):
            raise ValueError("Expected diagnostic context")
        for field in ("estimator_received_ns", "reset_received_ns"):
            value = getattr(self, field)
            if value is not None:
                _ns(value, field)
        for flag in (self.horizontal_valid, self.vertical_valid):
            if flag is not None and type(flag) is not bool:
                raise ValueError("Invalid estimator flag")


@dataclass(frozen=True)
class DiagnosticLimits:
    """Explicit offline test limits, not defaults or approved flight thresholds."""
    observation_age_ns: int
    estimator_age_ns: int
    reset_age_ns: int

    def __post_init__(self):
        for label in ("observation_age_ns", "estimator_age_ns", "reset_age_ns"):
            value = getattr(self, label)
            _ns(value, label)
            if value == 0:
                raise ValueError("Age limit must be positive")


@dataclass(frozen=True)
class DiagnosticReport:
    status: str
    reasons: tuple[str, ...]
    observation_age_ns: int | None


def _age(reasons, label, stamp, now, limit):
    if stamp is None:
        reasons.append(label + "_MISSING")
        return None
    age = now - stamp
    if age < 0:
        reasons.append(label + "_FUTURE")
    elif age > limit:
        reasons.append(label + "_STALE")
    return age


class OfflineLocalizationDiagnostics:
    """One recorded stream; faults latch for the lifetime of this inspector.

    Explicitly construct another inspector to analyze a different recorded
    session. No recovery command, control hook or readiness result is offered.
    Not thread-safe; consume a coherent ordered offline stream.
    """
    def __init__(self, context, limits):
        if not isinstance(context, DiagnosticContext) or not isinstance(limits, DiagnosticLimits):
            raise ValueError("Expected diagnostic context and explicit limits")
        self._context = context
        self._limits = limits
        self._last_received = None
        self._last_now = None
        self._faults = ()

    def inspect(self, observation, evidence, *, now_ns, clock_id):
        _ns(now_ns, "inspection time")
        identifier(clock_id, "clock_id")
        if observation is not None and not isinstance(observation, LocalizationObservation):
            raise ValueError("Expected recorded observation")
        if evidence is not None and not isinstance(evidence, RecordedEvidence):
            raise ValueError("Expected recorded evidence")
        reasons = []
        expected = self._context
        if clock_id != expected.clock_id:
            reasons.append("CLOCK_MISMATCH")
        if self._last_now is not None and now_ns < self._last_now:
            reasons.append("INSPECTION_TIME_BACKWARD")
        age = None
        if observation is None:
            reasons.append("OBSERVATION_MISSING")
        else:
            if (observation.vehicle_id, observation.frame_id, observation.source) != (
                expected.vehicle_id, expected.frame_id, expected.source
            ):
                reasons.append("OBSERVATION_IDENTITY_MISMATCH")
            if observation.position_m is None:
                reasons.append("POSITION_MISSING")
            if observation.quality != "UNVERIFIED":
                reasons.append("OBSERVATION_" + observation.quality)
            if observation.reset_counter != expected.reset_counter:
                reasons.append("OBSERVATION_RESET_MISMATCH")
            age = _age(reasons, "OBSERVATION", observation.received_ns,
                       now_ns, self._limits.observation_age_ns)
            if self._last_received is not None and observation.received_ns <= self._last_received:
                reasons.append("OBSERVATION_DUPLICATE_OR_BACKWARD")
        if evidence is None:
            reasons.append("EVIDENCE_MISSING")
        else:
            if evidence.context != expected:
                reasons.append("EVIDENCE_CONTEXT_MISMATCH")
            _age(reasons, "ESTIMATOR", evidence.estimator_received_ns,
                 now_ns, self._limits.estimator_age_ns)
            _age(reasons, "RESET", evidence.reset_received_ns,
                 now_ns, self._limits.reset_age_ns)
            if evidence.horizontal_valid is not True or evidence.vertical_valid is not True:
                reasons.append("ESTIMATOR_POSITION_UNCONFIRMED")
        # Even a fault-free record remains unverified. Do not turn timestamp
        # checks or caller-supplied flags into real localization authority.
        self._faults = tuple(dict.fromkeys(self._faults + tuple(reasons)))
        if not self._faults:
            self._last_received = observation.received_ns
            self._last_now = now_ns
        return DiagnosticReport(
            "FAULT_LATCHED" if self._faults else "NO_ANOMALY_UNVERIFIED",
            self._faults, age,
        )
