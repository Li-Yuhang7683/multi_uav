"""Match a reviewed frame to project calibration without storing it in a plan."""
from hashlib import sha256
import json
import math


TRANSFORM_KEYS = ("calibrated", "translation_m", "local_x_yaw_deg")


def frame_check(frame):
    """An equality check, not a handover credential. Treat 0, -0.0 and 0.0 alike."""
    xyz = frame.get("translation_m")
    if (type(frame.get("calibrated")) is not bool or not isinstance(xyz, list)
            or len(xyz) != 3):
        raise ValueError("动捕坐标变换不完整")
    values = [*xyz, frame.get("local_x_yaw_deg")]
    if any(type(x) not in (int, float) or not math.isfinite(x) for x in values):
        raise ValueError("动捕坐标变换无效")
    if not frame["calibrated"]:
        return None
    canonical = [float(x) if x else 0.0 for x in values]
    return sha256(json.dumps(canonical, separators=(",", ":")).encode()).hexdigest()


def frame_options(project):
    """Offer only a known aircraft's own frame or an unambiguous shared frame."""
    known = {name: frame_check(a) if a["enabled"] and a.get("calibrated") is True else None
             for name, a in project.items()}
    frames = {value for value in known.values() if value}
    return dict(known=known, shared=next(iter(frames)) if len(frames) == 1 else None)
