"""Coordinate integrity only for operator-supervised relative navigation.

No physical space, altitude, distance, or geofence limits are configured here.
A valid coordinate does not imply a clear path or permission to fly.
"""
from safety.target_guard import TargetCheckResult
from state.vehicle_state import Vector3


class RelativeCoordinateValidator:
    def check_target(self, target: Vector3, frame: str = "WORLD_FLU") -> TargetCheckResult:
        reasons = []
        if frame != "WORLD_FLU":
            reasons.append("TARGET_FRAME_MISMATCH")
        if not isinstance(target, Vector3):
            reasons.append("TARGET_NOT_VECTOR3")
        else:
            try:
                valid = target.is_finite()
            except (TypeError, ValueError, OverflowError):
                valid = False
            if not valid:
                reasons.append("TARGET_NOT_FINITE")
        return TargetCheckResult(not reasons, target, tuple(reasons))
