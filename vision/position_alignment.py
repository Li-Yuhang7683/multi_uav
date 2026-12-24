"""Camera rotation and bounded position offset shared by rehearsal and navigation.

Camera vectors are OpenCV right/down/forward in mm. All corrections are
expressed in the mother's forward/left/up frame. No transport or flight API.
"""
import math

from state.vehicle_state import Vector3


ZERO = (0., 0., 0.)


def _dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def _limit(vector, maximum):
    length = math.hypot(*vector)
    if length <= maximum:
        return vector
    return tuple(v / length * maximum for v in vector)


class CameraAxes:
    """Rigid camera orientation relative to a level leader."""

    def __init__(self, config):
        self.config = config
        # Columns of Rz(yaw) Ry(-pitch) Rx(roll) times the neutral camera axes.
        # Positive yaw looks left, positive pitch up, positive roll right wing down.
        roll, pitch, yaw = map(math.radians, config["camera_rpy_deg"])
        cr, cp, cy = map(math.cos, (roll, pitch, yaw))
        sr, sp, sy = map(math.sin, (roll, pitch, yaw))
        self.axes = (
            (cy*sp*sr + sy*cr, sy*sp*sr - cy*cr, -cp*sr),
            (cy*sp*cr - sy*sr, sy*sp*cr + cy*sr, -cp*cr),
            (cy*cp, sy*cp, sp),
        )

    def to_camera(self, flu_mm):
        return tuple(_dot(axis, flu_mm) for axis in self.axes)

    def to_body(self, xyz_mm):
        return tuple(_dot(row, xyz_mm) for row in zip(*self.axes))

    def usable_inputs(self, outputs):
        selected = self.config.get("camera_axes", (True,)*3)
        return tuple(on and any(use and abs(v)>1e-9 for use,v in zip(outputs, column))
                     for on,column in zip(selected, self.axes))


class PositionAlignment:
    """Bounded integral offset around a live, immutable relative waypoint."""

    camera_class = CameraAxes

    def __init__(self, config, axes):
        self.config = config
        self.camera = self.camera_class(config)
        self.axes = tuple(axes)
        self.camera_axes = self.camera.usable_inputs(self.axes)
        self.polarity = tuple(config.get("polarity", (1,1,1))[:3])
        self.reset()

    def reset(self):
        self.offset_mm = ZERO
        self.filtered_mm = None
        self.last_ns = self.stable_ns = None
        self.measured_mm = self.target_mm = self.error_mm = None
        self.error_norm_mm = None
        self.stable_s = 0.
        self.saturated = self.aligned = False
        self.status = "WAITING"

    def corrected(self, leader, nominal):
        # Convert a *vector* (no translation). Adding it directly to nominal
        # avoids round trips through the leader frame on axes held in WORLD.
        return self.corrected_position(leader.yaw_rad, nominal.position_m)

    def corrected_position(self, yaw_rad, p):
        x, y, z = self.offset_mm
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        return Vector3(p.x+(c*x-s*y)/1000, p.y+(s*x+c*y)/1000, p.z+z/1000)

    def _body_error(self, measured, target):
        # Sign applies to the residual in board coordinates, before rotation.
        delta = tuple(s*(x-t) if on else 0. for s,x,t,on in
                      zip(self.polarity, measured, target, self.camera_axes))
        return self.camera.to_body(delta)

    def enabled_error_norm(self, measured, target):
        error = self._body_error(measured, target)
        if not all(map(math.isfinite, error)):
            return math.inf
        return math.hypot(*(e for e, on in zip(error, self.axes) if on))

    @property
    def max_error_mm(self):
        # Legacy callers only supplied a single shared bound.
        return self.config.get("max_error_mm", self.config["max_offset_mm"])

    def freeze(self):
        self.status = "FROZEN"
        self.aligned = False
        self.stable_ns = self.last_ns = None
        self.stable_s = 0.
        self.filtered_mm = self.measured_mm = self.error_mm = self.error_norm_mm = None

    def disturbed(self):
        # Do not display a pre-disturbance precision result as current.
        self.aligned = False
        self.last_ns = self.filtered_mm = None
        self.stable_ns = self.measured_mm = self.error_mm = self.error_norm_mm = None
        self.stable_s = 0.
        self.status = "WAITING"

    def update(self, measured, target, receipt_ns, max_age_ms):
        if self.last_ns is not None and receipt_ns <= self.last_ns:
            return
        p = self.config
        error = self._body_error(measured, target)
        self.error_mm = error
        self.measured_mm, self.target_mm = measured, target
        active = tuple(e if on else 0. for e, on in zip(error, self.axes))
        self.error_norm_mm = math.hypot(*active)
        dt = 0. if self.last_ns is None else (receipt_ns-self.last_ns)/1e9
        self.last_ns = receipt_ns
        if dt <= 0 or dt*1000 > max_age_ms:
            self.filtered_mm = active
            self.stable_ns = None
            self.stable_s, self.aligned = 0., False
            self.status = "PRIMED"
            return

        tau = p["filter_tau_s"]
        alpha = 1. if tau == 0 else -math.expm1(-dt/tau)
        self.filtered_mm = tuple(a + alpha*(b-a) for a, b in zip(self.filtered_mm, active))
        filtered_norm = math.hypot(*self.filtered_mm)
        if filtered_norm > p["deadband_mm"]:
            # Bound both the vector speed and its total displacement. There
            # is no separate accumulator that could wind up behind the limit.
            step = min(p["gain_per_s"]*dt, p["max_rate_mm_s"]*dt/filtered_norm)
            nxt = tuple(a-step*e for a, e in zip(self.offset_mm, self.filtered_mm))
            self.offset_mm = _limit(nxt, p["max_offset_mm"])
        self.saturated = math.hypot(*self.offset_mm) >= p["max_offset_mm"]*(1-1e-12)

        # Measure convergence against fresh raw error, never a clipped command.
        if self.error_norm_mm <= p["tolerance_mm"]:
            if self.stable_ns is None:
                self.stable_ns = receipt_ns
            self.stable_s = (receipt_ns-self.stable_ns)/1e9
        else:
            self.stable_ns, self.stable_s = None, 0.
        self.aligned = self.stable_ns is not None and self.stable_s >= p["dwell_s"]
        self.status = ("ALIGNED" if self.aligned else "SETTLING" if self.stable_ns is not None
                       else "LIMIT" if self.saturated else "CORRECTING")

    def snapshot(self):
        return dict(axes=self.axes, offset_mm=self.offset_mm, measured_mm=self.measured_mm,
                    target_mm=self.target_mm, error_mm=self.error_mm,
                    error_norm_mm=self.error_norm_mm, filtered_mm=self.filtered_mm,
                    aligned=self.aligned, stable_s=self.stable_s, saturated=self.saturated,
                    status=self.status)
