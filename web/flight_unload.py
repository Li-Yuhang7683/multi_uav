"""Read the follower's PX4 collective setpoint before a manual capture."""
from dataclasses import dataclass
from pymavlink.dialects.v20 import common as mav

from controller.capture_unload import UnloadProtection
from localization.models import finite_number


def _delta_ms(new, old):
    return ((new-old+2**31) & 0xffffffff)-2**31


@dataclass(frozen=True)
class ThrustSample:
    receipt_ns: int
    boot_ms: int
    value: float


class ThrustFeedback:
    """One per enabled ground session. Never substitute throttle or a hover estimate."""
    def __init__(self, link, protection=UnloadProtection()):
        self.protection = protection
        self.identity = (link["name"], link["sys_id"], link["comp_id"])
        self.sample = None
        self.last_boot = self.last_receipt = None
        self.reason = "等待子机 ATTITUDE_TARGET"

    def receive(self, messages):
        for rx in messages:
            msg = rx.message
            if (msg.get_type() != "ATTITUDE_TARGET" or
                    (rx.vehicle_name, msg.get_srcSystem(), msg.get_srcComponent()) != self.identity):
                continue
            boot, stamp = msg.time_boot_ms, rx.receive_time_ns
            if (type(boot) is not int or not 0 <= boot <= 0xffffffff
                    or type(stamp) is not int or stamp <= 0):
                self.sample, self.reason = None, "推力指令时间无效"
                continue
            if self.last_boot is not None and (
                    _delta_ms(boot, self.last_boot) <= 0 or stamp < self.last_receipt):
                continue  # Replays cannot refresh or replace the original sample.
            self.last_boot, self.last_receipt = boot, stamp
            self.sample = None
            # ATTITUDE_TARGET bit 5 can indicate a thrust vector on newer dialects.
            if (type(msg.type_mask) is not int or msg.type_mask & (32 | mav.ATTITUDE_TARGET_TYPEMASK_THROTTLE_IGNORE)
                    or not finite_number(msg.thrust) or not 0 < msg.thrust <= 1):
                self.reason = "子机未回报有效的归一化总推力"
                continue
            self.sample = ThrustSample(stamp, boot, msg.thrust)
            self.reason = ""

    def check(self, now, state):
        sample = self.sample
        if sample is None:
            return self.reason
        if not 0 <= now-sample.receipt_ns <= self.protection.thrust_age_ns:
            return "子机推力指令已过期"
        att = state.attitude.euler_timestamp
        if (type(att.time_boot_ms) is not int or att.receive_time_ns is None
                or not 0 <= now-att.receive_time_ns <= round(self.protection.thrust_attitude_age_ms * 1e6)):
            return "推力指令与子机姿态时间不一致"
        lag = _delta_ms(att.time_boot_ms, sample.boot_ms)*1_000_000
        if (abs(lag) > round(self.protection.thrust_skew_ms * 1e6)
                or now-att.receive_time_ns+lag > self.protection.thrust_age_ns):
            return "推力指令与子机姿态时间不一致"
        return ""
