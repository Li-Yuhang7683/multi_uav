"""Independent hover readiness for two airborne Position aircraft.

This is a pre-entry readiness check only. It has no transport, flight
authorization, or mode/arming authority. The existing single-aircraft detector
and coordinate validator supply the checks; no new flight parameter is introduced.
"""
from controller.hover_readiness import HoverReadiness


class AirborneEntryReadiness:
    def __init__(self, guard):
        self.guard = guard
        self.leader_hover = HoverReadiness(position_rejection_reason="POSITION_COORDINATES_INVALID")
        self.follower_hover = HoverReadiness(position_rejection_reason="POSITION_COORDINATES_INVALID")

    def update(self, *, leader_state, leader_feedback, leader_safety,
               follower_state, follower_feedback, follower_safety, now_ns):
        # Update both independently on every observation. Short-circuiting
        # either update would preserve a previously stable but now invalid
        # detector or delay observation of an already stable aircraft.
        leader_ready = self.leader_hover.update(
            leader_state, leader_feedback, leader_safety,
            self.guard.check_target(leader_state.world.position,
                                    frame=leader_state.world.frame),
            now_ns=now_ns)
        follower_ready = self.follower_hover.update(
            follower_state, follower_feedback, follower_safety,
            self.guard.check_target(follower_state.world.position,
                                    frame=follower_state.world.frame),
            now_ns=now_ns)
        return leader_ready and follower_ready
