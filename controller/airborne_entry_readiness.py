"""Independent hover readiness for two airborne Position aircraft.

This is a pre-entry readiness check only. It has no transport, flight
authorization, or mode/arming authority. The existing hover detector uses
dual-aircraft candidate motion limits; single-aircraft defaults are unchanged.
These limits are not collision/clearance checks or flight validation.
"""
from controller.hover_readiness import HoverReadiness


# Candidate allowances for bounded hover motion with nearby aircraft.
# Dwell, sample freshness, mode and coordinate integrity remain unchanged.
DUAL_HOVER_MAX_SPEED_MPS = 0.15
DUAL_HOVER_MAX_DISPLACEMENT_M = 0.10


class AirborneEntryReadiness:
    def __init__(self, guard, *, hover_limits=None):
        self.guard = guard
        limits = (dict(max_speed_mps=DUAL_HOVER_MAX_SPEED_MPS,
                       max_displacement_m=DUAL_HOVER_MAX_DISPLACEMENT_M)
                  if hover_limits is None else hover_limits)
        self.leader_hover = HoverReadiness(position_rejection_reason="POSITION_COORDINATES_INVALID",
                                           allow_takeoff=False, **limits)
        self.follower_hover = HoverReadiness(position_rejection_reason="POSITION_COORDINATES_INVALID",
                                             allow_takeoff=False, **limits)

    def update(self, *, leader_state, leader_feedback, leader_safety,
               follower_state, follower_feedback, follower_safety, now_ns,
               follower_handover=False, waiting_offboard=False):
        # Update both independently on every observation. Short-circuiting
        # either update would preserve a previously stable but now invalid
        # detector or delay observation of an already stable aircraft.
        leader_ready = self.leader_hover.update(
            leader_state, leader_feedback, leader_safety,
            self.guard.check_target(leader_state.world.position,
                                    frame=leader_state.world.frame),
            now_ns=now_ns, waiting_offboard=waiting_offboard)
        follower_ready = self.follower_hover.update(
            follower_state, follower_feedback, follower_safety,
            self.guard.check_target(follower_state.world.position,
                                    frame=follower_state.world.frame),
            now_ns=now_ns, handover=follower_handover, waiting_offboard=waiting_offboard)
        return leader_ready and follower_ready
