"""Relative-session startup permission with manual physical-site assessment.

The legacy absolute navigation authorization is kept separate. This check
does not claim that geometric bounds were validated or that a path is clear.
"""
from controller.flight_feedback import hover_mode_allowed
from safety.flight_authorization import AuthorizationResult


def evaluate_relative_flight_authorization(
    state, feedback, safety_result, coordinate_check, *,
    site_confirmed=False, heading_confirmed=False, manual_authorized=False,
    reset_monitor_verified=False, handover_verified=False, stable_hover=False,
    allow_takeoff=False,
):
    checks = (
        (manual_authorized is True, "MANUAL_AUTHORIZATION_REQUIRED"),
        (site_confirmed is True, "MANUAL_PHYSICAL_SITE_CONFIRMATION_REQUIRED"),
        (safety_result.ready is True, "STATE_NOT_READY"),
        (coordinate_check.accepted is True, "POSITION_COORDINATES_INVALID"),
        (feedback.armed is True, "VEHICLE_NOT_ARMED"),
        (feedback.airborne is True, "VEHICLE_NOT_AIRBORNE"),
        (feedback.offboard is False and hover_mode_allowed(feedback, allow_takeoff=allow_takeoff),
         "INITIAL_MODE_INVALID"),
        (feedback.heartbeat_fresh is True and feedback.landed_state_fresh is True,
         "FLIGHT_FEEDBACK_NOT_READY"),
        (heading_confirmed is True and state.estimator.heading_valid is not False,
         "HEADING_NOT_VERIFIED"),
        (reset_monitor_verified is True, "RESET_MONITOR_UNVERIFIED"),
        (handover_verified is True, "FAILSAFE_HANDOVER_UNVERIFIED"),
        (stable_hover is True, "STABLE_HOVER_REQUIRED"),
    )
    reasons = tuple(reason for passed, reason in checks if not passed)
    return AuthorizationResult(authorized=not reasons, reasons=reasons)
