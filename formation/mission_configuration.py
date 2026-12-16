"""Cooperative configuration lease for offline task inspection only."""
from contextlib import contextmanager
from formation.mission_roles import MissionRoleSnapshot


@contextmanager
def offline_role_session(store, *, expected_revision):
    """Yield immutable role metadata while cooperating saves/rollbacks are blocked.

    Does not open a fleet, verify physical identity or authorize flight.
    The snapshot is metadata only; it may outlive the lease and must not be
    interpreted as evidence that the lease is still held.
    """
    with store.pin_revision(expected_revision=expected_revision) as revision:
        yield MissionRoleSnapshot.from_configuration(
            revision.config, revision=revision.revision)
