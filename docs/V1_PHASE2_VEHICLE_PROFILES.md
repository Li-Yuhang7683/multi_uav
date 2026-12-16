# Phase 2.1 — offline vehicle identity and role proposal

Base: a57df9e0149e9ecfd4f5cdf5ba37a7c7960e5706 (Phase 1 closed with user local evidence).

This increment introduces immutable configuration records, a registry and a two-vehicle role proposal, plus read-only migration of existing indoor and single-vehicle SITL JSON. Stable IDs initially preserve legacy names. Names and role are separate fields. The registry reserves identities and endpoints even for disabled profiles, a deliberately conservative configuration policy; one profile has one environment in this first schema. No network, actual identity verification, active mission change, calibration activation, flight authorization, or real vehicle command is provided. Existing live entry points remain unchanged.

Validation includes malformed fields, duplicate identities/ports/endpoints, disabled or mismatched environment, two distinct candidates, swapping and replacement, read-only legacy migration. The existing five offline entries remain in the allowlist. CI passed; local results pending.

Remaining Phase 2: versioned persisted schema/round-trip and explicit migration workflow, identity/availability evidence and configuration lifecycle, audited role binding integration with existing runtime in offline tests. No physical execution permitted on the basis of configuration validation. Phase 2 is not complete.

## CI evidence (2026-12-16)

[Run 49710005160](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49710005160), code commit `1ce65ed9d6105d16bcafe82accdd1520f0a9f9cd`, job 153127958585: success. Six registry unit tests passed and all five Phase 1 entry points passed. Final runner summary: `Offline regression: 6/6 passed`. Local WSL execution of Phase 2.1 is pending. This is offline-only evidence.

## Phase 2.1 local closure (2026-12-16)

User-provided WSL output at `46d6618c22e35e938dfb65a1d6e4719d57fad124`: clean initial worktree and SHA checks passed; pip check passed; six new registry tests and all six allowlisted entries passed. Final marker: `[PASS] PHASE 2.1 LOCAL VERIFICATION`. [CI 49710098365](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49710098365) also passed for this documentation commit.

## Phase 2.2 — versioned configuration and local journal

Configuration schema v1 retains legacy ground IP, ground system/component IDs, heartbeat rate, profiles, optional pair proposal and calibration references. Legacy migration does not choose a pair, activate calibration, or edit source files. Strict JSON import rejects duplicate keys, unknown fields, invalid types, unsupported versions and invalid role references.

The journal stores ordered revisions in one file, uses Linux/WSL advisory locking and expected revision checks, temporary file + fsync + atomic replace, and appends rollback as a new revision. Actor and reason are caller-provided labels, not authenticated identities. A post-replace directory fsync failure is ambiguous; reload before retry. Use a dedicated file in an existing trusted local directory; do not point it at real legacy configurations. This small local journal retains full snapshots; retention policy and service-level authorization/active-task interlocks remain pending. No persistence is connected to the actual flight runtime. The single-environment profile model remains provisional; additional profile metadata, multi-environment localization and associated safety configuration are not claimed implemented.

New tests use synthetic configurations and temporary directories, including round-trip, read-only legacy migration, stale writer conflict, rollback, injected replace failure, malformed journal, and concurrent writers. CI passed; local acceptance pending.

### Phase 2.2 CI evidence (2026-12-16)

[Run 49710417833](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49710417833), code commit `c896cc4aa5775312873ddacd63ccedc5da497054`, job 153129361587: success. All nine configuration/journal unit tests passed; all prior regression entries passed. Final runner summary: `Offline regression: 7/7 passed`. This includes cooperating concurrent writers, stale revision conflicts, malformed imports/history and injected pre-replace failure. Local WSL acceptance is pending. No real vehicle connection, SITL or runtime activation was performed.
