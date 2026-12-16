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

## Phase 2.2 local closure (2026-12-16)

User-provided WSL transcript at `91d6d4c1265eff700123a200c1b50edf47608f79`: fast-forward and exact SHA verification succeeded, Python 3.10.12, no broken requirements, 9/9 configuration tests and 7/7 allowlisted regression entries. Final marker: `[PASS] PHASE 2.2 LOCAL VERIFICATION`. Documentation commit CI [49710505279](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49710505279) passed as well.

## Phase 2.3A — read-only mission role metadata

The audit of mission entry points found fixed body_4/body_5 assumptions in scripts/run_formation_mission.py (including endpoint checking, sample and reference indexing, skew diagnostics and reporting). The existing mission reference and console interfaces already consume an ordered name pair. This increment adds a read-only snapshot of a proposed configuration revision, digest and selected immutable profiles; roles are explicit, never inferred from name order in the registry. The console status now labels the existing ordered pair. Offline console tests exercise a fresh proposed session with swapped and replaced arbitrary names, preserving the existing held-reference and stale-feedback checks. No change to target generation, flight commands, role switching in active missions, network endpoints or real entry-point binding logic.

Remaining Phase 2.3: audit and isolate legacy entry-point assumptions and verify actual identity, environment, calibration and runtime lifecycle prerequisites before any future live integration. Snapshot comparison is configuration consistency only, not identity verification or an active-task interlock. CI/local acceptance pending.

## Phase 2.3A closure (2026-12-16)

User-supplied WSL transcript at `eb71da4d17c2af583259c45105ae78e77fa0d589` confirms exact SHA, pip check, four console tests, five role snapshot tests, all eight offline entries, and marker `[PASS] PHASE 2.3A LOCAL VERIFICATION`. [CI 49711870730](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49711870730) also completed successfully.

## Phase 2.3B — offline configuration inspection entry point

The old run_formation_mission.py has fixed NAMES and ENDPOINTS, fixed ground address and component ID, fixed role indexing in reference/sample/report routines, and a shared check_endpoints/initialize dependency in run_formation_live.py. These are not removed: changing them without runtime identity and calibration evidence would alter existing safeguards. The new formation.configuration_inspection entry point is deliberately read-only, no fleet/socket/flight APIs, accepts either explicit legacy role proposal or stored journal revision, reports ordered profiles, configuration digest and calibration declaration metadata. Physical identity, runtime binding and flight authorization remain unverified/false. No persisted revision is invented for a legacy preview. Calibration declaration inspection checks shape only; no activation and no RTK origin verification. Journal mode does not accept role overrides. Legacy config files remain unchanged.

Tests cover alternate roles, replacement, incomplete and malformed calibration declarations, missing binding, read-only legacy CLI and read-only journal inspection. CI/local verification pending. Phase 2.3B is limited to the offline entry point; actual fixed-pair live entry points remain outstanding and are not claimed decoupled. Full runtime integration and task-lock/identity verification remain future gates.

## Phase 2.3B closure (2026-12-16)

User-provided WSL output at `e481d14a5eaea7b6227d8f187352dea94353f3dc` confirms exact Git SHA, pip check, five inspection unit tests, 9/9 allowlisted regression entries and `[PASS] PHASE 2.3B LOCAL VERIFICATION`. [CI 49712238741](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49712238741) succeeded.

## Phase 2.3C — cooperative offline configuration lease

Add a separate advisory session lock to the existing journal store. Writers acquire shared session locks before the existing exclusive writer lock; an offline session pins an existing revision under an exclusive session lock. A cooperating save, rollback or second session is rejected while pinned. Readers can still read the atomic journal. Context manager releases on normal exit or exception; missing/stale/unbound revisions are rejected. No flight code or live entry point changed. This is a local cooperative lock, not protection against arbitrary filesystem modification, non-cooperating old clients, physical identity mismatch or an actual flight interlock. A role snapshot may outlive the lease and is not proof of continued lock ownership. Lock files must remain in a trusted directory and not be deleted/replaced during use. No real identity evidence, active task integration or calibration verification claimed.

Added five tests covering independent store instances, concurrent writer, blocked save/rollback/second session, invalid revisions, exception cleanup and proposed role replacement between sessions. CI/local results pending. Runtime binding to real aircraft remains outstanding; Phase 2 offline configuration foundation is distinct from runtime integration.

## Phase 2.3C closure and Phase 2.4 consolidated review (2026-12-16)

User-provided WSL transcript at `adfc6466cc1e3f447d2448666519343f2e88bc33`: clean initial worktree and branch/SHA checks passed, pip check passed, five lease tests passed, all ten allowlisted offline entries passed, final marker `[PASS] PHASE 2.3C LOCAL VERIFICATION`. Cloud [run 49713193950](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49713193950), job 153138473031, at the same code SHA independently passed. Logs show 34 unittest cases across six unittest entry points plus four script-based regression entry points, final `Offline regression: 10/10 passed`. These are not 34 independent system-level tests or hardware evidence.

Reviewed current Phase 2 production modules and changed-file inventory against Phase 1 closure `a57df9e0149e9ecfd4f5cdf5ba37a7c7960e5706`. This is a targeted review of the Phase 2 increment, not a new full repository audit. The existing mission console changes are status labels only; original live flight entry points remain unchanged.

| Acceptance item | Result |
| --- | --- |
| Stable identity independent of role; multiple candidate profiles; pair swap/replacement | Offline PASS |
| Strict schema, validation, existing indoor/SITL read-only migration | Offline PASS |
| Atomic journal, revision conflicts, rollback | Offline PASS |
| Role snapshot and offline console compatibility | Offline PASS |
| Read-only role/configuration inspection and calibration declaration reporting | Offline PASS |
| Cooperative lease for offline configuration session | Offline PASS |
| Actual connected identity, runtime role binding and active-task interlock | OPEN |
| Same physical vehicle across indoor and outdoor profiles | OPEN |
| SITL, real vehicle tests, verified calibration and safety authorization | NOT RUN |

### Review findings and integration gates

1. The role snapshot digest covers the exported vehicle configuration, not the contents of externally referenced calibration files, geometry, geofences or parameter backups. The inspection tool labels declarations unverified. A later runtime must independently track all applicable configuration versions and localization validity; no digest here is a flight authorization.
2. Current schema assigns exactly one environment to each profile and globally reserves IDs/endpoints even when disabled. Shared physical identity across multiple environments needs an explicit model in Phase 3, not duplicated conflicting vehicle identities.
3. The old run_formation_mission.py and run_formation_live.py still rely on fixed pair/endpoint checks. Do not remove these safeguards based on the offline model. Actual runtime integration and identity/availability checks are outstanding and belong to the unified runtime validation in Phase 5, then SITL and hardware gates.
4. Journal locks are advisory and per local path; all writers must cooperate, the trusted directory and lock files must be controlled, and old clients/direct filesystem edits bypass them. Authentication, real task lifecycle binding, managed path policy and history retention remain service-level work. Registry properties are read-only publicly, not a hostile-code security boundary. The declaration inspector accepts arbitrary-size Python integers as numeric metadata; representability and physical bounds must be checked before use as localization input.
5. Additional profile metadata (physical dimensions, geometry, motion/safety configuration, parameter backup references, acceptance records) is incomplete and belongs to their corresponding later phases. The schema remains provisional. The historical 3000 ms freshness settings remain unapproved for final flight acceptance.

Decision: freeze the tested Phase 2 **offline configuration foundation** at the code SHA above. Do not label full runtime integration or V1 flight capability complete. No further splitting of the basic configuration phase is required to start the independent offline localization work. The next development priority is Phase 3 offline localization design/validation, preserving the existing flight paths and addressing the multi-environment identity/configuration model. Full Phase 2 integration gate remains open until the runtime/SITL acceptance evidence exists. Do not merge to main or authorize real flight on this basis.

This closure changes documentation only. No new flight tests, production configuration modifications, or source behavior changes.
