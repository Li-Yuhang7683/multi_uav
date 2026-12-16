# Phase 2.1 — offline vehicle identity and role proposal

Base: a57df9e0149e9ecfd4f5cdf5ba37a7c7960e5706 (Phase 1 closed with user local evidence).

This increment introduces immutable configuration records, a registry and a two-vehicle role proposal, plus read-only migration of existing indoor and single-vehicle SITL JSON. Stable IDs initially preserve legacy names. Names and role are separate fields. The registry reserves identities and endpoints even for disabled profiles, a deliberately conservative configuration policy; one profile has one environment in this first schema. No network, actual identity verification, active mission change, calibration activation, flight authorization, or real vehicle command is provided. Existing live entry points remain unchanged.

Validation includes malformed fields, duplicate identities/ports/endpoints, disabled or mismatched environment, two distinct candidates, swapping and replacement, read-only legacy migration. The existing five offline entries remain in the allowlist. CI passed; local results pending.

Remaining Phase 2: versioned persisted schema/round-trip and explicit migration workflow, identity/availability evidence and configuration lifecycle, audited role binding integration with existing runtime in offline tests. No physical execution permitted on the basis of configuration validation. Phase 2 is not complete.

## CI evidence (2026-12-16)

[Run 49710005160](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49710005160), code commit `1ce65ed9d6105d16bcafe82accdd1520f0a9f9cd`, job 153127958585: success. Six registry unit tests passed and all five Phase 1 entry points passed. Final runner summary: `Offline regression: 6/6 passed`. Local WSL execution of Phase 2.1 is pending. This is offline-only evidence.
