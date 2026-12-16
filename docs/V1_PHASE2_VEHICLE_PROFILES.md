# Phase 2.1 — offline vehicle identity and role proposal

Base: a57df9e0149e9ecfd4f5cdf5ba37a7c7960e5706 (Phase 1 closed with user local evidence).

This increment introduces immutable configuration records, a registry and a two-vehicle role proposal, plus read-only migration of existing indoor and single-vehicle SITL JSON. Stable IDs initially preserve legacy names. Names and role are separate fields. The registry reserves identities and endpoints even for disabled profiles, a deliberately conservative configuration policy; one profile has one environment in this first schema. No network, actual identity verification, active mission change, calibration activation, flight authorization, or real vehicle command is provided. Existing live entry points remain unchanged.

Validation includes malformed fields, duplicate identities/ports/endpoints, disabled or mismatched environment, two distinct candidates, swapping and replacement, read-only legacy migration. The existing five offline entries remain in the allowlist. Actual CI and local results pending.

Remaining Phase 2: versioned persisted schema/round-trip and explicit migration workflow, identity/availability evidence and configuration lifecycle, audited role binding integration with existing runtime in offline tests. No physical execution permitted on the basis of configuration validation. Phase 2 is not complete.
