# V1 Phase 3.1 — offline localization contracts

Base: 9c52a36166702e9e23ca991b2244d00fa4d0edef. Phase 2 offline configuration foundation closed; runtime integration remains open. Phase 2 closure CI 49720471754 succeeded.

This increment defines explicit named mission frames (meters, Z up), separate per-vehicle/site localization declarations, and a non-authorizing read-only observation record. Indoor uses WORLD_FLU/site-relative height; outdoor uses ENU and an explicit underlying ellipsoid/orthometric/unknown height reference. Unknown height is metadata, never a valid altitude or AGL. SITL uses declared axes and site-relative height. An origin reference is not a measured origin. No RTK coordinates or flight-ready quality are invented. The observation model accepts fused PX4 source labels or synthetic data, optional vectors and reset counter, and a ground monotonic receive timestamp; it does not consume live messages or validate EKF state.

The companion catalog is versioned independently of the existing V1 vehicle journal, allows a single stable vehicle ID to reference multiple physical sites, and separates SITL identities. Selection requires explicit frame ID; disabled profiles and unknown references reject. Legacy migration only copies existing references for a matching environment, and catalog round-trip is strict. The catalog hash covers declarations only, not referenced files. No automatic role-binding changes, persistence integration, live localization or environment switch. Existing legacy configuration and flight paths unchanged.

Tests cover one identity with indoor/outdoor declarations, strict catalog round-trip and deterministic declaration hash, bad declarations, SITL separation, invalid observations, and existing NED/ENU transform round-trip. CI/local results pending.

Remaining Phase 3 work: actual origin/height reference data model, offline geodetic and transform validation, external reference content versioning, common state and localization quality/reset/freshness semantics with independent offline fixtures. Actual PX4 message/adapter integration and flight acceptance remain later gated work. No new dependencies.
