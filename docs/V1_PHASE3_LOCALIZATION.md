# V1 Phase 3.1 — offline localization contracts

Base: 9c52a36166702e9e23ca991b2244d00fa4d0edef. Phase 2 offline configuration foundation closed; runtime integration remains open. Phase 2 closure CI 49720471754 succeeded.

This increment defines explicit named mission frames (meters, Z up), separate per-vehicle/site localization declarations, and a non-authorizing read-only observation record. Indoor uses WORLD_FLU/site-relative height; outdoor uses ENU and an explicit underlying ellipsoid/orthometric/unknown height reference. Unknown height is metadata, never a valid altitude or AGL. SITL uses declared axes and site-relative height. An origin reference is not a measured origin. No RTK coordinates or flight-ready quality are invented. The observation model accepts fused PX4 source labels or synthetic data, optional vectors and reset counter, and a ground monotonic receive timestamp; it does not consume live messages or validate EKF state.

The companion catalog is versioned independently of the existing V1 vehicle journal, allows a single stable vehicle ID to reference multiple physical sites, and separates SITL identities. Selection requires explicit frame ID; disabled profiles and unknown references reject. Legacy migration only copies existing references for a matching environment, and catalog round-trip is strict. The catalog hash covers declarations only, not referenced files. No automatic role-binding changes, persistence integration, live localization or environment switch. Existing legacy configuration and flight paths unchanged.

Tests cover one identity with indoor/outdoor declarations, strict catalog round-trip and deterministic declaration hash, bad declarations, SITL separation, invalid observations, and existing NED/ENU transform round-trip. CI/local results pending.

Remaining Phase 3 work: actual origin/height reference data model, offline geodetic and transform validation, external reference content versioning, common state and localization quality/reset/freshness semantics with independent offline fixtures. Actual PX4 message/adapter integration and flight acceptance remain later gated work. No new dependencies.

## Phase 3.1 closure (2026-12-16)

User local transcript at `07058121d3327e68bbe493453c27b44a173c87dc` confirms exact SHA, Python 3.10.12, pip check, seven localization tests and 11/11 offline entries, marker `[PASS] PHASE 3.1 LOCAL VERIFICATION`. [CI 49722914896](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49722914896) succeeded.

## Phase 3.2 — offline geographic reference validation and content fingerprints

Added explicit WGS84 geodetic point and geographic origin declarations. Mission, EKF and home references are distinguished; a mission tangent frame cannot silently use a home/EKF reference. Pure ECEF/ENU math is an offline geographic inspection utility, not a PX4 local origin adapter. Only explicitly ellipsoidal height is accepted for conversion. Orthometric/unknown height is rejected, no geoid model or AGL conversion supplied. Polar tangent frames rejected. ENU Z is a tangent-plane component, not an altitude or clearance guarantee. No real origin coordinates, trajectory or device connection.

Reference manifest hashes supplied nonempty origin/calibration bytes plus the catalog digest. Missing/extra references reject. Byte-level fingerprint only, not authenticated provenance, atomic capture of external files, or calibration validity. Caller remains responsible for acquiring trusted bytes. No integration into existing mission snapshot, store or flight code.

Eight synthetic offline tests cover WGS84 axis fixtures, ENU/ECEF round-trip, reference-kind separation, altitude/type failures and content fingerprint change detection. No dependencies added. CI/local acceptance pending. Remaining: indoor/outdoor observation adapters, source/session validity, actual EKF-origin evidence and runtime integration. No flight authorization.

## Phase 3.2 closure (2026-12-16)

User WSL transcript at `890ea97b8b003b8828e7663363b288dbf5f5865b`: exact SHA and pip check, eight reference/geodesy tests and 12/12 offline entries passed, marker `[PASS] PHASE 3.2 LOCAL VERIFICATION`. [CI 49726709345](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49726709345) succeeded.

## Phase 3.3 — offline recorded observation adapters

Read-only adapters share LocalizationObservation. Indoor adapter inspects a coherent recorded VehicleState.world rather than reapplying a transform. Checks declared axes, configured identity metadata, legacy calibration reference, transform flag and position presence. The existing world state lacks a named origin/session content fingerprint; the caller must supply coherent records and matching site provenance. No activation, no claim of observed identity or verified origin. Existing estimator position flags can downgrade the report only, not authorize it. The recorded reset value has no freshness guarantee at this stage.

Outdoor adapter accepts an explicitly geodetic recorded fused or synthetic position, rejects raw GNSS labels and mismatched reference/datum, and uses the Phase 3.2 inspection math to express it in the declared mission ENU. No live decoder, velocity inference, heading, RTK quality inference, PX4 local NED origin mapping or control API. Unknown/orthometric heights remain unsupported for conversion. Both adapters are for offline inspection; no navigation/flight path is connected. Timestamp/reset freshness and session validity policy are outstanding for Phase 3.4.

Eight synthetic tests cover legacy world snapshot preservation, mismatched identity/axes/calibration, missing data, unknown flags, shared identity and common observation type, wrong geographic origin and datum, raw GNSS rejection, and disabled profiles. No real coordinates or hardware tests. CI/local acceptance pending.

## Phase 3.3 closure (2026-12-16)

User WSL transcript at `488a1455ed7d8e6d62f6e8fe7d71999ba0fd2725`: exact SHA and pip check, eight adapter tests and 13/13 offline entries passed, marker `[PASS] PHASE 3.3 LOCAL VERIFICATION`. [CI 49727150295](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49727150295) succeeded.

## Phase 3.4 — offline localization diagnostics

Added separate recorded-stream diagnostic context (identity, frame, source, session, clock label, reference digest and expected reset counter), separately timestamped recorded estimator/reset evidence, and explicit age limits. Missing/future/stale data, unknown or false position flags, duplicate/backward observation time, backward inspection time, identity/context change and reset mismatch produce latched diagnostic faults. No-anomaly result remains UNVERIFIED; never a readiness or execution permission. No automatic recovery or control interface. No existing timeout settings changed. Explicit limits in tests are synthetic nanosecond values only, not flight-approved thresholds. A new inspector is required for a separate recorded session.

This is single-threaded offline diagnostics, not a live interlock. Source/session/clock/digest labels and flags are supplied by the caller, not authenticated or automatically collected from PX4. The observation type itself does not carry session/digest/clock provenance; the evidence context is an independent declaration and cannot prove association with a sample. Actual evidence acquisition, clock/source provenance, estimator and RTK quality, attitude and origin mapping, managed reference snapshot, runtime fault enforcement and hardware acceptance remain outstanding. No flight code, settings, network or dependencies changed.

Eight synthetic tests exercise exact age boundaries, clock mismatch/future samples, duplicate/backward timestamps, latch behavior, identity/reference/reset mismatch, missing data, flags and invalid metadata. CI/local acceptance pending.

## Phase 3.4 closure and Phase 3.5 consolidated review (2026-12-16)

User WSL transcript at `57755afea9acf591d4b032aee08937dfb675959e`: exact SHA, clean initial worktree, pip check, eight diagnostics tests and 14/14 allowlisted offline entries passed, marker `[PASS] PHASE 3.4 LOCAL VERIFICATION`. Cloud [run 49727673902](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49727673902), job 153185994947, independently succeeded at the same code SHA. Logs confirm 65 unittest cases across ten unittest entry points, including 31 new localization cases (7 + 8 + 8 + 8), plus four script regression entries. These are not hardware or system-level flight validation.

Reviewed the six new localization production modules and the changed-file inventory relative to Phase 2 closure `9c52a36166702e9e23ca991b2244d00fa4d0edef`. This targeted review is not a full repository audit. Phase 3 changes only localization package, tests, offline runner and documentation; legacy state, communication, flight configuration and control paths unchanged.

| Acceptance item | Result |
| --- | --- |
| Named mission frames, height metadata and one identity/multiple site declarations | Offline PASS |
| Strict catalog interchange and identity/reference validation | Offline PASS |
| WGS84/ECEF/ENU synthetic mathematics and reference-kind separation | Offline PASS |
| External reference byte fingerprints | Offline PASS |
| Read-only indoor/outdoor recorded observation adapters | Offline PASS |
| Explicit age/flag/reset/context checks and latched diagnostic faults | Offline PASS |
| Actual PX4 source/session/origin evidence and full position/velocity/attitude/quality state | OPEN |
| Outdoor ellipsoid-height availability and orthometric/geoid reconciliation | OPEN |
| Runtime task snapshot, fault enforcement and integrated environment selection | OPEN |
| SITL, RTK field accuracy, MoCap real-data verification | NOT RUN |

### Review findings and integration gates

- Companion catalog is separate from the vehicle configuration journal. The old FormationBinding still requires the legacy per-profile environment. The new catalog only allows declaration selection; a unified runtime binding and atomic reference snapshot are not implemented.
- Reference digest covers caller-supplied bytes and declared catalog, not authenticated evidence or atomic external file acquisition. The indoor adapter cannot establish actual site provenance from the existing world state; two sites could use the same axes and calibration reference. Observation records lack a directly bound session/clock/reference digest. Independently supplied evidence labels cannot prove that association.
- Outdoor adapter only accepts explicit ellipsoidal coordinates. PX4 message source/units/height-datum availability and EKF origin must be verified, not inferred from raw RTK or Home. No geoid conversion, outdoor velocity/attitude, RTK quality or actual local-NED mapping exists. The tangent-plane math has no approved operational distance or physical bounds; finite values alone do not imply plausible coordinates.
- Diagnostic evidence is caller-supplied; no actual estimator validity/attitude, RTK quality or reset semantics are established. Duplicate/backward checks refer to the last nonfaulted observation, not a complete per-message history. Evidence timestamps are checked for age but not independently tracked for monotonic progression. Caller must supply coherent ordered records on a single clock. No-anomaly is explicitly unverified, not a safety authorization. Latch does not enforce flight behavior.
- Existing historical freshness thresholds remain unchanged and unapproved for final flight acceptance. All new tests are synthetic offline; no actual MAVLink decoding or SITL/real-device test was performed.

Decision: freeze the Phase 3 offline localization foundation at the tested code SHA above. Continue independent Phase 4 offline geometry and visualization data definitions; actual runtime localization integration remains an open Phase 5 gate, with subsequent SITL/hardware acceptance. Phase 4 must preserve the distinction between physical occupancy, protection volumes, virtual interaction zones and site-fixed geofences. Existing separation checks must not be relaxed or replaced by visualization. No merge to main or flight authorization from this closure.

This closure modifies documentation only. No additional production behavior, live test or configuration change.
