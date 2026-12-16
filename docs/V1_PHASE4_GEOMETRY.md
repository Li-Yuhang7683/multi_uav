# V1 Phase 4.1 — offline compound geometry declarations

Base: e207171051fc494075cd91addd52b5bfb72aedec. Phase 3 final documentation CI 49727982123 succeeded. Phase 2 and Phase 3 offline foundations accepted, actual runtime integration remains open.

Defines immutable BoxComponent, BodyEnvelope and EnvelopeCatalog. Each component has independent full side lengths (meters), center offset in declared BODY_FLU, component-to-body unit quaternion in w,x,y,z order and explicit purpose. BODY_FLU means forward/left/up, not PX4 FRD; body reference label is not a measured origin. No implicit pose conversion. Each aircraft owns its geometry by stable vehicle ID independent of leader/follower proposal. Multiple boxes remain separate declarations; no automatic merge, collision analysis or geometry-to-world transform in this increment.

Physical occupancy, protection and virtual interaction are distinct purposes. At least one physical occupancy declaration required; that declaration is not evidence of complete physical coverage. Virtual volumes grant no overlap or flight permission. No actual aircraft dimensions, interaction clearances or operational settings are supplied. Existing separation, safety monitor and target guard are unchanged. The new model is not integrated into live navigation, PX4 fences or rendering.

Tests use synthetic unit-scale geometry only and cover composite dimensions/offsets, separate purposes, per-component rotation, invalid numeric and structural fields, immutability, role swaps, registry and disabled/missing/duplicate references. Seven new tests. CI/local acceptance pending.

Remaining Phase 4: site-fixed geofence declarations, offline geometry inspection and visualization consistency, explicit virtual-vs-physical semantics without permissions inferred from geometry, versioned interchange and consolidated review. No real flight authorization, no third-party dependencies.

## Phase 4.1 closure (2026-12-16)

User WSL transcript at `05be1bcdf479302c077d0f418c2f476163e335e3`: exact SHA, Python 3.10.12, pip check, seven geometry tests and 15/15 offline entries passed, marker `[PASS] PHASE 4.1 LOCAL VERIFICATION`. [CI 49728226966](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49728226966) succeeded.

## Phase 4.2 — site-fixed fence declarations

Adds immutable rectangle, circle and simple (including concave) polygon footprints extruded by an explicit mission Cartesian Z interval. Polygon uses exact rational predicates on represented inputs for validation, implicit closure, either winding; rejects duplicate vertices, self-intersection/touch, collinear adjacent triples and degenerate area. Maximum 256 vertices is a provisional complexity bound, not an operational limit. No holes or polygon unions computed.

Region declares mission ID, frame ID, inclusion/exclusion kind, optional stable aircraft ID (None = task scope). The catalog checks frame and aircraft assignment references against Phase 3 catalog and registry; selection returns all matching task and aircraft declarations without combining or authorizing them. Missing selection and disabled vehicles reject. No point membership, overlap permission, swept-volume check, margin, boundary or composition semantics yet. Height interval is mission Cartesian Z, not MSL or AGL. No geographic lat/lon import, actual site values, or PX4 fence uploads. Existing FlightBounds and all flight safeguards unchanged.

Seven synthetic tests cover footprint types, concavity/winding, malformed topology, invalid dimensions/height/scope, task versus aircraft selection, missing/duplicate references and disabled profiles. CI/local acceptance pending. No dependencies added.

## Phase 4.2 closure (2026-12-16)

User WSL transcript at `33a8827a974f9a285a4e52a06dced9a26199a151`: exact SHA, pip check, seven fence tests and 16/16 offline entries passed, marker `[PASS] PHASE 4.2 LOCAL VERIFICATION`. [CI 49728635909](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49728635909) succeeded.

## Phase 4.3 — offline point inspection

Adds exact rational point classification on represented numeric inputs for rectangle, circle, simple concave polygon and vertical Z intervals; boundary is distinct from interior. Conservative provisional composition: union of strict interiors within each scope; intersection across task/aircraft scopes that declare inclusions. At least one inclusion required across scopes. Exclusion interior or boundary always reports a violation. A boundary of one inclusion may be within the strict interior of another in the same scope; touching-only union seams are not accepted. Scope selection uses existing explicit mission/frame/vehicle references.

Output is a read-only point report: POINT_CONSTRAINT_VIOLATION or POINT_MATCH_UNVERIFIED. The latter is not a clearance or authorization. Missing/invalid references or coordinates raise rather than return a match. Exact predicates apply to represented values, not measured accuracy, tolerance or uncertainty. No body volume or swept-trajectory inspection, physical margin, pose validation, real geofence projection, live enforcement or PX4 upload. Existing FlightBounds, separation checks and flight behavior unchanged. No operational dimensions/settings or dependencies added. Eight synthetic tests cover exact boundaries, concavity/winding, height, scope composition, exclusions, missing inclusion, and invalid inputs. CI/local acceptance pending. Remaining offline geometry work includes inspection/visualization of declared body components, separation of virtual/physical semantics, and versioned configuration; full runtime integration remains gated.

## Phase 4.3 closure and Phase 4.4 scope correction (2026-12-16)

User WSL transcript at `d87246f31b617ada565da9b07f63e4e0b446cd96`: exact SHA, pip check, eight fence inspection tests and 17/17 offline entries passed, marker `[PASS] PHASE 4.3 LOCAL VERIFICATION`. [CI 49729487038](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49729487038) succeeded.

User clarified that each aircraft needs only one compound rigid safety envelope, with independently sized/positioned/oriented box components (e.g. a larger lower box and smaller upper box). Separate physical/protection/virtual purposes and special overlap permissions are not needed. This correction supersedes earlier Phase 4.1 purpose-class descriptions and the corresponding original handover requirements. Removed BoxComponent.purpose, PURPOSES, and BodyEnvelope.by_purpose; all boxes now belong to the same envelope. No persisted envelope schema has been implemented; this is an intentional pre-release API change. Updated geometry tests, including rejection of the removed purpose field. The previously requested independent site-fixed geographic fences are retained; no additional body zones. Existing flight safeguards unchanged. No operational geometry, clearance, or runtime collision decisions supplied. Remaining work: offline visualization geometry data and versioned interchange; actual live safety integration requires independent validation. CI/local acceptance of correction pending.

## Phase 4.4 closure and Phase 4.5A — local display data (2026-12-16)

User WSL transcript at `20535f5d87ffdb584e80f36d9925f6ab02bd3085`: exact SHA, pip check, seven simplified geometry tests and 17/17 offline entries passed, marker `[PASS] PHASE 4.4 SIMPLIFIED GEOMETRY`. [CI 49731412425](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49731412425) succeeded.

Adds body-local display vertices for each box with shared edge connectivity and explicit aircraft/body reference. The component quaternion rotates its local corners into declared BODY_FLU before center translation. Near-unit accepted quaternions are normalized for preview. Boxes remain independent, not replaced by an overall bounding box. Reject nonfinite or collapsed display coordinates. No new region categories, no real aircraft measurements, no world pose/telemetry association, collision decisions, operational clearance, trajectory or control interface. This is display data only, not actual Rerun integration. Six synthetic tests cover corners/edges, separate components, rotation/offset, quaternion sign equivalence, immutability and invalid/unrepresentable coordinates. CI/local acceptance pending. Next: versioned configuration interchange and consolidated review. Existing live safeguards unchanged.

## Phase 4.5A closure and Phase 4.5B — versioned geometry interchange (2026-12-16)

User WSL transcript at `d078d29af1334723413303de054cc49f2a176d11`: exact SHA, pip check, six display tests and 18/18 offline entries passed, marker `[PASS] PHASE 4.5A LOCAL VERIFICATION`. [CI 49731928507](https://github.com/Li-Yuhang7683/multi_uav/actions/runs/49731928507) succeeded.

Adds strict schema version 1 JSON import/export for one compound envelope per aircraft and site-fixed rectangle/circle/polygon fence declarations. Each box stores full size XYZ, center XYZ in declared BODY_FLU, and component-to-body quaternion WXYZ. All components have the same safety-envelope semantics; removed purpose fields reject. No real geometry or demo settings imported. WebUI requirement: independently edit all three dimensions, all three translation coordinates and all three rotation degrees of freedom for every component, with optional reference-component relative editing converted to the common body reference. Retain each box rather than using a single bounding volume as a final geometry representation.

The bundle checks the Phase 3 localization declaration digest plus aircraft/frame references. Geometry digest hashes deterministic exported JSON with list order preserved; not a canonical physical-equivalence hash. Schema version is not a revision number. No file persistence, append-only revision history, rollback, concurrent edit locking, external reference-byte provenance, or task activation in this increment. Those remain integration work; reuse Phase 2 journal patterns rather than claiming they already manage geometry. Seven synthetic tests cover roundtrip and display equality, changed dimensions/translation/rotation/fence, versions and duplicate keys, old purpose fields, invalid geometry, reference changes, and duplicate entries. CI/local acceptance pending. No flight logic changes or added dependencies.
