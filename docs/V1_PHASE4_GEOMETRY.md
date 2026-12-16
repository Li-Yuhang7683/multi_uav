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
