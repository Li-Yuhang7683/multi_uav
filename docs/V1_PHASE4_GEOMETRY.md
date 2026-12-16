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
