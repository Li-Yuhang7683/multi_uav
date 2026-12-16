# V1 Phase 4.1 — offline compound geometry declarations

Base: e207171051fc494075cd91addd52b5bfb72aedec. Phase 3 final documentation CI 49727982123 succeeded. Phase 2 and Phase 3 offline foundations accepted, actual runtime integration remains open.

Defines immutable BoxComponent, BodyEnvelope and EnvelopeCatalog. Each component has independent full side lengths (meters), center offset in declared BODY_FLU, component-to-body unit quaternion in w,x,y,z order and explicit purpose. BODY_FLU means forward/left/up, not PX4 FRD; body reference label is not a measured origin. No implicit pose conversion. Each aircraft owns its geometry by stable vehicle ID independent of leader/follower proposal. Multiple boxes remain separate declarations; no automatic merge, collision analysis or geometry-to-world transform in this increment.

Physical occupancy, protection and virtual interaction are distinct purposes. At least one physical occupancy declaration required; that declaration is not evidence of complete physical coverage. Virtual volumes grant no overlap or flight permission. No actual aircraft dimensions, interaction clearances or operational settings are supplied. Existing separation, safety monitor and target guard are unchanged. The new model is not integrated into live navigation, PX4 fences or rendering.

Tests use synthetic unit-scale geometry only and cover composite dimensions/offsets, separate purposes, per-component rotation, invalid numeric and structural fields, immutability, role swaps, registry and disabled/missing/duplicate references. Seven new tests. CI/local acceptance pending.

Remaining Phase 4: site-fixed geofence declarations, offline geometry inspection and visualization consistency, explicit virtual-vs-physical semantics without permissions inferred from geometry, versioned interchange and consolidated review. No real flight authorization, no third-party dependencies.
