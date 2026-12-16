"""Content fingerprints for offline configuration inspection.

References and supplied bytes are not evidence of authenticity or calibration.
No filesystem paths are opened by this module.
"""
from hashlib import sha256
from vehicles.configuration import encode_json
from .configuration import LocalizationCatalog, catalog_digest
from .models import identifier


def reference_manifest(catalog, contents):
    """Fingerprint exactly the origin/calibration references in a catalog.

    Keys are (kind, ref); kinds are separate namespaces. Reject missing and
    unexpected entries instead of silently dropping them. A caller must supply
    actual bytes from a trusted source, not an already claimed digest.
    """
    if not isinstance(catalog, LocalizationCatalog) or not isinstance(contents, dict):
        raise ValueError("Expected catalog and reference contents")
    expected = {("origin", f.origin_ref) for f in catalog.frames}
    expected.update(("calibration", a.calibration_ref) for a in catalog.assignments
                    if a.calibration_ref is not None)
    if set(contents) != expected:
        raise ValueError("Missing or unexpected reference content")
    records = []
    for kind, name in sorted(expected):
        identifier(name, "reference")
        data = contents[kind, name]
        if type(data) is not bytes or not data:
            raise ValueError("Expected nonempty reference bytes")
        records.append({"kind": kind, "ref": name,
                        "sha256": sha256(data).hexdigest()})
    return {"schema_version": 1, "catalog_sha256": catalog_digest(catalog),
            "references": records}


def reference_digest(catalog, contents):
    return sha256(encode_json(reference_manifest(catalog, contents)).encode("utf-8")).hexdigest()
