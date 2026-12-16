"""Offline localization declarations and observation contract regressions."""
from dataclasses import replace
from pathlib import Path
import unittest

from vehicles.configuration import migrate_configuration, parse_json, encode_json
from localization.models import MissionFrame, LocalizationAssignment, LocalizationObservation
from localization.configuration import (LocalizationCatalog, from_legacy_registry,
                                         export_catalog, import_catalog, catalog_digest)
from state.vehicle_state import Vector3
from state.coordinate_transform import CoordinateTransform

ROOT = Path(__file__).resolve().parents[1]


def fixture(folder="config", env="indoor_mocap"):
    vehicle_path = ROOT / folder / "vehicles.json"
    transform_path = ROOT / folder / "transforms.json"
    config = migrate_configuration(parse_json(vehicle_path.read_bytes()),
                                   parse_json(transform_path.read_bytes()),
                                   environment=env)
    frame = MissionFrame("test-site", env, "WORLD_FLU", "declared-origin", "SITE_RELATIVE")
    return config.registry, from_legacy_registry(config.registry, frame)


class LocalizationTests(unittest.TestCase):
    def test_indoor_migration_and_same_identity_outdoors(self):
        reg, indoor = fixture()
        outdoor = MissionFrame("outside", "outdoor_rtk", "ENU", "rtk-origin", "UNKNOWN")
        p = reg.get("body_4")
        catalog = LocalizationCatalog(indoor.frames + (outdoor,), indoor.assignments + (
            LocalizationAssignment(p.vehicle_id, outdoor.frame_id),))
        self.assertEqual(catalog.resolve(reg, vehicle_id=p.vehicle_id,
                                         frame_id="test-site")[1].calibration_ref, "body_4")
        self.assertIsNone(catalog.resolve(reg, vehicle_id=p.vehicle_id,
                                          frame_id="outside")[1].calibration_ref)
        self.assertEqual(reg.get(p.vehicle_id), p)
        self.assertEqual(len(reg.profiles), 2)
        self.assertEqual(p.environment, "indoor_mocap")
        with self.assertRaises(ValueError):
            catalog.resolve(reg, vehicle_id="body_5", frame_id="outside")

    def test_catalog_roundtrip_and_digest(self):
        reg, catalog = fixture()
        encoded = export_catalog(catalog)
        loaded = import_catalog(encoded, reg)
        self.assertEqual(export_catalog(loaded), encoded)
        self.assertEqual(catalog_digest(loaded), catalog_digest(catalog))
        reversed_catalog = replace(catalog, assignments=tuple(reversed(catalog.assignments)))
        self.assertEqual(catalog_digest(reversed_catalog), catalog_digest(catalog))
        changed = replace(catalog, frames=(replace(catalog.frames[0], origin_ref="new-origin"),))
        self.assertNotEqual(catalog_digest(changed), catalog_digest(catalog))

    def test_invalid_catalogs_and_unknown_identity(self):
        reg, catalog = fixture()
        for change in (
            lambda d: d.update(schema_version=True),
            lambda d: d.update(schema_version=2),
            lambda d: d["frames"].append(d["frames"][0]),
            lambda d: d["assignments"].append(d["assignments"][0]),
            lambda d: d["assignments"][0].update(vehicle_id="missing"),
            lambda d: d["assignments"][0].update(frame_id="missing"),
            lambda d: d["frames"][0].update(extra=1),
        ):
            value = parse_json(export_catalog(catalog))
            change(value)
            with self.subTest(value=value), self.assertRaises(ValueError):
                import_catalog(encode_json(value), reg)

    def test_simulation_identity_separate(self):
        reg, catalog = fixture("config/sitl", "sitl")
        self.assertEqual(catalog.resolve(reg, vehicle_id="sim_1", frame_id="test-site")[0].environment,
                         "sitl")
        outdoor = MissionFrame("out", "outdoor_rtk", "ENU", "origin", "ELLIPSOID")
        wrong = LocalizationCatalog((outdoor,), (LocalizationAssignment("sim_1","out"),))
        with self.assertRaises(ValueError):
            wrong.validate_registry(reg)

    def test_frames_require_explicit_conventions(self):
        for args in (
            ("indoor_mocap", "ENU", "SITE_RELATIVE"),
            ("outdoor_rtk", "WORLD_FLU", "ELLIPSOID"),
            ("outdoor_rtk", "ENU", "AGL"),
            ("outdoor_rtk", "ENU", "SITE_RELATIVE"),
        ):
            with self.subTest(args=args), self.assertRaises(ValueError):
                MissionFrame("site", args[0], args[1], "origin", args[2])

    def test_observation_rejects_invalid_types(self):
        sample = LocalizationObservation("id-a", "site", "SYNTHETIC", 123,
                                         Vector3(1,2,3), Vector3(0,0,0), 0)
        self.assertEqual(sample.quality, "UNVERIFIED")
        for changes in (
            {"received_ns":True}, {"received_ns":-1}, {"source":"RAW_GNSS"},
            {"reset_counter":False}, {"quality":"VALID"},
            {"position_m":Vector3(float("nan"),0,0)},
            {"position_m":Vector3(10**400,0,0)}, {"velocity_mps":Vector3(True,0,0)},
        ):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                replace(sample, **changes)

    def test_existing_transform_math_roundtrip(self):
        # Existing pure math only; no localization origin or flight validation.
        transform = CoordinateTransform.from_ned(Vector3(10,20,30))
        point = Vector3(2,3,-4)
        world = transform.local_to_world_position(point)
        for actual, expected in zip(world.as_tuple(), (13,22,34)):
            self.assertAlmostEqual(actual, expected)
        for actual, expected in zip(transform.world_to_local_position(world).as_tuple(), point.as_tuple()):
            self.assertAlmostEqual(actual, expected)
        velocity = transform.local_to_world_velocity(Vector3(2,3,-4))
        for actual, expected in zip(velocity.as_tuple(), (3,2,4)):
            self.assertAlmostEqual(actual, expected)


if __name__ == "__main__":
    unittest.main(verbosity=2)
