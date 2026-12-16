"""Synthetic geometry declaration regressions. No operational dimensions."""
from dataclasses import FrozenInstanceError, replace
import math
import unittest

from geometry.models import BoxComponent, BodyEnvelope, EnvelopeCatalog
from state.vehicle_state import Vector3, Quaternion
from vehicles.profiles import VehicleProfile, VehicleRegistry, FormationBinding


def box(name, purpose="PHYSICAL_OCCUPANCY"):
    # Arbitrary unit-scale geometric fixture, not a physical aircraft model.
    return BoxComponent(name, purpose, Vector3(2, 3, 4), Vector3(0, 0, 0),
                        Quaternion(1, 0, 0, 0))


class GeometryTests(unittest.TestCase):
    def setUp(self):
        profiles = tuple(VehicleProfile(
            f"id-{i}", f"candidate-{i}", i, 1, f"192.0.2.{i}",
            14550, 15000+i, True, "sitl"
        ) for i in (1, 2, 3))
        self.registry = VehicleRegistry(profiles, source_system_id=245)
        self.lower = box("lower")
        self.upper = replace(box("upper"), size_m=Vector3(1, 1, 1),
                             center_m=Vector3(0, 0, 2.5))
        self.envelope = BodyEnvelope("id-1", "declared-origin", "BODY_FLU",
                                    (self.lower, self.upper))
        self.other = BodyEnvelope("id-2", "declared-origin", "BODY_FLU",
                                 (box("single"),))
        self.catalog = EnvelopeCatalog((self.envelope, self.other))

    def test_composite_independent_size_and_offset(self):
        self.assertEqual(len(self.envelope.components), 2)
        self.assertEqual(self.envelope.components[0].size_m, Vector3(2,3,4))
        self.assertEqual(self.envelope.components[1].size_m, Vector3(1,1,1))
        self.assertEqual(self.envelope.components[1].center_m, Vector3(0,0,2.5))
        self.assertEqual(self.envelope.by_purpose("PHYSICAL_OCCUPANCY"),
                         (self.lower,self.upper))

    def test_component_purposes_are_distinct(self):
        protection = box("padding","PROTECTION")
        virtual = box("virtual","VIRTUAL_INTERACTION")
        envelope = replace(self.envelope, components=(self.lower,protection,virtual))
        self.assertEqual(envelope.by_purpose("PHYSICAL_OCCUPANCY"),(self.lower,))
        self.assertEqual(envelope.by_purpose("PROTECTION"),(protection,))
        self.assertEqual(envelope.by_purpose("VIRTUAL_INTERACTION"),(virtual,))
        with self.assertRaises(ValueError):
            replace(envelope, components=(virtual,protection))
        with self.assertRaises(ValueError):
            envelope.by_purpose("ALLOW_COLLISION")

    def test_independent_orientation(self):
        q = Quaternion(math.sqrt(0.5),0,0,math.sqrt(0.5))
        rotated = replace(self.upper,orientation_wxyz=q)
        self.assertEqual(rotated.orientation_wxyz,q)
        self.assertEqual(self.lower.orientation_wxyz,Quaternion(1,0,0,0))

    def test_invalid_sizes_offsets_and_rotations(self):
        for changes in (
            {"size_m":Vector3(0,1,1)}, {"size_m":Vector3(-1,1,1)},
            {"size_m":Vector3(True,1,1)}, {"size_m":Vector3(float("inf"),1,1)},
            {"center_m":Vector3(float("nan"),0,0)}, {"center_m":Vector3(10**400,0,0)},
            {"orientation_wxyz":Quaternion(0,0,0,0)},
            {"orientation_wxyz":Quaternion(2,0,0,0)},
            {"orientation_wxyz":Quaternion(True,0,0,0)},
            {"orientation_wxyz":Quaternion(float("nan"),0,0,0)},
            {"purpose":"UNKNOWN"}, {"component_id":""},
        ):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                replace(self.lower, **changes)

    def test_envelope_validation_and_immutability(self):
        for changes in (
            {"components":()}, {"components":(self.lower,self.lower)},
            {"components":[self.lower]}, {"body_axes":"FRD"},
            {"body_reference":""}, {"vehicle_id":""},
        ):
            with self.subTest(changes=changes),self.assertRaises(ValueError):
                replace(self.envelope, **changes)
        with self.assertRaises(FrozenInstanceError):
            self.envelope.vehicle_id = "id-2"
        with self.assertRaises(FrozenInstanceError):
            self.lower.size_m = Vector3(1,1,1)

    def test_role_swap_does_not_reassign_geometry(self):
        binding = FormationBinding("id-1","id-2","sitl")
        for proposal in (binding,binding.swapped(self.registry)):
            leader,follower = proposal.resolve(self.registry)
            for profile in (leader,follower):
                envelope = self.catalog.resolve(self.registry,vehicle_id=profile.vehicle_id)
                self.assertEqual(envelope.vehicle_id,profile.vehicle_id)
        self.assertEqual(self.catalog.resolve(self.registry,vehicle_id="id-1"),self.envelope)
        self.assertEqual(self.catalog.resolve(self.registry,vehicle_id="id-2"),self.other)

    def test_catalog_rejects_unknown_duplicate_missing_and_disabled(self):
        with self.assertRaises(ValueError):
            EnvelopeCatalog((self.envelope,self.envelope))
        with self.assertRaises(ValueError):
            EnvelopeCatalog((replace(self.envelope,vehicle_id="unknown"),)).validate_registry(self.registry)
        with self.assertRaises(ValueError):
            self.catalog.resolve(self.registry,vehicle_id="id-3")
        disabled = VehicleRegistry(tuple(
            replace(p,enabled=False) if p.vehicle_id=="id-1" else p
            for p in self.registry.profiles.values()),source_system_id=245)
        with self.assertRaises(ValueError):
            self.catalog.resolve(disabled,vehicle_id="id-1")


if __name__ == "__main__":
    unittest.main(verbosity=2)
