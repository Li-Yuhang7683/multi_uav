"""Offline geometry configuration interchange fixtures, not real aircraft values."""
from dataclasses import replace
import json
import math
import unittest

from state.vehicle_state import Vector3, Quaternion
from vehicles.profiles import VehicleProfile, VehicleRegistry
from localization.models import MissionFrame, LocalizationAssignment
from localization.configuration import LocalizationCatalog, catalog_digest
from geometry.models import BoxComponent, BodyEnvelope, EnvelopeCatalog
from geometry.fences import Point2, Rectangle, Circle, Polygon, FenceRegion, FenceCatalog
from geometry.configuration import GeometryConfiguration, export_geometry, import_geometry, geometry_digest
from geometry.display import envelope_display


class GeometryConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.registry = VehicleRegistry(tuple(
            VehicleProfile(f"id-{i}",f"candidate-{i}",i,1,f"192.0.2.{i}",
                           14550,15000+i,True,"sitl") for i in (1,2)
        ),source_system_id=245)
        frame = MissionFrame("site","sitl","WORLD_FLU","origin","SITE_RELATIVE")
        self.localization = LocalizationCatalog((frame,),(
            LocalizationAssignment("id-1","site"),LocalizationAssignment("id-2","site")))
        lower = BoxComponent("lower",Vector3(4,6,2),Vector3(0,0,0),Quaternion(1,0,0,0))
        upper = BoxComponent("upper",Vector3(1,2,3),Vector3(-1,2,3),
                             Quaternion(math.sqrt(.5),0,0,math.sqrt(.5)))
        self.envelope = BodyEnvelope("id-1","body-origin","BODY_FLU",(lower,upper))
        other = BodyEnvelope("id-2","other-origin","BODY_FLU",(lower,))
        shapes = (Rectangle(Point2(-5,-5),Point2(5,5)),Circle(Point2(0,0),1),
                  Polygon(tuple(Point2(x,y) for x,y in ((0,0),(3,0),(3,1),(1,1),(1,3),(0,3)))))
        self.config = GeometryConfiguration(
            EnvelopeCatalog((self.envelope,other)),
            FenceCatalog(tuple(FenceRegion(f"region-{i}","task","site",
                "INCLUSION" if i==0 else "EXCLUSION",shape,0,4,
                None if i==0 else "id-1") for i,shape in enumerate(shapes))),
            catalog_digest(self.localization))

    def export(self,config=None):
        return export_geometry(self.config if config is None else config,self.localization,self.registry)

    def load(self,data):
        return import_geometry(data,self.localization,self.registry)

    def digest(self,config):
        return geometry_digest(config,self.localization,self.registry)

    def test_roundtrip_all_shapes_and_independent_component_pose(self):
        data = self.export()
        loaded = self.load(data)
        self.assertEqual(loaded,self.config)
        self.assertEqual(self.export(loaded),data)
        self.assertEqual(envelope_display(loaded.envelopes.envelopes[0]),
                         envelope_display(self.envelope))
        self.assertEqual(loaded.envelopes.envelopes[0].components[1].center_m,Vector3(-1,2,3))

    def test_digest_changes_with_size_offset_orientation_and_fence(self):
        upper = self.envelope.components[1]
        for change in ({"size_m":Vector3(3,2,1)},{"center_m":Vector3(2,-1,3)},
                       {"orientation_wxyz":Quaternion(1,0,0,0)}):
            envelope = replace(self.envelope,components=(self.envelope.components[0],replace(upper,**change)))
            config = replace(self.config,envelopes=EnvelopeCatalog((envelope,self.config.envelopes.envelopes[1])))
            self.assertNotEqual(self.digest(config),self.digest(self.config))
        fence = replace(self.config.fences.regions[0],z_max_m=5)
        config = replace(self.config,fences=FenceCatalog((fence,*self.config.fences.regions[1:])))
        self.assertNotEqual(self.digest(config),self.digest(self.config))
        self.assertEqual(self.digest(self.load(self.export())),self.digest(self.config))

    def test_strict_versions_and_duplicate_keys(self):
        for version in (True,0,2,"1"):
            value = json.loads(self.export())
            value["schema_version"] = version
            with self.assertRaises(ValueError):
                self.load(json.dumps(value))
        with self.assertRaises(ValueError):
            self.load(self.export().replace('"schema_version": 1','"schema_version": 1, "schema_version": 1'))
        with self.assertRaises(ValueError):
            self.load(self.export().replace('"schema_version": 1','"schema_version": NaN'))

    def test_reject_removed_purpose_and_extra_fields(self):
        for key,value in (("purpose","VIRTUAL_INTERACTION"),("extra",1)):
            data = json.loads(self.export())
            data["envelopes"][0]["components"][0][key] = value
            with self.assertRaises(ValueError):
                self.load(json.dumps(data))
        data = json.loads(self.export())
        del data["envelopes"][0]["components"][0]["center_m"]
        with self.assertRaises(ValueError):
            self.load(json.dumps(data))

    def test_invalid_geometry_rejected(self):
        for key,value in (("size_m",{"x":0,"y":2,"z":3}),
                          ("center_m",{"x":True,"y":0,"z":0}),
                          ("orientation_wxyz",{"w":0,"x":0,"y":0,"z":0})):
            data = json.loads(self.export())
            data["envelopes"][0]["components"][0][key] = value
            with self.assertRaises(ValueError):
                self.load(json.dumps(data))
        data = json.loads(self.export())
        data["fences"][1]["footprint"]["radius_m"] = -1
        with self.assertRaises(ValueError):
            self.load(json.dumps(data))
        data = json.loads(self.export())
        data["fences"][2]["footprint"]["shape"] = "UNKNOWN"
        with self.assertRaises(ValueError):
            self.load(json.dumps(data))

    def test_reference_digest_and_registry_validation(self):
        changed = replace(self.localization,frames=(replace(self.localization.frames[0],origin_ref="other"),))
        with self.assertRaises(ValueError):
            import_geometry(self.export(),changed,self.registry)
        with self.assertRaises(ValueError):
            export_geometry(self.config,changed,self.registry)
        for field in ("envelopes","fences"):
            data = json.loads(self.export())
            data[field][0]["vehicle_id"] = "unknown"
            with self.assertRaises(ValueError):
                self.load(json.dumps(data))

    def test_unknown_and_duplicate_regions_and_components(self):
        data = json.loads(self.export())
        data["fences"][0]["frame_id"] = "unknown"
        with self.assertRaises(ValueError):
            self.load(json.dumps(data))
        data = json.loads(self.export())
        data["fences"].append(data["fences"][0])
        with self.assertRaises(ValueError):
            self.load(json.dumps(data))
        data = json.loads(self.export())
        data["envelopes"][0]["components"].append(data["envelopes"][0]["components"][0])
        with self.assertRaises(ValueError):
            self.load(json.dumps(data))


if __name__ == "__main__":
    unittest.main(verbosity=2)
