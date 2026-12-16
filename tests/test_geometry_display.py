"""Synthetic geometry display fixtures, not actual aircraft measurements."""
from dataclasses import replace
import math
import unittest

from state.vehicle_state import Vector3, Quaternion
from geometry.models import BoxComponent, BodyEnvelope
from geometry.display import BOX_EDGES, component_corners, envelope_display


class DisplayTests(unittest.TestCase):
    def setUp(self):
        self.lower = BoxComponent("lower",Vector3(4,6,2),Vector3(0,0,0),
                                  Quaternion(1,0,0,0))
        self.upper = BoxComponent("upper",Vector3(2,2,2),Vector3(0,0,2),
                                  Quaternion(1,0,0,0))
        self.envelope = BodyEnvelope("id-a","declared-origin","BODY_FLU",
                                     (self.lower,self.upper))

    def test_corner_order_and_edges(self):
        corners = component_corners(self.lower)
        self.assertEqual(corners,tuple(Vector3(*v) for v in (
            (-2,-3,-1),(2,-3,-1),(2,3,-1),(-2,3,-1),
            (-2,-3,1),(2,-3,1),(2,3,1),(-2,3,1))))
        self.assertEqual(len(BOX_EDGES),12)
        for i in range(8):
            self.assertEqual(sum(i in edge for edge in BOX_EDGES),3)

    def test_keeps_components_separate(self):
        result = envelope_display(self.envelope)
        self.assertEqual((result.vehicle_id,result.body_reference,result.body_axes),
                         ("id-a","declared-origin","BODY_FLU"))
        self.assertEqual(tuple(b.component_id for b in result.boxes),("lower","upper"))
        self.assertEqual(result.boxes[0].corners_m,component_corners(self.lower))
        self.assertEqual(result.boxes[1].corners_m,component_corners(self.upper))
        self.assertEqual(max(v.z for v in result.boxes[0].corners_m),1)
        self.assertEqual(min(v.z for v in result.boxes[1].corners_m),1)

    def test_component_rotation_and_offset(self):
        q = Quaternion(math.sqrt(0.5),0,0,math.sqrt(0.5))
        box = replace(self.lower,orientation_wxyz=q,center_m=Vector3(10,20,30))
        first = component_corners(box)[0]
        for actual,expected in zip(first.as_tuple(),(13,18,29)):
            self.assertAlmostEqual(actual,expected,places=10)

    def test_quaternion_sign_equivalence(self):
        q = Quaternion(math.sqrt(0.5),math.sqrt(0.5),0,0)
        opposite = Quaternion(*(-v for v in q.as_tuple()))
        self.assertEqual(component_corners(replace(self.lower,orientation_wxyz=q)),
                         component_corners(replace(self.lower,orientation_wxyz=opposite)))

    def test_preview_does_not_modify_declaration(self):
        before = self.envelope.components
        envelope_display(self.envelope)
        self.assertIs(self.envelope.components,before)
        self.assertEqual(self.upper.center_m,Vector3(0,0,2))

    def test_invalid_or_unrepresentable_display(self):
        for box in (None,replace(self.lower,size_m=Vector3(5e-324,2,2)),
                    replace(self.lower,center_m=Vector3(1e100,0,0)),
                    replace(self.lower,size_m=Vector3(1e308,2,2),
                            center_m=Vector3(1.7e308,0,0))):
            with self.subTest(box=box),self.assertRaises(ValueError):
                component_corners(box)
        with self.assertRaises(ValueError):
            envelope_display(None)


if __name__ == "__main__":
    unittest.main(verbosity=2)
