"""No hardware, network, or actual yaw control. Synthetic calculation tests."""
import math
from dataclasses import replace
from types import SimpleNamespace
import unittest
from vision.yaw_alignment_preview import VisualYawParameters, VisualYawPreview, direction_hint
from state.yaw_state import world_to_local_yaw, local_to_world_yaw, yaw_error
from web.mission_preview import MissionPreview


PARAMS=VisualYawParameters(1,1,0,0,10,30)
DT=50_000_000


def tick(preview, i, error, valid=True, receipt=None):
    return preview.update(valid=valid,error_deg=error,receipt_ns=i*DT if receipt is None else receipt,now_ns=i*DT)


class YawPreviewTests(unittest.TestCase):
    def test_sign_dt_and_no_arrival_gate(self):
        for sign in (-1,1):
            p=VisualYawPreview(90,replace(PARAMS,sign=sign))
            for i in range(21):
                result=tick(p,i,1)
            self.assertAlmostEqual(result["offset_deg"],-sign)
            self.assertAlmostEqual(result["relative_target_yaw_deg"],90-sign)
            self.assertEqual(result["reason"],"UPDATING")
            self.assertFalse(result["flight_commands_enabled"])
            self.assertAlmostEqual(tick(p,21,0)["offset_deg"],-sign)

    def test_wrap_and_existing_transform(self):
        p=VisualYawPreview(179.9,PARAMS)
        tick(p,0,-10)
        s=tick(p,1,-10)
        self.assertAlmostEqual(s["relative_target_yaw_deg"],-179.6)
        transform=SimpleNamespace(local_x_yaw_rad=math.radians(37))
        a,b=(world_to_local_yaw(transform,math.radians(v)) for v in (179.9,s["relative_target_yaw_deg"]))
        self.assertAlmostEqual(math.degrees(yaw_error(b,a)),-.5)
        self.assertAlmostEqual(math.degrees(local_to_world_yaw(transform,b)),-179.6)

    def test_saturation_and_reversal_no_windup(self):
        p=VisualYawPreview(90,replace(PARAMS,max_rate_deg_s=2,max_offset_deg=1))
        tick(p,0,90)
        for i in range(1,41):
            s=tick(p,i,90)
            self.assertGreaterEqual(s["offset_deg"],-1)
        self.assertAlmostEqual(s["offset_deg"],-1)
        self.assertTrue(s["saturated"])
        self.assertAlmostEqual(tick(p,41,-90)["offset_deg"],-.9)

    def test_duplicate_stale_invalid_and_reprime(self):
        p=VisualYawPreview(90,PARAMS)
        tick(p,0,5)
        s=tick(p,1,5)
        expected=s["offset_deg"]
        s=tick(p,2,5,receipt=DT)
        self.assertEqual(s["reason"],"DUPLICATE_SAMPLE")
        self.assertEqual(s["offset_deg"],expected)
        s=tick(p,7,5,receipt=DT)
        self.assertEqual(s["reason"],"STALE_OR_FUTURE_SAMPLE")
        self.assertEqual(s["offset_deg"],expected)
        s=tick(p,8,None,valid=False)
        self.assertIsNone(s["filtered_error_deg"])
        self.assertEqual(s["offset_deg"],expected)
        s=tick(p,9,5)
        self.assertEqual(s["reason"],"PRIMED_NO_INTEGRATION")
        self.assertEqual(s["offset_deg"],expected)
        self.assertLess(tick(p,10,5)["offset_deg"],expected)

    def test_long_gap_no_catchup(self):
        p=VisualYawPreview(90,PARAMS)
        tick(p,0,10)
        self.assertEqual(tick(p,100,10)["offset_deg"],0)
        self.assertAlmostEqual(tick(p,101,10)["offset_deg"],-.5)

    def test_filter_deadband_and_wrap(self):
        p=VisualYawPreview(90,replace(PARAMS,filter_tau_s=.25,deadband_deg=.5))
        tick(p,0,.1)
        self.assertEqual(tick(p,1,.2)["offset_deg"],0)
        s=tick(p,2,10)
        self.assertGreater(s["filtered_error_deg"],.5)
        self.assertLess(s["filtered_error_deg"],10)
        q=VisualYawPreview(90,replace(PARAMS,filter_tau_s=.25))
        tick(q,0,179)
        self.assertGreater(abs(tick(q,1,-179)["filtered_error_deg"]),170)
        self.assertEqual(tick(q,2,180)["reason"],"ERROR_OUT_OF_RANGE_OR_AMBIGUOUS")

    def test_direction_hint(self):
        before=dict(world_deg=175,px4_deg=-175,visual_error_deg=4)
        for after,sign in [(dict(world_deg=-175,px4_deg=175,visual_error_deg=14),1),
                           (dict(world_deg=-175,px4_deg=175,visual_error_deg=-6),-1),
                           (dict(world_deg=-175,px4_deg=-165,visual_error_deg=14),None)]:
            result=direction_hint(before,after)
            self.assertEqual(result["suggested_sign"],sign)
            self.assertFalse(result["flight_commands_enabled"])

    def test_parameters_reject_implicit_sign(self):
        for sign in (0,None,True,1.0):
            with self.assertRaises(ValueError):
                replace(PARAMS,sign=sign)


class MissionIntegrationTests(unittest.TestCase):
    def test_final_hold_and_plan_preserved(self):
        m=MissionPreview()
        params=dict(sign=1,gain_per_s=1,filter_tau_s=0,deadband_deg=0,max_rate_deg_s=5,max_offset_deg=15)
        with self.assertRaises(ValueError):
            m.visual_yaw_action(0,"start",dict(parameters=params))
        snapshot=m.action(0,"start")
        for _ in range(4):
            snapshot=m.action(snapshot["revision"],"next")
            snapshot=m.action(snapshot["revision"],"simulate_arrival")
        snapshot=m.edit(snapshot["revision"],"insert_next","DESCEND",
                        dict(forward_m=2,left_m=1,up_m=.5,relative_yaw_deg=35))
        with self.assertRaises(ValueError):
            m.visual_yaw_action(snapshot["revision"],"start",dict(parameters=params))
        snapshot=m.action(snapshot["revision"],"next")
        snapshot=m.action(snapshot["revision"],"simulate_arrival")
        plan=snapshot["plan"]
        self.assertTrue(snapshot["can_start_visual_yaw"])
        snapshot=m.visual_yaw_action(snapshot["revision"],"start",dict(parameters=params))
        self.assertFalse(snapshot["can_edit_next"])
        self.assertEqual(snapshot["visual_yaw"]["nominal_relative_yaw_deg"],35)
        snapshot=m.visual_yaw_action(snapshot["revision"],"sample",dict(valid=True,error_deg=1,samples=20))
        self.assertAlmostEqual(snapshot["visual_yaw"]["relative_target_yaw_deg"],34.05)
        self.assertEqual(snapshot["plan"],plan)
        with self.assertRaises(ValueError):
            m.edit(snapshot["revision"],"insert_next","P1",plan["waypoints"][0])
        snapshot=m.visual_yaw_action(snapshot["revision"],"stop",{})
        self.assertIsNone(snapshot["visual_yaw"])
        self.assertTrue(snapshot["can_edit_next"])
        self.assertEqual(snapshot["plan"],plan)


if __name__=="__main__":
    unittest.main()
