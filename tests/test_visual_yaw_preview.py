"""No hardware, network, or actual yaw control. Synthetic calculation tests."""
import math
from dataclasses import replace
from types import SimpleNamespace
import unittest
from controller.visual_yaw_limit import MonitoredVisualYaw
from vision.yaw_alignment_preview import VisualYawParameters, VisualYawPreview
from state.yaw_state import world_to_local_yaw, local_to_world_yaw, yaw_error


PARAMS=VisualYawParameters(1,1,0,0,10,30)
DT=50_000_000


def tick(preview, i, error, valid=True, receipt=None):
    return preview.update(valid=valid,error_deg=error,receipt_ns=i*DT if receipt is None else receipt,now_ns=i*DT)


class YawLimitTests(unittest.TestCase):
    def limited(self, error=8, **options):
        params = VisualYawParameters(-1, 1, 0, .5, 5, 1)
        p = MonitoredVisualYaw(179.9, replace(params, **options))
        for i in range(4):
            tick(p, i, error)
            self.assertIsNone(p.limit)
        self.assertEqual(tick(p, 4, error)["reason"], "OFFSET_LIMIT")
        self.assertEqual((p.limit.elapsed_ns, p.limit.samples), (0, 1))
        return p

    def test_rate_limit_alone_never_starts_observation(self):
        p = MonitoredVisualYaw(0, VisualYawParameters(-1, .3, .25, .5, 2, 15))
        for i in range(141):
            tick(p, i, 30)
            self.assertIsNone(p.limit)
            self.assertIsNone(p.takeover_reason)
        self.assertAlmostEqual(p.offset_deg, 14.)

    def test_confirmed_reductions_restart_even_for_slow_convergence_then_plateau(self):
        for sign in (-1, 1):
            for direction in (-1, 1):
                p = self.limited(direction*8, sign=sign, filter_tau_s=.25)
                for i in range(5, 65):
                    tick(p, i, direction*(8 - (i-4)*.02))
                    self.assertEqual(p.reason, "OFFSET_LIMIT")
                    self.assertEqual(p.offset_deg, -sign*direction)
                tick(p, 65, direction*6.8)
                self.assertEqual(p.limit.samples, 1)
                for i in range(66, 85):
                    tick(p, i, direction*6.8)
                self.assertEqual(p.limit.elapsed_ns, 950_000_000)
                self.assertEqual(tick(p, 85, direction*6.8)["reason"], "YAW_SATURATION_TAKEOVER")
                self.assertAlmostEqual(p.limit.best_abs_error_deg, 6.8)
                self.assertIsNone(p.filtered_error_deg)
                frozen = p.limit
                self.assertEqual(tick(p, 86, -direction*8)["reason"], "YAW_SATURATION_TAKEOVER")
                self.assertEqual(p.limit, frozen)

    def test_single_low_outliers_oscillation_and_filter_tail_do_not_extend_time(self):
        p = self.limited(filter_tau_s=.25)
        for i in range(5, 25):
            tick(p, i, 4 if i % 2 else 8)
        self.assertEqual(p.takeover_reason, "YAW_SATURATION_TAKEOVER")
        self.assertEqual((p.limit.samples, p.limit.raw_error_deg), (21, 8))
        self.assertLess(abs(p.limit.filtered_error_deg), 8)

    def test_deadband_reversal_or_release_on_boundary_cancels_before_trip(self):
        for tau in (0, .25):
            for error in (.5, 0., -8):
                p = self.limited(filter_tau_s=tau)
                for i in range(5, 24):
                    tick(p, i, 8)
                tick(p, 24, error)
                self.assertIsNone(p.limit)
                self.assertIsNone(p.takeover_reason)
                if tau == 0 and error == -8:
                    self.assertLess(p.offset_deg, 1)
                else:
                    self.assertEqual(p.offset_deg, 1)
                tick(p, 25, 8)
                self.assertEqual((p.limit.elapsed_ns, p.limit.samples), (0, 1))

    def test_duplicate_and_receive_clock_cannot_finish_the_window_early(self):
        p = self.limited()
        for i in range(5, 24):
            tick(p, i, 8)
        tick(p, 24, 0, receipt=23*DT)
        self.assertEqual(p.reason, "DUPLICATE_SAMPLE")
        self.assertEqual((p.limit.samples, p.limit.elapsed_ns), (20, 19*DT))
        tick(p, 25, 8, receipt=24*DT-1)
        self.assertEqual(p.limit.elapsed_ns, 999_999_999)
        self.assertIsNone(p.takeover_reason)
        tick(p, 26, 8, receipt=24*DT)
        self.assertEqual(p.takeover_reason, "YAW_SATURATION_TAKEOVER")
        self.assertEqual(p.limit.elapsed_ns, 1_000_000_000)

    def test_gap_pause_and_invalid_frame_cannot_share_old_evidence(self):
        for gap in ("pause", "invalid", "long_gap"):
            p = self.limited()
            for i in range(5, 24):
                tick(p, i, 8)
            if gap == "pause":
                p.pause("NEXT_WAYPOINT_ADDED")
            elif gap == "invalid":
                tick(p, 24, None, valid=False)
            tick(p, 29, 8)
            self.assertIsNone(p.limit)
            self.assertEqual(p.reason, "PRIMED_NO_INTEGRATION")
            tick(p, 30, 8)
            self.assertEqual((p.limit.samples, p.limit.elapsed_ns), (1, 0))


class YawPreviewTests(unittest.TestCase):
    def test_reported_visual_error_is_converted_once_before_filtering(self):
        for sign in (-1, 1):
            p = VisualYawPreview(179.9, replace(PARAMS, sign=sign))
            prime = tick(p, 0, 9)
            self.assertEqual(prime["raw_error_deg"], 9)
            self.assertEqual(prime["signed_error_deg"], sign*9)
            self.assertEqual(prime["filtered_error_deg"], sign*9)
            self.assertEqual(prime["offset_deg"], 0)
            sample = tick(p, 1, 9)
            self.assertAlmostEqual(sample["offset_deg"], -sign*.45)
            duplicate = tick(p, 2, -9, receipt=DT)
            self.assertEqual(duplicate["signed_error_deg"], sample["signed_error_deg"])
            self.assertEqual(duplicate["offset_deg"], sample["offset_deg"])
            invalid = tick(p, 3, 180)
            for key in ("raw_error_deg", "signed_error_deg", "filtered_error_deg"):
                self.assertIsNone(invalid[key])
            self.assertEqual(invalid["offset_deg"], sample["offset_deg"])
            self.assertEqual(tick(p, 4, -9)["reason"], "PRIMED_NO_INTEGRATION")
            self.assertAlmostEqual(tick(p, 5, -9)["offset_deg"], 0.)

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

    def test_parameters_reject_implicit_sign(self):
        for sign in (0,None,True,1.0):
            with self.assertRaises(ValueError):
                replace(PARAMS,sign=sign)


if __name__=="__main__":
    unittest.main()
