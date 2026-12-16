"""Synthetic recorded-stream diagnostic regression, no hardware."""
from dataclasses import replace
import unittest

from localization.models import LocalizationObservation
from localization.diagnostics import (DiagnosticContext, RecordedEvidence,
    DiagnosticLimits, OfflineLocalizationDiagnostics)
from state.vehicle_state import Vector3


class DiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.ctx = DiagnosticContext("id-a", "site", "SYNTHETIC",
                                     "session-a", "clock-a", "a"*64, 7)
        self.limits = DiagnosticLimits(100, 200, 300)
        self.obs = LocalizationObservation("id-a", "site", "SYNTHETIC", 900,
                                           Vector3(1,2,3), None, 7)
        self.evidence = RecordedEvidence(self.ctx, 800, 700, True, True)

    def monitor(self):
        return OfflineLocalizationDiagnostics(self.ctx,self.limits)

    def inspect(self, monitor, obs=None, evidence=None, now=1000, clock="clock-a"):
        return monitor.inspect(self.obs if obs is None else obs,
                               self.evidence if evidence is None else evidence,
                               now_ns=now, clock_id=clock)

    def test_exact_boundaries_still_unverified(self):
        result = self.inspect(self.monitor())
        self.assertEqual(result.status,"NO_ANOMALY_UNVERIFIED")
        self.assertEqual(result.reasons,())
        self.assertEqual(result.observation_age_ns,100)
        for now, reason in ((1001,"OBSERVATION_STALE"),(1001,"ESTIMATOR_STALE"),
                            (1001,"RESET_STALE")):
            self.assertIn(reason,self.inspect(self.monitor(),now=now).reasons)

    def test_future_and_clock_mismatch(self):
        result = self.inspect(self.monitor(),now=699,clock="clock-b")
        for reason in ("CLOCK_MISMATCH","OBSERVATION_FUTURE","ESTIMATOR_FUTURE","RESET_FUTURE"):
            self.assertIn(reason,result.reasons)

    def test_duplicate_and_backwards_latch(self):
        for stamp in (900,899):
            monitor = self.monitor()
            self.assertEqual(self.inspect(monitor).status,"NO_ANOMALY_UNVERIFIED")
            result = self.inspect(monitor,obs=replace(self.obs,received_ns=stamp))
            self.assertIn("OBSERVATION_DUPLICATE_OR_BACKWARD",result.reasons)
            result = self.inspect(monitor,obs=replace(self.obs,received_ns=1000),
                                  evidence=replace(self.evidence,estimator_received_ns=1000,
                                                   reset_received_ns=1000),now=1001)
            self.assertEqual(result.status,"FAULT_LATCHED")

    def test_inspection_clock_rollback(self):
        monitor = self.monitor()
        self.inspect(monitor)
        result = self.inspect(monitor,obs=replace(self.obs,received_ns=901),now=999)
        self.assertIn("INSPECTION_TIME_BACKWARD",result.reasons)

    def test_identity_and_reference_changes(self):
        for fields in ({"session_id":"session-b"},{"clock_id":"clock-b"},
                       {"reference_digest":"b"*64},{"frame_id":"site-b"},
                       {"vehicle_id":"id-b"},{"source":"PX4_EKF_LOCAL"},{"reset_counter":8}):
            evidence = replace(self.evidence,context=replace(self.ctx,**fields))
            result = self.inspect(self.monitor(),evidence=evidence)
            self.assertIn("EVIDENCE_CONTEXT_MISMATCH",result.reasons)
        result = self.inspect(self.monitor(),obs=replace(self.obs,vehicle_id="id-b"))
        self.assertIn("OBSERVATION_IDENTITY_MISMATCH",result.reasons)

    def test_missing_invalid_or_reset_changed(self):
        for obs,reason in ((replace(self.obs,position_m=None),"POSITION_MISSING"),
                           (replace(self.obs,reset_counter=8),"OBSERVATION_RESET_MISMATCH"),
                           (replace(self.obs,reset_counter=None),"OBSERVATION_RESET_MISMATCH"),
                           (replace(self.obs,quality="DEGRADED"),"OBSERVATION_DEGRADED"),
                           (replace(self.obs,quality="INVALID"),"OBSERVATION_INVALID")):
            self.assertIn(reason,self.inspect(self.monitor(),obs=obs).reasons)
        result = self.monitor().inspect(None,None,now_ns=1000,clock_id="clock-a")
        self.assertEqual(result.status,"FAULT_LATCHED")
        self.assertIn("OBSERVATION_MISSING",result.reasons)
        self.assertIn("EVIDENCE_MISSING",result.reasons)

    def test_flags_and_evidence_timestamps(self):
        for evidence in (replace(self.evidence,horizontal_valid=None),
                         replace(self.evidence,vertical_valid=False)):
            self.assertIn("ESTIMATOR_POSITION_UNCONFIRMED",
                          self.inspect(self.monitor(),evidence=evidence).reasons)
        result = self.inspect(self.monitor(),evidence=replace(
            self.evidence,estimator_received_ns=None,reset_received_ns=None))
        self.assertIn("ESTIMATOR_MISSING",result.reasons)
        self.assertIn("RESET_MISSING",result.reasons)

    def test_invalid_policy_and_metadata_rejected(self):
        for value in (True,0,-1,1.5):
            with self.assertRaises(ValueError):
                DiagnosticLimits(value,200,300)
        with self.assertRaises(ValueError):
            replace(self.ctx,reference_digest="not-a-digest")
        with self.assertRaises(ValueError):
            replace(self.evidence,horizontal_valid=1)
        with self.assertRaises(ValueError):
            self.monitor().inspect(self.obs,self.evidence,now_ns=True,clock_id="clock-a")


if __name__ == "__main__":
    unittest.main(verbosity=2)
