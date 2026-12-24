"""Synthetic first-flight state-machine tests. No real network/sender."""
import json
import math
import unittest
from dataclasses import replace
from controller.visual_yaw_hover import HoverSample, VisualYawHoverSession
from safety.target_guard import FlightBounds, TargetGuard
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import Vector3
from state.yaw_state import local_to_world_yaw
from vision.frame_timing import FrameTiming
from vision.target_stream import LatestVisionTarget, VisionObservation, VisionTarget
from vision.yaw_alignment_preview import VisualYawParameters

DT=50_000_000
P=Vector3(.2,.3,1)
PARAMS=VisualYawParameters(-1,1,0,0,5,15)


class HoverTests(unittest.TestCase):
    def setUp(self):
        self.sent=[]
        self.transform=CoordinateTransform(local_x_yaw_rad=math.radians(37),
                                           translation=Vector3(.1,.2,.3))
        guard=TargetGuard(FlightBounds(Vector3(-2,-2,.1),Vector3(2,2,2),.05))
        def sender(x,y,z,*,yaw):
            self.sent.append((Vector3(x,y,z),yaw))
            return True
        self.session=VisualYawHoverSession(self.transform,guard,sender,PARAMS,
                                           tag_id=0,control_duration_s=5)

    def sample(self,i,mode=3,position=P,yaw=90,ready=True):
        return HoverSample(i*DT,position,math.radians(yaw),mode,True,True,ready)

    def obs(self,i,error=1,valid=True,tag_id=0,continuity=1,receipt=None):
        sample=VisionTarget(i,i+100,tag_id,(0,0,200),0,error,error,False) if valid else None
        received=i*DT if receipt is None else receipt
        return VisionObservation(i*DT,True,sample,received,continuity,"" if valid else "INVALID_TARGET",
                                 timing=FrameTiming.simulated(received) if valid else None)

    def prestream(self):
        self.session.start(self.sample(0),self.obs(0),authorized=True)
        for i in range(32):
            self.session.update(self.sample(i),self.obs(i))
        self.assertEqual(self.session.phase,"WAIT_OFFBOARD")
        self.assertTrue(all(p==self.transform.world_to_local_position(P) for p,_ in self.sent))
        self.assertTrue(all(abs(math.degrees(local_to_world_yaw(self.transform,y))-90)<1e-9
                            for _,y in self.sent))

    def enter(self):
        self.p=Vector3(.22,.31,1.02)
        self.session.update(self.sample(32,6,self.p,yaw=91),self.obs(32))
        self.assertEqual(self.session.phase,"VISUAL_YAW")
        self.assertEqual(self.session.anchor,self.p)
        self.assertAlmostEqual(math.degrees(self.session.yaw_world_rad),91)
        self.assertEqual(self.sent[-1][0],self.transform.world_to_local_position(self.p))

    def test_unknown_and_old_capture_timestamps_are_rejected_during_entry_and_control(self):
        for timing in (None, FrameTiming.simulated(1)):
            with self.assertRaises(RuntimeError):
                self.session.start(self.sample(6), replace(self.obs(6), timing=timing), authorized=True)
        self.prestream()
        entry = 32*DT
        for i in (32, 33):
            self.session.update(self.sample(i, 6), replace(self.obs(i), timing=FrameTiming.simulated(entry-1)))
            self.assertIsNone(self.session.preview.last_sample_ns)
        self.session.update(self.sample(34, 6), self.obs(34))
        self.assertEqual(self.session.preview.reason, "PRIMED_NO_INTEGRATION")
        self.assertEqual(self.session.preview.offset_deg, 0.)
        self.session.update(self.sample(35, 6), replace(self.obs(35), timing=FrameTiming.simulated(30*DT)))
        self.assertEqual(self.session.reason, "VISION_LOST_TAKEOVER")
        self.assertEqual(self.session.preview.offset_deg, 0.)

    def test_original_stream_through_handover_and_loss(self):
        feed=LatestVisionTarget()
        feed.begin_connection()
        for i in range(37):
            s=self.sample(i, 3 if i<32 else 6)
            data=dict(vars(self.obs(i).sample), valid=True, stamp_ns=10**15+s.now_ns)
            feed.accept(json.dumps(data if i!=34 else {"valid":False}), receipt_ns=s.now_ns)
            o=feed.observation(now_ns=s.now_ns)
            if i==0:
                self.session.start(s,o,authorized=True)
            self.session.update(s,o)
            if i==32:
                self.assertEqual(self.session.phase,"VISUAL_YAW")
                self.assertEqual(self.session.preview.offset_deg,0)
            if i==33:
                self.assertGreater(self.session.preview.offset_deg,0)
                held=self.sent[-1]
            if i>=34:
                self.assertEqual(self.session.phase,"TAKEOVER_HOLD")
                self.assertEqual(self.sent[-1],held)

    def test_anchor_once_absolute_yaw_sign(self):
        self.prestream()
        self.enter()
        for i in range(33,53):
            # Actual position and angle change; reference XYZ remains locked.
            self.session.update(self.sample(i,6,Vector3(.23,.31,1.01),yaw=89),self.obs(i,1))
        self.assertEqual(self.session.anchor,self.p)
        self.assertTrue(all(x==self.transform.world_to_local_position(self.p) for x,_ in self.sent[32:]))
        self.assertAlmostEqual(math.degrees(self.session.yaw_world_rad),92)
        self.assertAlmostEqual(math.degrees(self.sent[-1][1]),-55)
        self.session.update(self.sample(53,6,self.p),self.obs(53,-1))
        self.assertAlmostEqual(math.degrees(self.session.yaw_world_rad),91.95)

    def test_loss_latches_last_reference_and_mode_exit(self):
        self.prestream()
        self.enter()
        self.session.update(self.sample(33,6,self.p),self.obs(33))
        last=self.sent[-1]
        self.session.update(self.sample(34,6,self.p),self.obs(34,valid=False,continuity=2))
        self.assertEqual(self.session.phase,"TAKEOVER_HOLD")
        self.assertEqual(self.session.reason,"VISION_LOST_TAKEOVER")
        self.assertEqual(self.sent[-1],last)
        self.session.update(self.sample(35,6,self.p),self.obs(35,error=-10,continuity=2))
        self.assertEqual(self.sent[-1],last)
        count=len(self.sent)
        self.session.update(self.sample(36,3,self.p),self.obs(36))
        self.assertEqual(self.session.reason,"MODE_EXIT")
        self.assertEqual(len(self.sent),count)

    def test_no_early_offboard_or_drifting_handover(self):
        self.session.start(self.sample(0),self.obs(0),authorized=True)
        self.session.update(self.sample(0,6),self.obs(0))
        self.assertEqual(self.session.reason,"UNEXPECTED_OFFBOARD")
        self.assertEqual(len(self.sent),0)

    def test_no_authorization_or_invalid_vision(self):
        with self.assertRaises(RuntimeError):
            self.session.start(self.sample(0),self.obs(0),authorized=False)
        with self.assertRaises(RuntimeError):
            self.session.start(self.sample(0),self.obs(0,tag_id=1),authorized=True)
        self.assertEqual(len(self.sent),0)

    def test_drift_rejects_anchor_jump(self):
        self.prestream()
        count=len(self.sent)
        self.session.update(self.sample(32,6,Vector3(.5,.3,1)),self.obs(32))
        self.assertEqual(self.session.reason,"HANDOVER_REFERENCE_DRIFT")
        self.assertEqual(len(self.sent),count)

    def test_state_invalid_no_tx(self):
        self.prestream()
        self.enter()
        count=len(self.sent)
        self.session.update(self.sample(33,6,self.p,ready=False),self.obs(33))
        self.assertEqual(self.session.reason,"STATE_NOT_READY")
        self.assertEqual(len(self.sent),count)

    def test_continuity_change_between_polls_latches(self):
        self.prestream()
        self.enter()
        last=self.sent[-1]
        self.session.update(self.sample(33,6,self.p),self.obs(33,continuity=2))
        self.assertEqual(self.session.reason,"VISION_LOST_TAKEOVER")
        self.assertEqual(self.sent[-1],last)

    def test_nonconverging_limit_latches_until_manual_exit(self):
        self.prestream()
        self.enter()
        for i in range(33, 112):
            self.assertTrue(self.session.update(self.sample(i, 6, self.p), self.obs(i, 12)))
        self.assertEqual(self.session.phase, "VISUAL_YAW")
        held = self.sent[-1]
        for i in range(112, 120):
            self.assertTrue(self.session.update(self.sample(i, 6, self.p),
                                                self.obs(i, 12 if i == 112 else -12)))
            self.assertEqual(self.session.reason, "YAW_SATURATION_TAKEOVER")
            self.assertEqual(self.session.phase, "TAKEOVER_HOLD")
            self.assertEqual(self.session.hold_since_ns, 112*DT)
            self.assertEqual(self.sent[-1], held)
        self.assertEqual(self.session.preview.offset_deg, 15)
        self.assertAlmostEqual(math.degrees(self.session.yaw_world_rad), 106)
        self.assertFalse(self.session.update(self.sample(120), self.obs(120)))
        self.assertEqual(self.session.reason, "MODE_EXIT")

    def test_pre_switch_loss_stops(self):
        self.prestream()
        count=len(self.sent)
        self.session.update(self.sample(32),self.obs(32,valid=False,continuity=2))
        self.assertEqual(self.session.reason,"VISION_NOT_CONTINUOUS_AT_HANDOVER")
        self.assertEqual(len(self.sent),count)

    def test_duration_latches_and_no_restart(self):
        self.prestream()
        self.enter()
        for i in range(33,133):
            self.session.update(self.sample(i,6,self.p),self.obs(i,0))
        self.assertEqual(self.session.phase,"TAKEOVER_HOLD")
        self.assertEqual(self.session.reason,"TRIAL_DURATION_TAKEOVER")
        for i in range(133,333):
            self.session.update(self.sample(i,6,self.p),self.obs(i,0))
        self.assertEqual(self.session.reason,"TAKEOVER_TIMEOUT")
        self.assertEqual(self.session.phase,"ABORTED")
        count=len(self.sent)
        self.session.update(self.sample(333,6,self.p),self.obs(333))
        self.assertEqual(len(self.sent),count)


if __name__=="__main__":
    unittest.main()
