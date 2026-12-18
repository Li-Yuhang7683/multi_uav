"""Synthetic absolute navigation -> measured arrival -> vision, zero UDP."""
from dataclasses import replace
import math
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from controller.offboard_state_machine import OffboardPhase
from controller.setpoint_streamer import SetpointStreamer
from controller.target_session import run_navigation_session
from controller.visual_yaw_at_target import VisualYawAtTarget
from controller.visual_yaw_hover import HoverSample
from controller.yaw_waypoint_navigator import YawWaypointNavigator
from safety.target_guard import FlightBounds, TargetGuard
from state.coordinate_transform import CoordinateTransform
from state.vehicle_state import (Vector3, VehicleState, DataTimestamp,
    LocalKinematicState, WorldKinematicState, FlightState, EstimatorState,
    ResetState, AttitudeState, EulerAngles)
from state.yaw_state import local_to_world_yaw, world_to_local_yaw, yaw_error
from vision.target_stream import VisionObservation, VisionTarget
from vision.yaw_alignment_preview import VisualYawParameters

DT = 50_000_000
TARGET = Vector3(1.4031, -.50616, .52816)
START = Vector3(1.1, -1.0, .9)
ZERO = Vector3(0,0,0)
NOMINAL = math.radians(162)
PARAMS = VisualYawParameters(-1,1,.25,.5,5,15)
TRANSFORM = CoordinateTransform(local_x_yaw_rad=math.radians(37),translation=ZERO)
GUARD = TargetGuard(FlightBounds(Vector3(-3,-3,.1),Vector3(3,3,3),.05))
LOCAL = TRANSFORM.world_to_local_position(TARGET)
YAW = world_to_local_yaw(TRANSFORM,NOMINAL)


def obs(now, error=2, valid=True, continuity=1, receipt=None, tag=0):
    s = VisionTarget(now,now,tag,(0,0,200),0,error,error,False) if valid else None
    return VisionObservation(now,True,s,now if receipt is None else receipt,
                             continuity,"" if valid else "INVALID_TARGET")


def sample(now, *, mode=6, ready=True):
    return HoverSample(now, Vector3(TARGET.x+.01,TARGET.y,TARGET.z),
                       NOMINAL,mode,True,True,ready)


class AtTargetTests(unittest.TestCase):
    def setUp(self):
        self.packets = []
        def sender(x,y,z,*,yaw):
            self.packets.append((Vector3(x,y,z),yaw))
            return True
        stream = SetpointStreamer(sender)
        stream.start(0)
        stream.tick(LOCAL,now_ns=0,yaw=YAW)
        self.nav = SimpleNamespace(completed=True,yaw_aligned=True,fsm=SimpleNamespace(phase=OffboardPhase.HOLD),
                                   streamer=stream,transform=TRANSFORM,target_guard=GUARD,
                                   target=TARGET,target_yaw_world=NOMINAL,last_sent_setpoint=(LOCAL,YAW))

    def begin(self):
        return VisualYawAtTarget(self.nav,DT,PARAMS,tag_id=0,control_duration_s=2)

    def test_requires_measured_arrival_and_final_setpoint(self):
        self.nav.completed=False
        with self.assertRaises(RuntimeError):
            self.begin()
        self.nav.completed=True
        self.nav.last_sent_setpoint=(Vector3(0,0,0),YAW)
        with self.assertRaises(RuntimeError):
            self.begin()
        self.assertEqual(len(self.packets),1)

    def test_fixed_xyz_and_post_arrival_freshness(self):
        session=self.begin()
        self.assertIs(session.streamer,self.nav.streamer)
        session.update(sample(DT),obs(DT,receipt=0))
        self.assertEqual(session.phase,"WAIT_VISUAL_TARGET")
        self.assertEqual(self.packets[-1],(LOCAL,YAW))
        session.update(sample(2*DT),obs(2*DT))
        self.assertEqual(session.phase,"VISUAL_YAW")
        self.assertAlmostEqual(session.yaw_world_rad,NOMINAL)
        for i in range(3,13):
            session.update(sample(i*DT),obs(i*DT))
        self.assertGreater(session.yaw_world_rad,NOMINAL)
        self.assertLess(self.packets[-1][1],YAW)
        self.assertTrue(all(p==LOCAL for p,_ in self.packets))
        self.assertEqual(session.anchor,TARGET)

    def test_loss_requires_takeover_and_no_resume(self):
        s=self.begin()
        s.update(sample(DT),obs(DT))
        s.update(sample(2*DT),obs(2*DT))
        previous=self.packets[-1]
        s.update(sample(3*DT),obs(3*DT,valid=False,continuity=2))
        self.assertEqual(s.phase,"TAKEOVER_HOLD")
        s.update(sample(4*DT),obs(4*DT,error=-40,continuity=2))
        self.assertEqual(self.packets[-1],previous)
        count=len(self.packets)
        s.update(sample(5*DT,mode=3),obs(5*DT))
        self.assertEqual(s.reason,"MODE_EXIT")
        self.assertEqual(len(self.packets),count)

    def test_wrong_tag_and_missing_data_timeout(self):
        s=self.begin()
        for i in range(1,202):
            s.update(sample(i*DT),obs(i*DT,tag=1))
        self.assertEqual(s.reason,"VISION_WAIT_TIMEOUT_TAKEOVER")
        self.assertEqual(s.phase,"TAKEOVER_HOLD")
        self.assertTrue(all(p==(LOCAL,YAW) for p in self.packets))

    def test_stale_feedback_stops_no_tx(self):
        s=self.begin()
        count=len(self.packets)
        s.update(sample(DT,ready=False),obs(DT))
        self.assertEqual(s.reason,"STATE_NOT_READY")
        self.assertEqual(len(self.packets),count)

    def test_duration_and_position_deviation(self):
        s=self.begin()
        s.update(sample(DT),obs(DT))
        s.update(replace(sample(2*DT),position=Vector3(1.8,-.5,.5)),obs(2*DT))
        self.assertEqual(s.reason,"POSITION_TRACKING_DEVIATION_TAKEOVER")
        self.assertEqual(self.packets[-1],(LOCAL,YAW))

    def test_trial_duration_latches_and_does_not_restart(self):
        s=self.begin()
        for i in range(1,42):
            s.update(sample(i*DT),obs(i*DT))
        self.assertEqual(s.reason,"TRIAL_DURATION_TAKEOVER")
        held=self.packets[-1]
        for i in range(42,242):
            s.update(sample(i*DT),obs(i*DT,error=-20))
        self.assertEqual(s.reason,"TAKEOVER_TIMEOUT")
        self.assertEqual(self.packets[-1],held)


class IntegratedNavigation(unittest.TestCase):
    def test_real_navigator_handover_once(self):
        now=1_000_000_000
        ref=START
        local_yaw=world_to_local_yaw(TRANSFORM,math.radians(140))
        pos=START
        yaw=local_yaw
        packets=[]
        callbacks=[]
        offboard=False
        def sender(x,y,z,*,yaw):
            nonlocal ref,local_yaw
            ref=TRANSFORM.local_to_world_position(Vector3(x,y,z))
            local_yaw=yaw
            packets.append((now,Vector3(x,y,z),yaw))
            return True
        nav=YawWaypointNavigator("body_4",TRANSFORM,GUARD,sender,target_yaw_rad=NOMINAL)
        stream=nav.streamer
        def feedback():
            return SimpleNamespace(heartbeat_fresh=True,landed_state_fresh=True,armed=True,
                airborne=True,offboard=offboard,main_mode=6 if offboard else 3,mode_name="OFFBOARD")
        def state(velocity=ZERO,rate=0.0):
            ts=DataTimestamp(receive_time_ns=now)
            s=VehicleState(name="body_4",sys_id=4,comp_id=1)
            s.local=LocalKinematicState(position=TRANSFORM.world_to_local_position(pos),velocity=velocity,timestamp=ts)
            s.world=WorldKinematicState(position=pos,velocity=velocity,frame="WORLD_FLU",transform_valid=True,timestamp=ts)
            s.flight=FlightState(armed=True,heartbeat_timestamp=ts,landed_timestamp=ts)
            s.estimator=EstimatorState(horizontal_position_valid=True,vertical_position_valid=True,
                horizontal_velocity_valid=True,vertical_velocity_valid=True,attitude_valid=True,timestamp=ts)
            s.reset=ResetState(odometry_reset_counter=10,timestamp=ts)
            s.attitude=AttitudeState(euler=EulerAngles(0,0,yaw),angular_velocity=Vector3(0,0,rate),
                euler_timestamp=ts,angular_velocity_timestamp=ts)
            return s
        def poll():
            nonlocal now,pos,yaw,offboard
            now+=DT
            if nav.fsm.phase==OffboardPhase.WAIT_OFFBOARD:
                offboard=True
            before,old=pos,yaw
            pos,yaw=ref,local_yaw
            v=Vector3(*[(a-b)/.05 for a,b in zip(pos.as_tuple(),before.as_tuple())])
            return state(v,yaw_error(yaw,old)/.05),feedback(),now
        def callback(n,s,fb,t):
            nonlocal now
            callbacks.append(t)
            self.assertTrue(n.completed)
            self.assertTrue(fb.offboard)
            self.assertLess(math.dist(s.world.position.as_tuple(),TARGET.as_tuple()),.05)
            self.assertAlmostEqual(packets[-1][2],YAW)
            for _,_,heading in packets:
                # No vision changes prior to the callback; nominal is the upper
                # world angle during this initial 140 -> 162 alignment.
                self.assertLessEqual(local_to_world_yaw(TRANSFORM,heading),NOMINAL+1e-6)
            stage=VisualYawAtTarget(n,t,PARAMS,tag_id=0,control_duration_s=2)
            self.assertIs(stage.streamer,stream)
            before=len(packets)
            first=now
            for i in range(1,12):
                now=first+i*DT
                stage.update(sample(now),obs(now))
            self.assertEqual(len(packets),before+11)
            self.assertTrue(all(p==LOCAL for _,p,_ in packets[before:]))
            self.assertGreater(stage.yaw_world_rad,NOMINAL)
            self.assertTrue(all(b[0]-a[0]<=DT for a,b in zip(packets,packets[1:])))
            now+=DT
            stage.update(sample(now,mode=3),obs(now))
            self.assertEqual(len(packets),before+11)
            return "VISION_MODE_EXIT"
        with patch("controller.target_session.time.monotonic",side_effect=lambda:now/1e9), \
             patch("controller.target_session.time.sleep"):
            result=run_navigation_session(nav,state(),feedback(),now,TARGET,
                SimpleNamespace(authorized=True,reasons=()),poll,post_arrival=callback)
        self.assertEqual(result,"VISION_MODE_EXIT")
        self.assertEqual(len(callbacks),1)


if __name__=="__main__":
    unittest.main()
