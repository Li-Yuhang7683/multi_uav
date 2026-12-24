"""Offline packet, telemetry and scheduler tests. No PX4 or socket."""
from dataclasses import replace
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from pymavlink.dialects.v20 import common as mav
from communication.mavlink_client import MAVLinkClient, ReceivedMessage
from controller.capture_unload import CaptureRequest, CaptureUnload, UnloadProtection, UnloadSettings
from controller.offboard_state_machine import OffboardInputs, OffboardPhase, OffboardStateMachine
from controller.setpoint_streamer import SetpointStreamer
from state.vehicle_state import DataTimestamp, Vector3
from web.flight_unload import ThrustFeedback
from web.workbench_profile import default_profile, validate_profile


class CaptureUnloadTests(unittest.TestCase):
    def setUp(self):
        self.link = dict(name="follower", sys_id=37, comp_id=1, ip="192.0.2.123",
                         local_port=9001, remote_port=9002)
        self.feed = ThrustFeedback(self.link)
        self.epoch = 30_000_000_000
        self.state = SimpleNamespace(attitude=SimpleNamespace(euler_timestamp=DataTimestamp(self.epoch, 999)))
        self.settings = UnloadSettings(True)

    def packet(self, thrust=.4, *, ms=999, ns=None, mask=0, system=37, component=1):
        msg = mav.MAVLink_attitude_target_message(ms, mask, [1,0,0,0], 0,0,0, thrust)
        msg._header.srcSystem, msg._header.srcComponent = system, component
        return ReceivedMessage("follower", self.epoch if ns is None else ns, msg)

    def test_disabled_default_and_strict_saved_settings(self):
        self.assertFalse(UnloadSettings().enabled)
        good = dict(enabled=True, duration_s=3.5, remaining_pct=12.5)
        p = default_profile(visual_docking=True)
        self.assertNotIn("flight_unload", validate_profile(p))
        self.assertEqual(validate_profile(dict(p,flight_unload=good))["flight_unload"],good)
        self.assertEqual(UnloadSettings.parse(good).auto_hold_ms,100)
        self.assertEqual(UnloadSettings.parse(dict(good,auto_hold_ms=125.5)).auto_hold_ns,125_500_000)
        self.assertEqual(UnloadSettings.parse(dict(good,auto_hold_ms=1e7)).auto_hold_ns,10**13)
        for bad in (None, {}, dict(good, kill=True), dict(good, enabled=1),
                    dict(good,unload_mode="auto"),dict(good,auto_unload=True),
                    *(dict(good,auto_hold_ms=x) for x in (0,-1,True,"3",1e309,float("nan"),None)),
                    *(dict(good,duration_s=x) for x in (0,.099,True,"3",1e309,float("nan"))),
                    *(dict(good,remaining_pct=x) for x in (-5,0,100,120,None,"20",True,float("nan")))):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                validate_profile(dict(p,flight_unload=bad))

    def test_rate_message_is_only_zero_rates_and_positive_collective_for_follower(self):
        client = MAVLinkClient(self.link,"127.0.0.1")
        client.sock = Mock()
        packets = []
        def record(packet):
            packets.append(packet)
            return len(packet)
        client.sock.send.side_effect = record
        for value in (0, -1, 1.1, True, "5", float("nan"), float("inf"), 1e-99):
            with self.assertRaises(ValueError):
                client.send_unload_target(value)
        self.assertTrue(client.send_unload_target(.08))
        self.assertEqual(len(packets),1)
        msg = mav.MAVLink(None).parse_char(packets[0])
        self.assertEqual(msg.get_type(),"SET_ATTITUDE_TARGET")
        self.assertEqual((msg.target_system,msg.target_component),(37,1))
        self.assertEqual(msg.type_mask, mav.ATTITUDE_TARGET_TYPEMASK_ATTITUDE_IGNORE)
        self.assertEqual((msg.body_roll_rate,msg.body_pitch_rate,msg.body_yaw_rate),(0,0,0))
        self.assertAlmostEqual(msg.thrust,.08)
        client.sock.send.side_effect = OSError
        self.assertFalse(client.send_unload_target(.08))
        self.assertEqual(client.stats["TX_UNLOAD_TARGET"],1)

    def test_independent_thrust_age_attitude_age_and_boot_skew(self):
        for body,ms,age,blocked in [
                (dict(thrust_age_ms=300, thrust_attitude_age_ms=300),999,280,False),
                (dict(thrust_age_ms=275, thrust_attitude_age_ms=300),999,280,True),
                (dict(thrust_age_ms=300, thrust_attitude_age_ms=275),999,280,True),
                (dict(thrust_skew_ms=30),969,100,False),
                (dict(thrust_skew_ms=30),968,100,True)]:
            with self.subTest(body=body,ms=ms):
                feed=ThrustFeedback(self.link, UnloadProtection(**body))
                feed.receive([self.packet(ms=ms)])
                self.assertEqual(bool(feed.check(self.epoch+age*1_000_000,self.state)), blocked)

    def test_feedback_identity_and_masks(self):
        self.feed.receive([replace(self.packet(),vehicle_name="leader"),self.packet(system=4),
                           self.packet(component=2)])
        self.assertIsNone(self.feed.sample)
        for kwargs in (dict(thrust=None),dict(thrust=0),dict(thrust=-.1),dict(thrust=1.1),
                       dict(thrust=float("nan")),dict(mask=32),dict(mask=64)):
            feed = ThrustFeedback(self.link)
            feed.receive([self.packet(ms=989),self.packet(**kwargs)])
            self.assertIsNone(feed.sample)
            self.assertTrue(feed.check(self.epoch,self.state))

    def test_feedback_duplicate_and_out_of_order_cannot_renew_age(self):
        later = self.epoch+199_000_000
        self.feed.receive([self.packet(),self.packet(.9,ns=later),self.packet(.8,ns=later,ms=900)])
        self.state.attitude.euler_timestamp = DataTimestamp(later,1198)
        self.assertEqual(self.feed.sample.value,.4)
        self.assertEqual(self.feed.check(self.epoch+200_000_000,self.state),"")
        self.assertTrue(self.feed.check(self.epoch+200_000_001,self.state))

    def test_source_lag_future_and_wrap(self):
        for ms in (798,1200):
            feed = ThrustFeedback(self.link)
            feed.receive([self.packet(ms=ms)])
            self.assertTrue(feed.check(self.epoch,self.state))
        self.feed.receive([self.packet(ms=0xfffffff0),self.packet(ms=2)])
        self.state.attitude.euler_timestamp = DataTimestamp(self.epoch,2)
        self.assertFalse(self.feed.check(self.epoch,self.state))
        self.assertTrue(self.feed.check(self.epoch-1,self.state))

    def test_recent_receipt_with_old_boot_time_is_rejected(self):
        self.feed.receive([self.packet(ms=849)])
        self.assertFalse(self.feed.check(self.epoch+50_000_000,self.state))
        self.assertTrue(self.feed.check(self.epoch+50_000_001,self.state))
        with self.assertRaises(ValueError):
            self.settings.target(1e-38)

    def start(self):
        request = CaptureRequest("VISUAL_YAW",3,self.epoch,self.epoch,.35,self.settings)
        self.ramp = CaptureUnload(request,Vector3(1,1,1),self.epoch)
        self.stream = SetpointStreamer(Mock(side_effect=AssertionError("position resumed")))
        self.stream.start(self.epoch)
        self.tx = Mock(return_value=True)
        self.assertTrue(self.ramp.tick(self.epoch,self.stream,self.tx))

    def test_no_burst_after_delay_and_no_step_after_failed_send(self):
        self.start()
        self.assertFalse(self.ramp.tick(self.epoch+1,self.stream,self.tx))
        self.assertTrue(self.ramp.tick(self.epoch+180_000_000,self.stream,self.tx))
        self.assertEqual(self.ramp.elapsed_ns,50_000_000)
        last = self.ramp.last
        self.tx.return_value=False
        self.assertFalse(self.ramp.tick(self.epoch+230_000_000,self.stream,self.tx))
        self.assertEqual(self.stream.reason,"TX_FAILED")
        self.assertEqual(self.ramp.last,last)
        self.assertEqual(self.ramp.elapsed_ns,50_000_000)

    def test_failed_final_send_does_not_authorize_landed_hold(self):
        self.settings = UnloadSettings(True, duration_s=.1)
        self.start()
        self.assertTrue(self.ramp.tick(self.epoch+50_000_000,self.stream,self.tx))
        self.tx.return_value = False
        self.assertFalse(self.ramp.tick(self.epoch+100_000_000,self.stream,self.tx))
        self.assertFalse(self.ramp.terminal_sent)
        self.assertEqual(self.ramp.phase,"UNLOADING")

    def test_terminal_hold_may_not_enter_offboard_or_navigate_on_ground(self):
        on_ground = OffboardInputs(data_ready=True, flight_authorized=True, armed=True,
                                   airborne=False, offboard=True, prestream_confirmed=True,
                                   terminal_thrust_hold=True)
        for phase, inputs in (
            (OffboardPhase.PRESTREAM, replace(on_ground,offboard=False)),
            (OffboardPhase.WAIT_OFFBOARD, on_ground),
            (OffboardPhase.NAVIGATING, on_ground),
            (OffboardPhase.HOLD, replace(on_ground,navigate_requested=True)),
            (OffboardPhase.HOLD, replace(on_ground,terminal_thrust_hold=False)),
            (OffboardPhase.HOLD, replace(on_ground,offboard=False)),
            (OffboardPhase.HOLD, replace(on_ground,prestream_confirmed=False)),
            (OffboardPhase.HOLD, replace(on_ground,tx_ok=False)),
        ):
            with self.subTest(phase=phase,inputs=inputs):
                machine = OffboardStateMachine()
                flying = OffboardInputs(data_ready=True, flight_authorized=True, armed=True,
                                        airborne=True, prestream_confirmed=True)
                machine.start(flying,now_s=0)
                if phase != OffboardPhase.PRESTREAM:
                    machine.update(flying,now_s=1)
                if phase in (OffboardPhase.HOLD, OffboardPhase.NAVIGATING):
                    machine.update(replace(flying,offboard=True),now_s=2)
                if phase == OffboardPhase.NAVIGATING:
                    machine.update(replace(flying,offboard=True,navigate_requested=True),now_s=3)
                self.assertEqual(machine.phase,phase)
                self.assertEqual(machine.update(inputs,now_s=4),OffboardPhase.ABORTED)

    def test_guarded_same_sender_gap_and_displacement(self):
        self.start()
        self.assertFalse(self.ramp.displaced(Vector3(1,1,1.20)))
        self.assertTrue(self.ramp.displaced(Vector3(1,1,1.201)))
        self.assertFalse(self.ramp.tick(self.epoch+200_000_001,self.stream,self.tx))
        self.assertEqual(self.stream.reason,"SEND_GAP_TIMEOUT")
        self.assertEqual(self.tx.call_count,1)


if __name__ == "__main__":
    unittest.main()
