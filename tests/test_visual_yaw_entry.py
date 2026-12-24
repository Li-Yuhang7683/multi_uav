"""CLI lock and ground recovery rehearsal. No real transport."""
import contextlib
import json
from io import StringIO
from types import SimpleNamespace
import unittest
from scripts.run_uav_visual_yaw import main,parse_args,parameters,ground_recovery
from controller.visual_yaw_hover import HoverSample
from state.vehicle_state import Vector3
from vision.target_stream import LatestVisionTarget


class EntryTests(unittest.TestCase):
    def test_preview_and_explicit_authorization(self):
        with contextlib.redirect_stdout(StringIO()) as out:
            main([])
        self.assertIn("no vision sockets",out.getvalue())
        with self.assertRaises(RuntimeError):
            parameters(parse_args(["--flight-test"]))
        with self.assertRaises(ValueError):
            parameters(parse_args(["--check-ground","--tag-id","-1"]))

    def test_ground_recovery_no_position_sender(self):
        feed=LatestVisionTarget()
        feed.begin_connection()
        def poll(i):
            now=i*50_000_000
            data=dict(valid=True,frame_id=i,stamp_ns=10**14+now,tag_id=0,tag_xyz_mm=[0,0,200],
                      arm_yaw_deg=0,aircraft_yaw_deg=1,yaw_error_deg=1,yaw_ok=False)
            feed.accept(json.dumps(data if i!=2 else {"valid":False}),receipt_ns=now)
            o=feed.observation(now_ns=now)
            s=HoverSample(now,Vector3(0,0,0),0,3,False,False,True)
            fb=SimpleNamespace(armed=False,airborne=False,offboard=False,
                              heartbeat_fresh=True,landed_state_fresh=True)
            return None,fb,s,o,SimpleNamespace(ready=True),SimpleNamespace(world_yaw_deg=0,local_yaw_deg=0)
        samples=iter(poll(i) for i in range(4))
        client=SimpleNamespace(stats={"TX_LOCAL_POSITION_TARGET":0})
        with contextlib.redirect_stdout(StringIO()) as out:
            ground_recovery(lambda:next(samples),client,parameters(parse_args(["--check-ground"])),0)
        self.assertIn("Fresh recovery primed without catch-up",out.getvalue())
        self.assertIn("timing: RECEIPT",out.getvalue())
        self.assertIn("position targets sent: 0",out.getvalue())


if __name__=="__main__":
    unittest.main()
