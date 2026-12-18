"""In-process HTTP API test; no real network and vision receiver disabled."""
import unittest
from fastapi.testclient import TestClient
from web.app import create_app


class PreviewApiTests(unittest.TestCase):
    def test_rehearsal_and_stale_edit(self):
        with TestClient(create_app()) as client:
            snapshot=client.get("/api/state").json()
            m=snapshot["mission"]
            self.assertFalse(m["flight_commands_enabled"])
            self.assertFalse(snapshot["vision"]["control_enabled"])
            def post(path,body):
                response=client.post(path,json=body)
                self.assertEqual(response.status_code,200,response.text)
                return response.json()
            response=client.put("/api/plan",json=dict(revision=m["revision"],
                                plan=m["plan"],limits=m["limits"]))
            self.assertEqual(response.status_code,200,response.text)
            m=response.json()
            m=post("/api/rehearsal/start",{"revision":m["revision"]})
            for stage in ("ALIGN_YAW","ASCEND","TRANSIT","DESCEND"):
                m=post("/api/rehearsal/next",{"revision":m["revision"]})
                self.assertEqual(m["stage"],stage)
                m=post("/api/rehearsal/simulate_arrival",{"revision":m["revision"]})
            payload=dict(revision=m["revision"],action="insert_next",expected_stage="DESCEND",
                         point=dict(forward_m=2,left_m=1,up_m=.5,relative_yaw_deg=90))
            m=post("/api/next-waypoint",payload)
            self.assertEqual(m["stage"],"DESCEND")
            self.assertEqual(m["next_stage"],"P1")
            self.assertEqual(client.post("/api/next-waypoint",json=payload).status_code,409)

    def test_visual_yaw_rehearsal(self):
        with TestClient(create_app()) as client:
            m=client.get("/api/state").json()["mission"]
            def post(path,**data):
                r=client.post(path,json=dict(revision=data.pop("revision",m["revision"]),**data))
                self.assertEqual(r.status_code,200,r.text)
                return r.json()
            params=dict(sign=-1,gain_per_s=1,filter_tau_s=0,deadband_deg=0,max_rate_deg_s=5,max_offset_deg=15)
            self.assertEqual(client.post("/api/visual-yaw/start",json=dict(revision=0,parameters=params)).status_code,409)
            m=post("/api/rehearsal/start")
            for _ in range(4):
                m=post("/api/rehearsal/next")
                m=post("/api/rehearsal/simulate_arrival")
            m=post("/api/visual-yaw/start",parameters=params)
            self.assertFalse(m["flight_commands_enabled"])
            m=post("/api/visual-yaw/sample",valid=True,error_deg=1,samples=20)
            offset=m["visual_yaw"]["offset_deg"]
            self.assertAlmostEqual(offset,.95)
            m=post("/api/visual-yaw/sample",valid=False,samples=20)
            self.assertEqual(m["visual_yaw"]["offset_deg"],offset)
            self.assertIsNone(m["visual_yaw"]["filtered_error_deg"])
            self.assertEqual(client.post("/api/visual-yaw/sample",json=dict(revision=m["revision"]-1,valid=True,error_deg=1)).status_code,409)
            result=client.post("/api/visual-direction-review",json=dict(
                before=dict(world_deg=0,px4_deg=0,visual_error_deg=0),
                after=dict(world_deg=10,px4_deg=-10,visual_error_deg=-10)))
            self.assertEqual(result.status_code,200,result.text)
            self.assertEqual(result.json()["suggested_sign"],-1)
            m=post("/api/visual-yaw/stop")
            self.assertIsNone(m["visual_yaw"])

    def test_shadow_api_no_transport(self):
        class FakeReceiver:
            def __init__(self,monitor):
                self.monitor=monitor
            def start(self):
                self.monitor.begin_connection()
            def stop(self):
                self.monitor.end_connection()
        params=dict(sign=-1,gain_per_s=1,filter_tau_s=0,deadband_deg=0,max_rate_deg_s=5,max_offset_deg=15)
        payload=dict(revision=0,parameters=params,nominal_yaw_deg=90,tag_id=0)
        with TestClient(create_app()) as client:
            self.assertEqual(client.post("/api/yaw-shadow/start",json=payload).status_code,409)
        with TestClient(create_app(enable_vision=True,receiver_factory=FakeReceiver)) as client:
            state=client.get("/api/state").json()
            mission=state["mission"]
            r=client.post("/api/yaw-shadow/start",json=payload)
            self.assertEqual(r.status_code,200,r.text)
            self.assertFalse(r.json()["flight_commands_enabled"])
            self.assertTrue(r.json()["active"])
            self.assertEqual(client.post("/api/yaw-shadow/start",json=payload).status_code,409)
            r=client.post("/api/yaw-shadow/stop",json=dict(revision=r.json()["revision"]))
            self.assertEqual(r.status_code,200,r.text)
            self.assertFalse(r.json()["active"])
            self.assertEqual(client.get("/api/state").json()["mission"],mission)


if __name__=="__main__":
    unittest.main()
