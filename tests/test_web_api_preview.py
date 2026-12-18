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


if __name__=="__main__":
    unittest.main()
