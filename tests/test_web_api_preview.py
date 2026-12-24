"""In-process HTTP API test; no real network and vision receiver disabled."""
from concurrent.futures import ThreadPoolExecutor
import json
import time
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Barrier, Event
from unittest.mock import patch
from fastapi.testclient import TestClient
from tests.workbench_fixtures import legacy_profile
from web.app import create_app
from web.workbench_plans import PlanLibrary
from web.workbench_profile import default_profile


class FlightApiTests(unittest.TestCase):
    token = "a"*48
    origin = "http://127.0.0.1"

    def test_new_plans_share_real_visual_checks_before_any_connection(self):
        with TemporaryDirectory() as folder, patch("web.flight_api.FlightRun.execute") as worker:
            app = create_app(profile_path=Path(folder)/"plans.json", flight_token=self.token)

            async def local(scope, receive, send):
                await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)

            with TestClient(local, base_url=self.origin) as client:
                client.headers.update({"Origin": self.origin, "Authorization": "Bearer "+self.token})
                url = "/api/workbench"
                for docking, name in ((False, "普通新建"), (True, "四航点验证")):
                    state = client.get(url).json()
                    template = client.get(url+"/defaults", params={"visual_docking": docking}).json()
                    self.assertNotIn("vision", template)
                    self.assertTrue(all({"camera", "tag"}.isdisjoint(a)
                                        for a in template["aircraft"].values()))
                    saved = client.post(url+"/save_as", json=dict(
                        revision=state["revision"], base=state["base"], name=name, profile=template))
                    self.assertEqual(saved.status_code, 200, saved.text)
                    status = client.get("/api/flight").json()
                    defaults = status["defaults"]
                    points = saved.json()["profile"]["points"]
                    for i, point in enumerate(points):
                        point["arrival"] = defaults["final" if i == len(points)-1 else "intermediate"]
                    body = dict(base=saved.json()["base"], generation=status["generation"],
                                points=points, hover=defaults["hover"], tuning=defaults["tuning"],
                                unload=defaults["unload"], xyz=defaults["xyz"])
                    self.assertNotIn("tag_id", defaults["xyz"])
                    for changes in (dict(tag_id=0), dict(tag_id=37), dict(tag_id=True),
                                    dict(tag_id=2**53), dict(enabled=True), dict(yaw_enabled=False),
                                    dict(polarity=[1, 1, 1, 1])):
                        response = client.post("/api/flight/configure", json=dict(
                            body, xyz=dict(defaults["xyz"], **changes)))
                        self.assertEqual(response.status_code, 409, response.text)
                    accepted = client.post("/api/flight/configure", json=body)
                    self.assertEqual(accepted.status_code, 200, accepted.text)
                    profile = accepted.json()["profile"]
                    self.assertNotIn("vision", profile)
                    self.assertEqual(profile["flight_xyz"], defaults["xyz"])
                    self.assertTrue(profile["flight_xyz"]["yaw_enabled"])
                    self.assertFalse(profile["flight_xyz"]["enabled"])
                    body["base"] = accepted.json()["base"]
                    self.assertEqual(client.post("/api/flight/configure",
                                                 json=dict(body, tag_id=1)).status_code, 409)
                    self.assertNotIn("tag_id", client.get(url).json()["profile"]["flight_xyz"])
                    self.assertFalse(client.get("/api/flight").json()["busy"])
                worker.assert_not_called()

    def test_saved_flight_summary_survives_service_restart_without_connecting(self):
        from functools import partial
        from uuid import uuid4
        from scripts.relative_flight_log import RelativeFlightLog
        from web.flight_api import FlightService
        from web.flight_archive import FlightArchive

        with TemporaryDirectory() as folder, patch("web.flight_api.FlightService",
                partial(FlightService, log_dir=Path(folder))), patch("web.flight_api.FlightRun") as run:
            archive = FlightArchive(folder, uuid4().hex)
            log = archive.start(dict(name="测试任务", pair={}), 100, RelativeFlightLog)
            log.close()

            def restart():
                app = create_app(profile_path=Path(folder)/"plans.json", flight_token=self.token)

                async def local(scope, receive, send):
                    await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)

                with TestClient(local, base_url=self.origin) as client:
                    self.assertEqual(client.get("/api/flight").status_code, 403)
                    client.headers["Authorization"] = "Bearer "+self.token
                    status = client.get("/api/flight").json()
                    self.assertIsNone(status["session"])
                    self.assertFalse(status["busy"])
                    self.assertFalse(status["vision_preview"]["active"])
                    return status["flight_logs"][0]

            self.assertEqual(restart()["status"], "OPEN")
            archive.finish(world=None, now=200, reason="OPERATOR_STOP", error=None,
                           request="WEB_TAKEOVER", latest={}, csv=dict(written=0,dropped=0,error=False))
            row = restart()
            self.assertEqual(row["exit_reason"], "OPERATOR_STOP")
            self.assertEqual(row["name"], "测试任务")
            self.assertNotIn("plan", row)
            self.assertNotIn("last_snapshot", row)
            run.assert_not_called()

    def test_new_sysid_and_ip_require_a_fresh_hand_over_record_before_worker(self):
        def worker(run):
            run.abort.wait(5)
            return "MOCK_EXIT"

        with TemporaryDirectory() as folder, patch("web.flight_api.FlightRun.execute", worker):
            path = Path(folder)/"plans.json"
            profile = default_profile(visual_docking=True)
            profile["aircraft"]["body_4"].update(ip="192.168.32.60", sys_id=60)
            PlanLibrary(path).update("save", {}, profile=profile)
            app = create_app(profile_path=path, flight_token=self.token)
            async def local(scope, receive, send):
                await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)
            url = "/api/flight"
            with TestClient(local, base_url=self.origin) as client:
                client.headers.update({"Origin":self.origin, "Authorization":"Bearer "+self.token})
                status = client.get(url).json()
                self.assertEqual(status["airframes"]["body_4"]["sys_id"], 4)
                payload = dict(base=client.get("/api/workbench").json()["base"], ground=True,
                               generation=status["generation"], pair=["body_5", "body_4"],
                               handover_revision=status["handover"]["revision"])
                for invalid in ({}, dict(pair=["body_4","body_5"]), dict(sources={}),
                                dict(sources=dict(follower="body_4")), dict(sources=dict(follower="body_5")),
                                dict(ip="192.168.32.61"), dict(verified=True)):
                    self.assertEqual(client.post(url+"/connect", json=dict(payload, **invalid)).status_code,409)
                self.assertIsNone(client.get(url).json()["session"])
                change = dict(base=payload["base"], generation=status["generation"],
                              revision=status["handover"]["revision"], name="body_4",
                              verified=True, confirmed=True)
                handover = url+"/handover"
                for invalid in (dict(name="body_8"), dict(verified=1), dict(confirmed=False),
                                dict(revision="old"), dict(generation="old"), dict(base={}),
                                dict(identity={}), dict(sources={"follower":"body_5"})):
                    self.assertEqual(client.post(handover,json=dict(change,**invalid)).status_code,409)
                result = client.post(handover, json=change)
                self.assertEqual(result.status_code,200)
                self.assertFalse(result.json()["busy"])
                self.assertIsNone(result.json()["session"])
                book = result.json()["handover"]
                self.assertEqual(book["aircraft"]["body_4"]["source"], "manual")
                self.assertEqual(client.post(handover,json=dict(change,verified=False)).status_code,409)
                self.assertEqual(client.post(url+"/connect",json=payload).status_code,409)
                payload.update(handover_revision=book["revision"])
                alias = dict(payload, sources=dict(follower="body_5"))
                self.assertEqual(client.post(url+"/connect",json=alias).status_code,409)
                reply = client.post(url+"/connect", json=payload)
                self.assertEqual(reply.status_code,200)
                run = reply.json()["session"]
                self.assertEqual(run["offboard_mode"], "manual")
                self.assertEqual(run["pair"]["follower"]["sys_id"],60)
                self.assertEqual(run["pair"]["follower"]["ip"],"192.168.32.60")
                self.assertEqual(run["pair"]["follower"]["airframe"],"body_4")
                self.assertEqual(run["pair"]["follower"]["handover"]["source"],"manual")
                self.assertIsNone(reply.json()["handover"])
                self.assertEqual(client.post(handover,json=dict(change,verified=False,
                    revision=book["revision"],generation=reply.json()["generation"])).status_code,409)
                self.assertEqual(client.post(url+"/connect",json=payload).status_code,409)
                self.assertEqual(client.post(url+"/takeover", json={"id":run["id"]}).status_code,200)

    def test_new_mother_register_restart_revoke_does_not_start_telemetry(self):
        from copy import deepcopy
        with TemporaryDirectory() as folder, patch("web.flight_api.FlightRun") as run:
            path = Path(folder)/"plans.json"
            profile = default_profile(visual_docking=True)
            profile["leader"] = "body_8"
            leader = dict(deepcopy(profile["aircraft"]["body_5"]), ip="192.168.32.207",
                          sys_id=8, local_port=14553)
            profile["aircraft"]["body_8"] = leader
            PlanLibrary(path).update("save", {}, profile=profile)
            before = path.read_bytes()
            for expected, action in (("pending",True), ("manual",False), ("revoked",None)):
                app = create_app(profile_path=path, flight_token=self.token)

                async def local(scope, receive, send):
                    await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)

                url = "/api/flight"
                with TestClient(local, base_url=self.origin) as client:
                    client.headers.update({"Origin":self.origin, "Authorization":"Bearer "+self.token})
                    status = client.get(url).json()
                    book = status["handover"]
                    self.assertEqual(book["aircraft"]["body_8"]["source"], expected)
                    self.assertTrue(book["aircraft"]["body_4"]["verified"])
                    self.assertTrue(book["aircraft"]["body_5"]["verified"])
                    base = dict(base=book["base"], generation=status["generation"])
                    if expected != "manual":
                        body = dict(base, pair=["body_8","body_4"], ground=True, handover_revision=book["revision"])
                        for extra in ({}, dict(sources={"leader":"body_5"})):
                            self.assertEqual(client.post(url+"/connect",json=dict(body,**extra)).status_code,409)
                    if action is not None:
                        req = dict(base, revision=book["revision"], name="body_8",verified=action,confirmed=True)
                        result = client.post(url+"/handover",json=req)
                        self.assertEqual(result.status_code,200)
                        self.assertIsNone(result.json()["session"])
                        self.assertEqual(result.json()["handover"]["aircraft"]["body_8"]["verified"],action)
                self.assertEqual(path.read_bytes(),before)
            run.assert_not_called()

    def test_airborne_mode_locked_at_connect_requires_specific_confirmation(self):
        for leader in ("ground", "airborne_position"):
            for switch in ("manual", "auto"):
                with self.subTest(leader=leader, switch=switch):
                    self._check_mode_authorization(leader, switch)

    def test_board_unload_requires_distinct_session_authorization_in_both_modes(self):
        for leader in ("ground","airborne_position"):
            with self.subTest(leader=leader):
                self._check_mode_authorization(leader, "auto", board=True)

    def _check_mode_authorization(self, leader, switch, board=False):
        runs, ready = [], Event()
        def worker(run):
            runs.append(run)
            run.latest = dict(phase="GROUND_REVIEW", stamp=time.monotonic_ns(), active=-1, can_start=True)
            ready.set()
            run.abort.wait(5)
            return "MOCK_EXIT"

        with TemporaryDirectory() as folder, patch("web.flight_api.FlightRun.execute", worker):
            path = Path(folder)/"plans.json"
            profile=default_profile(visual_docking=True)
            if board:
                profile["flight_unload"]=dict(enabled=True,duration_s=2.,remaining_pct=10.,auto_hold_ms=250)
            PlanLibrary(path).update("save", {}, profile=profile)
            app = create_app(profile_path=path, flight_token=self.token)
            async def local(scope, receive, send):
                await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)
            url = "/api/flight"
            with TestClient(local, base_url=self.origin) as client:
                client.headers.update({"Origin":self.origin, "Authorization":"Bearer "+self.token})
                status = client.get(url).json()
                self.assertEqual(status["leader_modes"], ["ground", "airborne_position"])
                self.assertEqual(status["offboard_modes"], ["manual", "auto"])
                self.assertEqual(status["unload_modes"], ["manual", "auto"])
                base = dict(base=client.get("/api/workbench").json()["base"], ground=True,
                            generation=status["generation"], leader_mode=leader, offboard_mode=switch)
                payload = dict(base, pair=["body_5", "body_4"], sources={})
                for bad in (base, dict(payload, ground=False), dict(payload, leader_mode=True),
                            dict(payload,child_power_off=True),dict(payload,unload_mode=True),
                            dict(payload,unload_mode="kill"),
                            dict(payload, offboard_mode=True), dict(payload, offboard_mode="bad"),
                            dict(payload, leader_mode="auto")):
                    self.assertEqual(client.post(url+"/connect", json=bad).status_code, 409)
                if board:
                    payload["unload_mode"]="auto"
                else:
                    self.assertEqual(client.post(url+"/connect",json=dict(payload,unload_mode="auto")).status_code,409)
                self.assertFalse(runs)
                self.assertEqual(client.post(url+"/connect", json=payload).status_code, 200)
                self.assertTrue(ready.wait(1))
                run = client.get(url).json()["session"]
                self.assertEqual(run["leader_mode"], leader)
                self.assertEqual(run["offboard_mode"], switch)
                self.assertEqual(run["unload_mode"], "auto" if board else "manual")
                self.assertEqual(runs[0].settings.leader_on_ground, leader=="ground")
                self.assertEqual(client.post(url+"/connect", json=dict(payload, leader_mode="ground")).status_code, 409)
                checks = dict.fromkeys(("route","site","heading","rc","recovery"), True)
                start = dict(id=run["id"], review=run["review"], confirmations=checks)
                if leader != "ground":
                    self.assertEqual(client.post(url+"/start", json=start).status_code, 409)
                    checks["airborne_position"] = True
                if switch == "auto":
                    self.assertEqual(client.post(url+"/start", json=start).status_code, 409)
                    checks["auto_offboard"] = True
                if board:
                    self.assertEqual(run["unload"]["auto_hold_ms"],250)
                    checks["unload"]=True
                    if leader!="ground":
                        checks["airborne_unload"]=True
                    for invalid in (checks,dict(checks,auto_unload=False),dict(checks,auto_unload=1)):
                        self.assertEqual(client.post(url+"/start",json=dict(start,confirmations=invalid)).status_code,409)
                    checks["auto_unload"]=True
                    if leader!="ground":
                        self.assertEqual(client.post(url+"/start",json=dict(start,confirmations=dict(
                            checks,airborne_unload=False))).status_code,409)
                self.assertEqual(client.post(url+"/start",json=dict(start,child_power_off=True)).status_code,409)
                self.assertEqual(client.post(url+"/start", json=dict(start, offboard_mode="auto")).status_code, 409)
                self.assertEqual(client.post(url+"/start", json=dict(start, leader_mode="ground")).status_code, 409)
                self.assertFalse(runs[0].authorized)
                self.assertEqual(client.post(url+"/start", json=start).status_code, 200)
                self.assertTrue(runs[0].authorized)
                self.assertIs(runs[0].summary["auto_unload_authorized"],board)
                self.assertEqual(client.post(url+"/takeover", json={"id":run["id"]}).status_code, 200)

    def test_unload_saved_ground_only_one_confirmed_intent_and_no_raw_thrust(self):
        ready = Event()
        def worker(run):
            run.latest = dict(phase="WAIT_VISUAL_TARGET", stamp=time.monotonic_ns(),
                              active=len(run.plan.points)-1, unload_review="lease")
            run._unload_review = "lease"
            run.confirmations = run.required_confirmations
            run.release.set()
            ready.set()
            run.abort.wait(5)
            return "MOCK_EXIT"

        with TemporaryDirectory() as folder, patch("web.flight_api.FlightRun.execute",worker):
            path = Path(folder)/"plans.json"
            PlanLibrary(path).update("save", {}, profile=default_profile(visual_docking=True))
            app = create_app(profile_path=path,flight_token=self.token)
            async def local(scope,receive,send):
                await app(dict(scope,client=("127.0.0.1",1234)),receive,send)
            url = "/api/flight"
            with TestClient(local,base_url=self.origin) as client:
                client.headers["Origin"] = self.origin
                self.assertEqual(client.post(url+"/unload",json={}).status_code,403)
                client.headers["Authorization"] = "Bearer "+self.token
                before = client.get("/api/workbench").json()
                status = client.get(url).json()
                defaults = status["defaults"]
                self.assertEqual(defaults["unload"],dict(enabled=False,duration_s=3.,remaining_pct=20.,auto_hold_ms=100.))
                points = before["profile"]["points"]
                for p in points:
                    p["arrival"] = defaults["intermediate"]
                points[-1]["arrival"] = defaults["final"]
                config = dict(enabled=True,duration_s=4.5,remaining_pct=22.5)
                body = dict(base=before["base"],generation=status["generation"],points=points,
                            hover=defaults["hover"],xyz=defaults["xyz"],unload=config)
                def post(action,**data):
                    return client.post(url+"/"+action,json=data)
                self.assertEqual(post("configure",**dict(body,unload=dict(config,remaining_pct=0))).status_code,409)
                saved = post("configure",**body)
                self.assertEqual(saved.status_code,200)
                self.assertEqual(PlanLibrary(path).profile["flight_unload"],config)
                base = saved.json()["base"]
                self.assertEqual(post("connect",base=base,ground=True,generation=status["generation"]).status_code,200)
                self.assertTrue(ready.wait(1))
                session = client.get(url).json()["session"]
                self.assertEqual(session["unload"],dict(config,auto_hold_ms=100.))
                self.assertEqual(session["unload_mode"],"manual")
                cmd = dict(id=session["id"],index=len(points)-1,phase=session["phase"],
                           stamp=session["stamp"],review="lease",confirmed=True)
                for bad in (dict(id="old"),dict(confirmed=False),dict(remaining_pct=1),dict(thrust=.2)):
                    self.assertEqual(post("unload",**dict(cmd,**bad)).status_code,409)
                result = post("unload",**cmd)
                self.assertEqual(result.status_code,200)
                self.assertTrue(result.json()["session"]["capture"]["pending"])
                self.assertEqual(post("unload",**cmd).status_code,409)
                self.assertEqual(post("kill",id=session["id"]).status_code,409)
                self.assertEqual(post("takeover",id=session["id"]).status_code,200)

    def test_configure_saved_only_locked_during_flight_and_guarded_trim(self):
        runs = []
        ready = Event()
        def worker(run):
            runs.append(run)
            run.latest = dict(phase="NAVIGATING", stamp=time.monotonic_ns(), active=0)
            run.confirmations = frozenset(("route","site","heading","rc","recovery"))
            run.release.set()
            ready.set()
            run.abort.wait(5)
            return "MOCK_EXIT"

        with TemporaryDirectory() as folder, patch("web.flight_api.FlightRun.execute", worker):
            path = Path(folder)/"plans.json"
            original = default_profile(visual_docking=True)
            PlanLibrary(path).update("save", {}, profile=original)
            app = create_app(profile_path=path, flight_token=self.token)
            async def local(scope, receive, send):
                await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)
            url = "/api/flight"
            with TestClient(local, base_url=self.origin) as client:
                client.headers["Origin"] = self.origin
                for action in ("configure","trim"):
                    self.assertEqual(client.post(url+"/"+action,json={}).status_code,403)
                client.headers["Authorization"] = "Bearer "+self.token
                status = client.get(url).json()
                before = client.get("/api/workbench").json()
                points = before["profile"]["points"]
                for point in points[:-1]:
                    point["arrival"] = status["defaults"]["intermediate"]
                points[-1]["y"] += .03
                points[-1]["arrival"] = dict(status["defaults"]["final"],dwell_s=.7)
                h = dict(status["defaults"]["hover"], offboard_wait_s=38,
                         hover_yaw_max_age_ms=8100.25, handover_yaw_max_age_ms=9300)
                body = dict(base=before["base"], generation=status["generation"],points=points, hover=h)
                def send(action, **payload):
                    return client.post(url+"/"+action,json=payload)
                self.assertEqual(send("configure",**body,gain_per_s=3).status_code,409)
                self.assertEqual(send("configure",**dict(body,hover=dict(h,offboard_wait_s=-1))).status_code,409)
                for bad in (dict(h, hover_yaw_max_age_ms=False), dict(h, handover_yaw_max_age_ms=.5),
                            {k:v for k,v in h.items() if k!="hover_yaw_max_age_ms"}):
                    self.assertEqual(send("configure",**dict(body,hover=bad)).status_code,409)
                xyz = status["defaults"]["xyz"]
                self.assertFalse(xyz["enabled"])
                self.assertEqual(xyz["target_mm"],[None]*3)
                self.assertEqual(xyz["polarity"],[1,1,1,-1])
                self.assertEqual(xyz["yaw_target_deg"],0)
                self.assertEqual((xyz["wait_s"], xyz["duration_s"]), (60,15))
                self.assertEqual((xyz["limit_wait"], xyz["limit_duration"]), (False,False))
                self.assertEqual((xyz["max_offset_mm"], xyz["max_error_mm"]), (100,100))
                for bad in (dict(wait_s=0), dict(duration_s=0), dict(duration_s=-1),
                            dict(limit_wait=1), dict(limit_duration="false"),
                            dict(max_offset_mm=0), dict(max_error_mm=-1)):
                    self.assertEqual(send("configure",**body,xyz=dict(xyz,**bad)).status_code,409)
                self.assertEqual(send("configure",**body,xyz=dict(xyz,polarity=[1,-1,1,1])).status_code,409)
                self.assertEqual(send("configure",**body,xyz=dict(xyz,enabled=True)).status_code,409)
                xyz.update(enabled=True,verified=True,camera_rpy_deg=[0,90,0],target_mm=[11,-12,300],
                           polarity=[1,-1,-1,1], yaw_target_deg=3.5, yaw_verified=True,
                           limit_wait=True,limit_duration=True,wait_s=85.5,duration_s=3600.25,
                           max_offset_mm=650.5,max_error_mm=415.2)
                defaults = status["defaults"]
                t = defaults["tuning"]
                self.assertEqual([t[k] for k in ("vision_rx_ms","vision_age_ms","vision_gap_ms",
                                                 "position_age_ms","yaw_age_ms")], [200,200,200,1000,1000])
                tuning = dict(t, vision_rx_ms=175, vision_age_ms=330, vision_gap_ms=280,
                              final_yaw_max_age_ms=3200, final_yaw_max_gap_ms=2100.5,
                              position_age_ms=4000.25, yaw_age_ms=6000, gain_per_s=.6,
                              heartbeat_timeout_ms=5100, landed_timeout_ms=2400, reset_timeout_ms=4500,
                              estimator_timeout_ms=1800, setpoint_hz=25, speed=.35, yaw_rate=26,
                              reset_position_m=.16, unload_displacement_m=.25, send_gap_ms=250,
                              xyz_gain_per_s=.8, xyz_filter_tau_s=.3, xyz_max_rate_mm_s=65)
                body.update(unload=defaults["unload"], tuning=tuning)
                for bad in (dict(position_age_ms=0), dict(yaw_age_ms=True), dict(vision_age_ms=-1),
                            dict(final_yaw_max_age_ms=0), dict(final_yaw_max_gap_ms=.9),
                            dict(vision_gap_ms=None), dict(vision_rx_ms="100"), dict(filter_tau_s=.1),
                            dict(setpoint_hz=2), dict(send_gap_ms=40), dict(prestream_count=1.1),
                            dict(hover_timeout_s=h['hover_dwell_s']), dict(reset_timeout_ms=0),
                            dict(xyz_max_rate_mm_s=0), dict(sse_timeout_s=0), dict(extra=1)):
                    self.assertEqual(send("configure", **dict(body, tuning=dict(tuning, **bad)), xyz=xyz).status_code,409)
                saved = send("configure",**body,xyz=xyz)
                self.assertEqual(saved.status_code,200)
                self.assertEqual(saved.json()["profile"]["flight_xyz"],xyz)
                self.assertFalse(runs)
                base = saved.json()["base"]
                self.assertEqual(base["version"],2)
                self.assertEqual(PlanLibrary(path).read_version(base["plan_id"],1),original)
                self.assertEqual(PlanLibrary(path).profile["flight_xyz"],xyz)
                self.assertEqual(PlanLibrary(path).profile["flight_tuning"], tuning)
                self.assertEqual(PlanLibrary(path).profile["flight_hover"], h)
                legacy_hover = {k:v for k,v in h.items() if "_yaw_" not in k}
                self.assertEqual(send("configure",**dict(body,base=base,hover=legacy_hover,xyz=xyz)).status_code,409)
                from web.flight_tuning import LEGACY_TUNING_KEYS
                outdated = {k:tuning[k] for k in LEGACY_TUNING_KEYS}
                self.assertEqual(send("configure",**dict(body,base=base,tuning=outdated,xyz=xyz)).status_code,409)
                pre_yaw = {k:v for k,v in tuning.items() if not k.startswith("final_yaw_")}
                self.assertEqual(send("configure",**dict(body,base=base,tuning=pre_yaw,xyz=xyz)).status_code,409)
                self.assertEqual(PlanLibrary(path).profile["flight_tuning"], tuning)
                stale = {k:v for k,v in body.items() if k!="tuning"}
                self.assertEqual(send("configure",**dict(stale,base=base,xyz=xyz)).status_code,409)
                self.assertNotIn("vision", saved.json()["profile"])
                legacy = {k:v for k,v in xyz.items() if k not in ("limit_wait","limit_duration")}
                self.assertEqual(send("configure",**dict(body,base=base,xyz=legacy)).status_code,409)
                legacy = {k:v for k,v in xyz.items() if k not in ("wait_s","duration_s")}
                self.assertEqual(send("configure",**dict(body,base=base,xyz=legacy)).status_code,409)
                legacy = {k:v for k,v in xyz.items() if k not in ("max_offset_mm","max_error_mm")}
                self.assertEqual(send("configure",**dict(body,base=base,xyz=legacy)).status_code,409)
                self.assertEqual(send("configure",**body).status_code,409)
                self.assertEqual(send("connect",base=base,ground=True,generation=status["generation"]).status_code,200)
                self.assertTrue(ready.wait(1))
                self.assertEqual(send("configure",**dict(body,base=base)).status_code,409)
                session = client.get(url).json()["session"]
                self.assertEqual(session["xyz"],xyz)
                self.assertEqual(session["settings"]["vision_sign"],1)
                self.assertEqual(session["settings"]["wait_s"],85.5)
                self.assertTrue(session["settings"]["limit_wait"])
                self.assertTrue(session["settings"]["limit_duration"])
                self.assertEqual(session["settings"]["duration_s"],3600.25)
                self.assertEqual({k:session["settings"][k] for k in tuning},tuning)
                self.assertEqual({k:session["settings"][k] for k in h},h)
                self.assertEqual(runs[0].position_alignment.config["max_rate_mm_s"],65)
                self.assertEqual(runs[0].position_alignment.config["filter_tau_s"],.3)
                self.assertEqual(send("configure",**dict(body,base=base,xyz=xyz,
                                 tuning=dict(tuning,yaw_age_ms=100))).status_code,409)
                self.assertEqual(runs[0].settings.yaw_age_ms,6000)
                self.assertEqual(send("configure",**dict(body,base=base,xyz=dict(xyz,max_offset_mm=200))).status_code,409)
                self.assertEqual(runs[0].position_alignment.config["max_offset_mm"],650.5)
                self.assertEqual(runs[0].position_alignment.max_error_mm,415.2)
                self.assertEqual(send("configure",**dict(body,base=base,xyz=dict(xyz,wait_s=30))).status_code,409)
                self.assertEqual(send("configure",**dict(body,base=base,xyz=dict(xyz,duration_s=60))).status_code,409)
                self.assertEqual(runs[0].settings.duration_s,3600.25)
                self.assertEqual(runs[0].yaw_target_deg,3.5)
                self.assertEqual(runs[0].position_alignment.polarity,(1,-1,-1))
                self.assertEqual(send("configure",**dict(body,base=base,xyz=dict(xyz,polarity=[1,1,1,-1]))).status_code,409)
                self.assertEqual(runs[0].position_alignment.config["target_mm"],(11,-12,300))
                self.assertEqual(session["settings"]["offboard_wait_s"],38)
                self.assertEqual(session["arrivals"][-1]["dwell_s"],.7)
                trim = dict(id=session["id"],phase="NAVIGATING",index=0,revision=0,
                            stamp=session["stamp"],axis="x",delta=.01)
                self.assertEqual(send("trim",**dict(trim,index=2)).status_code,409)
                self.assertEqual(send("trim",**trim).status_code,200)
                self.assertEqual(send("trim",**trim).status_code,409)
                self.assertEqual(send("takeover",id=session["id"]).status_code,200)
            self.assertEqual(PlanLibrary(path).profile["points"],points)

    def test_disabled_by_default_and_mutually_exclusive_authorization(self):
        with TestClient(create_app(profile_path=None)) as client:
            self.assertFalse(client.get("/api/flight-enabled").json()["enabled"])
            self.assertIn(client.post("/api/flight/connect", json={}).status_code, (404,405))
            self.assertIn(client.post("/api/flight/vision-start", json={}).status_code, (404,405))
        with self.assertRaises(ValueError):
            create_app(profile_path=None, flight_token="weak")
        with self.assertRaises(ValueError):
            create_app(profile_path=None, local_flight=True, flight_token=self.token)

    def test_retired_diagnostic_routes_absent_with_and_without_flight(self):
        retired = {
            "/api/state": "GET", "/api/plan": "PUT", "/api/next-waypoint": "POST",
            "/api/rehearsal/{action}": "POST", "/api/visual-yaw/{action}": "POST",
            "/api/visual-direction-review": "POST", "/api/yaw-shadow/{action}": "POST",
            "/api/yaw-shadow.csv": "GET",
        }

        def forbidden(*args, **kwargs):
            self.fail("Loading the workbench must never start a vision receiver")

        for live in (False, True):
            with self.subTest(live=live):
                app = create_app(profile_path=None, local_flight=live, receiver_factory=forbidden)
                self.assertTrue(retired.keys().isdisjoint(app.openapi()["paths"]))

                async def local(scope, receive, send):
                    await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)

                headers = {"Origin": self.origin, "Sec-Fetch-Site": "same-origin",
                           "X-Multi-UAV-Client": "flight-workbench"}
                with TestClient(local, base_url=self.origin, headers=headers) as client:
                    before = client.get("/api/workbench").json()
                    self.assertNotIn("/api/workbench/{action}", app.openapi()["paths"])
                    self.assertTrue(set(before).isdisjoint({"phase", "mode", "paused", "vision",
                                                              "elapsed_s", "tracking_error_m", "active"}))
                    for action in ("start", "reset", "ground_confirmed", "pilot_takeoff", "manual_handover",
                                   "pilot_takeover", "future", "pause", "resume", "leader_step", "tag",
                                   "position_feedback", "simulated_drift", "expired_frame"):
                        result = client.post("/api/workbench/"+action, json=dict(
                            profile=before["profile"], base=before["base"], revision=before["revision"]))
                        self.assertIn(result.status_code, (404, 405), action)
                    for path, method in retired.items():
                        response = client.request(method, path.format(action="start"))
                        self.assertIn(response.status_code, (404, 405), path)
                    self.assertEqual(client.get("/api/workbench").json(), before)
                    if live:
                        status = client.get("/api/flight").json()
                        self.assertFalse(status["busy"])
                        self.assertIsNone(status["session"])
                        self.assertFalse(status["vision_preview"]["active"])

    def test_local_workbench_no_code_and_no_implicit_device_access(self):
        app = create_app(profile_path=None, local_flight=True)
        peer = "127.0.0.1"
        async def local(scope, receive, send):
            await app(dict(scope, client=(peer, 1234)), receive, send)

        headers = {"Sec-Fetch-Site": "same-origin", "X-Multi-UAV-Client": "flight-workbench"}
        with patch("web.flight_api.FlightRun") as run, TestClient(local, base_url=self.origin) as client:
            self.assertTrue(client.get("/api/flight-enabled").json()["local_ui"])
            url = "/api/flight"
            self.assertEqual(client.get(url).status_code, 403)
            self.assertEqual(client.get(url, headers={"Sec-Fetch-Site":"same-origin"}).status_code, 403)
            client.headers.update(headers)
            status = client.get(url)
            self.assertEqual(status.status_code, 200)
            self.assertFalse(status.json()["busy"])
            self.assertIsNone(status.json()["session"])
            self.assertEqual(client.get(url, headers={"Sec-Fetch-Site":"cross-site"}).status_code, 403)
            self.assertEqual(client.get(url, headers={"Host":"external.test"}).status_code, 403)
            self.assertEqual(client.post(url+"/connect", json={}).status_code, 403)
            client.headers["Origin"] = self.origin
            self.assertEqual(client.post(url+"/connect", json={}, headers={"Origin":"http://external.test"}).status_code, 403)
            for action in ("connect", "start", "trim", "takeover"):
                self.assertEqual(client.post(url+"/"+action, json={}).status_code, 409)
            peer = "192.0.2.2"
            self.assertEqual(client.get(url).status_code, 403)
            run.assert_not_called()

    def test_camera_preview_is_explicit_fresh_and_independent_of_ground_telemetry(self):
        readers = []
        class Reader:
            def __init__(self, monitor, **options):
                readers.append(self)
                self.monitor = monitor
                self.options = options

            def start(self):
                self.running = True

            def request_stop(self):
                self.monitor.end_connection()

            def stop(self):
                self.running = False

        with TemporaryDirectory() as folder, patch("web.flight_api.FlightRun") as run:
            path = Path(folder)/"plans.json"
            from web.flight_tuning import flight_defaults
            tuning = dict(flight_defaults()["tuning"], sse_timeout_s=.8, sse_reconnect_s=.4,
                          vision_rx_ms=180, vision_gap_ms=115, vision_age_ms=310)
            PlanLibrary(path).update("save", {}, profile=dict(default_profile(visual_docking=True),
                                                            flight_tuning=tuning))
            saved = path.read_bytes()
            app = create_app(profile_path=path, local_flight=True, receiver_factory=Reader)
            async def local(scope, receive, send):
                await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)
            url = "/api/flight"
            with TestClient(local, base_url=self.origin) as client:
                client.headers.update({"Sec-Fetch-Site":"same-origin", "X-Multi-UAV-Client":"flight-workbench"})
                def state():
                    status = client.get(url).json()
                    self.assertFalse(status["busy"])
                    self.assertIsNone(status["session"])
                    return status["vision_preview"]
                initial = state()
                self.assertFalse(initial["active"])
                self.assertIsNone(initial["data"])
                start, stop = url+"/vision-start", url+"/vision-stop"
                body = dict(id=initial["id"])
                self.assertEqual(client.post(start, json=body).status_code, 403)
                client.headers["Origin"] = self.origin
                self.assertEqual(client.post(start, json=dict(body, url="http://other")).status_code, 409)
                self.assertEqual(client.post(start, json={"id":"old"}).status_code, 409)
                self.assertFalse(readers)
                current = client.post(start, json=body).json()["vision_preview"]
                self.assertTrue(current["active"])
                self.assertFalse(current["data"]["control_enabled"])
                self.assertEqual(client.post(start, json=body).status_code, 409)
                self.assertEqual(client.post(stop, json=body).status_code, 409)
                self.assertEqual(len(readers), 1)
                self.assertEqual(readers[0].options, dict(timeout_s=.8, reconnect_s=.4))
                self.assertEqual((current["max_rx_ms"], current["max_age_ms"], current["max_gap_ms"]),
                                 (180,310,115))
                ground = dict(ground=True, base=client.get("/api/workbench").json()["base"],
                              generation=client.get(url).json()["generation"])
                self.assertEqual(client.post(url+"/connect", json=ground).status_code, 409)
                monitor = readers[0].monitor
                monitor.begin_connection()
                self.assertEqual(state()["data"]["reason"], "WAITING_TARGET")
                event = dict(valid=True, frame_id=9, stamp_ns=10, tag_id=0,
                             tag_xyz_mm=[0,-2,300], arm_yaw_deg=0, aircraft_yaw_deg=3,
                             yaw_error_deg=3, yaw_ok=False)
                monitor.accept(json.dumps(event), receipt_ns=time.monotonic_ns()-250_000_000)
                stale = state()["data"]
                self.assertEqual(stale["reason"], "STALE_TARGET")
                self.assertIsNone(stale["target"])
                monitor.accept(json.dumps(dict(event, frame_id=10, stamp_ns=500_000_010)))
                live = state()["data"]
                self.assertTrue(live["usable"])
                self.assertEqual(live["target"]["tag_xyz_mm"], [0,-2,300])
                self.assertEqual(live["target"]["yaw_error_deg"], 3)
                self.assertEqual(live["timing_mode"], "RECEIPT")
                monitor.accept('{"valid":false, "child_power_off":true, "stamp_ns":null}')
                no_tag = state()["data"]
                self.assertTrue(no_tag["connected"])
                self.assertIs(no_tag["child_power_off"], True)
                self.assertFalse(no_tag["control_enabled"])
                self.assertEqual(no_tag["reason"], "INVALID_TARGET")
                self.assertIsNone(no_tag["target"])
                monitor.end_connection()
                self.assertFalse(state()["data"]["connected"])
                monitor.begin_connection()
                self.assertIsNone(state()["data"]["target"])
                self.assertIsNone(state()["data"]["child_power_off"])
                end = dict(id=current["id"])
                stopping = client.post(stop, json=end).json()["vision_preview"]
                self.assertTrue(stopping["stopping"])
                self.assertIsNone(stopping["data"])
                self.assertEqual(client.post(url+"/connect", json=ground).status_code, 409)
                readers[0].running = False
                idle = state()
                self.assertFalse(idle["active"])
                self.assertEqual(client.post(start, json=body).status_code, 409)
                self.assertEqual(client.post(start, json={"id":idle["id"]}).status_code, 200)
                self.assertEqual(client.post(stop, json=end).status_code, 409)
                self.assertEqual(len(readers), 2)
                self.assertIsNot(readers[1].monitor, monitor)
                self.assertIsNone(state()["data"]["target"])
            self.assertFalse(readers[1].running)
            self.assertEqual(saved, path.read_bytes())
            run.assert_not_called()

    def test_camera_preview_idle_disconnects_real_reader_with_fake_stream(self):
        from email.message import Message
        from vision.target_stream import TARGET_STREAM_URL
        from vision.read_only_receiver import ReadOnlyVisionReceiver
        stopped, delivered = Event(), Event()
        class Replay:
            headers = Message()
            headers["Content-Type"] = "text/event-stream"
            def __enter__(self):
                self.lines = iter((b"event: target\n", b'data: {"valid":false}\n', b"\n"))
                return self
            def __exit__(self, *args):
                stopped.set()
            def readline(self, limit):
                line = next(self.lines, None)
                if line is None:
                    delivered.set()
                    time.sleep(.005)
                    return b": keepalive\n"
                return line
        app = create_app(profile_path=None, local_flight=True, receiver_factory=ReadOnlyVisionReceiver)
        async def local(scope, receive, send):
            await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)
        with patch("web.vision_preview.VisionPreview.IDLE_SECONDS", .15), \
                patch("vision.read_only_receiver.build_opener") as opener, \
                TestClient(local, base_url=self.origin) as client:
            client.headers.update({"Sec-Fetch-Site":"same-origin", "X-Multi-UAV-Client":"flight-workbench",
                                   "Origin":self.origin})
            opener.return_value.open.return_value = Replay()
            url = "/api/flight"
            preview = client.get(url).json()["vision_preview"]
            opener.assert_not_called()
            self.assertEqual(client.post(url+"/vision-start", json={"id":preview["id"]}).status_code, 200)
            self.assertTrue(delivered.wait(1))
            req = opener.return_value.open.call_args.args[0]
            self.assertEqual((req.get_method(), req.full_url), ("GET", TARGET_STREAM_URL))
            self.assertEqual(client.get(url).json()["vision_preview"]["data"]["reason"],"INVALID_TARGET")
            self.assertTrue(stopped.wait(2))
            self.assertFalse(client.get(url).json()["vision_preview"]["active"])
            opener.return_value.open.assert_called_once()

    def test_local_operator_only_and_one_shot_route_confirmation(self):
        ready = Event()
        runs = []
        def fake_worker(run):
            runs.append(run)
            run.latest = dict(phase="GROUND_REVIEW", stamp=time.monotonic_ns(), can_start=True)
            ready.set()
            run.abort.wait(5)
            return "MOCK_EXIT"

        with TemporaryDirectory() as folder, patch("web.flight_api.FlightRun.execute", fake_worker):
            path = Path(folder)/"plans.json"
            plan = default_profile(visual_docking=True)
            plan["points"] = plan["points"][-2:]
            PlanLibrary(path).update("save", {}, profile=plan)
            app = create_app(profile_path=path, flight_token=self.token)
            async def local(scope, receive, send):
                await app(dict(scope, client=("127.0.0.1", 1234)), receive, send)

            url = "/api/flight"
            with TestClient(local, base_url=self.origin) as client:
                self.assertEqual(client.get(url).status_code, 403)
                client.headers["Authorization"] = "Bearer "+self.token
                self.assertEqual(client.get(url, headers={"Host":"external.test"}).status_code, 403)
                self.assertEqual(client.post(url+"/connect", json={}).status_code, 403)
                self.assertEqual(client.post(url+"/connect", json={},
                                 headers={"Origin":"http://external.test"}).status_code, 403)
                client.headers["Origin"] = self.origin
                status = client.get(url).json()
                self.assertFalse(status["busy"])
                base = client.get("/api/workbench").json()["base"]
                body = dict(base=base, generation=status["generation"], ground=True)
                def send(action, **payload):
                    return client.post(url+"/"+action, json=payload)
                self.assertEqual(send("connect", **dict(body, base={})).status_code, 409)
                self.assertEqual(send("connect", **body, points=[]).status_code, 409)
                self.assertFalse(runs)
                self.assertEqual(send("connect", **body).status_code, 200)
                self.assertTrue(ready.wait(1))
                self.assertIsNone(client.get(url).json()["vision_preview"])
                for action in ("vision-start", "vision-stop"):
                    self.assertEqual(send(action, id=status["vision_preview"]["id"]).status_code, 409)
                other = PlanLibrary(path)
                with self.assertRaises(ValueError):
                    with other.flight_lock():
                        self.fail("second operator acquired the transport")
                with self.assertRaises(ValueError):
                    other.update("save", {}, profile=plan)
                self.assertEqual(send("connect", **body).status_code, 409)
                self.assertTrue(client.get("/api/workbench").json()["flight_busy"])
                self.assertEqual(client.post("/api/workbench/save",json={}).status_code,409)
                session = client.get(url).json()["session"]
                self.assertEqual(session["points"], plan["points"])
                checks = dict(route=True, site=True, heading=True, rc=True, recovery=True)
                key = session["id"]
                review = session["review"]
                self.assertEqual(send("start", id="old", review=review, confirmations=checks).status_code,409)
                self.assertEqual(send("start", id=key, review="1", confirmations=checks).status_code,409)
                self.assertEqual(send("start", id=key, review=review, confirmations=dict(checks, route=1)).status_code,409)
                self.assertFalse(runs[0].authorized)
                self.assertEqual(send("start", id=key, review=review, confirmations=checks).status_code,200)
                self.assertTrue(runs[0].authorized)
                self.assertEqual(send("start", id=key, review=review, confirmations=checks).status_code,409)
                self.assertEqual(send("takeover", id="old").status_code,409)
                self.assertEqual(send("takeover", id=key).status_code,200)
                self.assertTrue(runs[0].cancelled())
                self.assertEqual(send("connect", **body).status_code,409)
                self.assertEqual(len(runs), 1)
            with other.flight_lock():
                pass
            path.write_text("{}")
            with self.assertRaisesRegex(ValueError, "磁盘方案已变更"):
                with other.flight_lock():
                    self.fail("opened an externally replaced plan")


class PlanApiTests(unittest.TestCase):
    def test_visual_docking_template_is_offline_and_does_not_replace_active_plan(self):
        url = "/api/workbench"
        with TestClient(create_app(profile_path=None)) as client:
            original = client.get(url).json()
            preset = client.get(url+"/defaults?visual_docking=true").json()
            self.assertEqual(len(preset["points"]), 4)
            self.assertEqual(preset["points"][-1]["z"], .314868)
            self.assertNotIn("vision", preset)
            self.assertNotIn("vision", original["profile"])
            self.assertEqual(client.get(url).json(), original)
            self.assertFalse(client.get("/api/flight-enabled").json()["enabled"])

    def test_simultaneous_saves_only_one_can_commit_the_same_base(self):
        url = "/api/workbench"
        with TemporaryDirectory() as folder:
            path = Path(folder)/"workbench.json"
            with TestClient(create_app(profile_path=path)) as client:
                initial = client.get(url).json()
                ready = Barrier(2, timeout=5)
                edits = [dict(path=["ground", "heartbeat_rate_hz"], value=3.5),
                         dict(path=["aircraft", "body_4", "label"], value="子机四")]

                def submit(change):
                    ready.wait()
                    return client.post(url+"/save", json=dict(
                        revision=initial["revision"], base=initial["base"], changes=[change]))

                with ThreadPoolExecutor(max_workers=2) as pool:
                    responses = list(pool.map(submit, edits))
                statuses = [r.status_code for r in responses]
                self.assertCountEqual(statuses, [200, 409])
                loser = statuses.index(409)
                self.assertEqual(responses[loser].headers["X-Workbench-Conflict"], "stale")
                current = client.get(url).json()
                self.assertEqual(current, responses[statuses.index(200)].json())
                self.assertEqual(current["plan"]["version"], 1)
                self.assertEqual(PlanLibrary(path).profile, current["profile"])
                retry = client.post(url+"/save", json=dict(revision=current["revision"],
                    base=current["base"], changes=[edits[loser]]))
                self.assertEqual(retry.status_code, 200)
                self.assertEqual(retry.json()["plan"]["version"], 2)
                saved = PlanLibrary(path).profile
                self.assertEqual(saved["ground"]["heartbeat_rate_hz"], 3.5)
                self.assertEqual(saved["aircraft"]["body_4"]["label"], "子机四")

    def test_named_plans_http_compare_and_swap_and_history_are_offline(self):
        def forbidden(*args):
            self.fail("Plan actions cannot open receivers")

        url = "/api/workbench"
        with TemporaryDirectory() as folder:
            path = Path(folder)/"workbench.json"
            with TestClient(create_app(receiver_factory=forbidden,
                                       profile_path=path)) as client:
                start = client.get(url).json()
                self.assertEqual(start["base"]["revision"], start["revision"])
                self.assertEqual(start["plan"]["version"], 0)
                self.assertFalse(path.exists())

                def event(s, action, **fields):
                    response = client.post(url+"/"+action, json=dict(
                        revision=s["revision"], base=s["base"], **fields))
                    self.assertEqual(response.status_code, 200, response.text)
                    result = response.json()
                    self.assertNotIn("phase", result)
                    return result

                label_edit = dict(path=["aircraft", "body_4", "label"], value="子机四")
                heartbeat = dict(path=["ground", "heartbeat_rate_hz"], value=3.5)
                b = event(start, "save", changes=[label_edit])
                stale = client.post(url+"/save", json=dict(
                    revision=b["revision"], base=start["base"], changes=[heartbeat]))
                self.assertEqual(stale.status_code, 409)
                self.assertEqual(stale.headers["X-Workbench-Conflict"], "stale")
                self.assertEqual(client.get(url).json(), b)
                a = event(b, "save", changes=[heartbeat])
                self.assertEqual(a["profile"]["aircraft"]["body_4"]["label"], "子机四")
                self.assertEqual(a["profile"]["ground"]["heartbeat_rate_hz"], 3.5)
                self.assertEqual(a["plan"]["version"], 2)
                listing = client.get(url+"/plans").json()
                self.assertEqual(listing["base"], a["base"])
                self.assertEqual([entry["version"] for entry in listing["plans"][0]["history"]], [2, 1])
                route = url+"/plans/"+a["plan"]["id"]
                self.assertEqual(client.get(route+"/1").json()["profile"], b["profile"])
                self.assertEqual(client.get(route+"/2").json()["profile"], a["profile"])
                self.assertEqual(client.get(route+"/3").status_code, 409)
                self.assertEqual(client.get(url+"/plans/absent/1").status_code, 409)
                backup = event(a, "save_as", name="方案 B", profile=b["profile"])
                self.assertNotEqual(backup["plan"]["id"], a["plan"]["id"])
                renamed = event(backup, "rename_plan", plan_id=backup["plan"]["id"], name="方案 C")
                self.assertEqual(renamed["profile"], b["profile"])
                selected = event(renamed, "select_plan", plan_id=a["plan"]["id"])
                self.assertEqual(selected["profile"], a["profile"])
                original = path.read_bytes()
                self.assertIn(client.post(url+"/start", json=dict(profile=selected["profile"],
                    revision=selected["revision"],base=selected["base"])).status_code, (404, 405))
                self.assertEqual(path.read_bytes(), original)
            with TestClient(create_app(receiver_factory=forbidden,
                                       profile_path=path)) as client:
                reopened = client.get(url).json()
                self.assertNotIn("phase", reopened)
                self.assertEqual(reopened["profile"], a["profile"])
                self.assertNotEqual(reopened["base"]["session"], a["base"]["session"])
                removed = event(reopened, "delete_plan", plan_id=renamed["plan"]["id"])
                self.assertEqual(removed["plan"], selected["plan"])
                self.assertEqual(len(client.get(url+"/plans").json()["plans"]), 1)

    def test_file_preview_validates_without_writing_and_discards_legacy_tag(self):
        url = "/api/workbench"
        with TemporaryDirectory() as folder:
            path = Path(folder)/"workbench.json"
            with TestClient(create_app(profile_path=path)) as client:
                original = client.get(url).json()
                p = original["profile"]
                self.assertEqual(client.post(url+"/validate", json=p).json(), p)
                legacy = legacy_profile(p, 6)
                self.assertTrue(all("airframe" not in a for a in p["aircraft"].values()))
                self.assertEqual(client.post(url+"/validate", json=legacy).json(), p)
                self.assertEqual(client.post(url+"/validate", json=dict(legacy, version=7)).status_code, 409)
                for bad in ({"path": "/etc/passwd"}, {"version": 999}, dict(p, execute=True),
                            dict(p, points=[]), dict(p, limits=dict(speed_mps=-2))):
                    self.assertEqual(client.post(url+"/validate", json=bad).status_code, 409)
                self.assertEqual(client.get(url).json(), original)
                self.assertFalse(path.exists())
                legacy["aircraft"][legacy["follower"]]["tag"]["tag_id"] = 12
                normalized = client.post(url+"/validate", json=legacy).json()
                self.assertTrue(all({"camera", "tag"}.isdisjoint(a) for a in normalized["aircraft"].values()))
                self.assertEqual(normalized, p)
                res = client.post(url+"/save_as", json=dict(profile=normalized, name="导入样例",
                    base=original["base"], revision=original["revision"]))
                self.assertEqual(res.status_code, 200)
                saved = res.json()
                from web.flight_session import saved_route
                saved_route(saved["profile"]).require_handovers()
                self.assertNotIn("tag_id", path.read_text())
                self.assertEqual(client.get(url).json(), saved)

    def test_old_profile_import_preserves_real_fields_and_ignores_synthetic_sources(self):
        from web.flight_tuning import flight_defaults
        defaults = flight_defaults()
        p = dict(default_profile(visual_docking=True), flight_hover=defaults["hover"],
                 flight_xyz=defaults["xyz"], flight_tuning=defaults["tuning"], flight_unload=defaults["unload"])
        with TestClient(create_app(profile_path=None)) as client:
            url = "/api/workbench"
            before = client.get(url).json()
            for version in (5, 6, 7, 8, 9, 10):
                old = legacy_profile(p, version)
                if version == 10:
                    old["flight_xyz"]["tag_id"] = 12
                if version < 8:
                    old["startup"] = "auto"
                    old["hover"]["max_speed_mps"] = .42
                    old["simulation"]["vision_delay_ms"] = 521
                if version < 9:
                    old["vision"].update(enabled=False, wait_s=27)
                self.assertEqual(client.post(url+"/validate", json=old).json(), p)
            self.assertEqual(client.get(url).json(), before)

    def test_invalid_or_stale_edits_do_not_replace_current_plan(self):
        with TestClient(create_app(profile_path=None)) as client:
            url = "/api/workbench"
            before = client.get(url).json()
            self.assertEqual(before["profile"]["version"], 11)
            for key in ("hover", "simulation", "limits", "startup", "vision"):
                self.assertNotIn(key, before["profile"])
                response = client.post(url+"/save", json=dict(base=before["base"], revision=0,
                    changes=[dict(path=[key],value={})]))
                self.assertEqual(response.status_code, 409)
            self.assertEqual(client.get(url).json(), before)

    def test_workbench_fleet_selection_is_validated_and_persisted(self):
        with TemporaryDirectory() as directory:
            path = Path(directory)/"fleet.json"
            with TestClient(create_app(profile_path=path)) as client:
                state = client.get("/api/workbench").json()
                p = state["profile"]
                fleet = p["aircraft"]
                fleet["tag-7"] = dict(fleet["body_4"], label="试验子机", ip="192.0.2.7",
                                      local_port=14554, sys_id=7, frame_check=None)
                fleet["body_4"]["enabled"] = False
                for bad in (dict(leader="tag-7"), dict(follower="body_5"), dict(follower="none")):
                    res = client.post("/api/workbench/save",
                                      json=dict(base=state["base"], revision=state["revision"], profile=dict(p, **bad)))
                    self.assertEqual(res.status_code, 409)
                self.assertFalse(path.exists())
                p["follower"] = "tag-7"
                res = client.post("/api/workbench/save", json=dict(base=state["base"], revision=state["revision"], profile=p))
                self.assertEqual(res.status_code, 200, res.text)
                saved = res.json()
                self.assertEqual(saved["profile"], p)
                self.assertEqual(saved["preview"], state["preview"])
                self.assertTrue(set(saved).isdisjoint({"leader", "follower", "targets", "phase", "vision"}))
            with TestClient(create_app(profile_path=path)) as client:
                s = client.get("/api/workbench").json()
                self.assertEqual(s["profile"], p)
                self.assertEqual(s["preview"], saved["preview"])
                self.assertEqual(s["profile"]["follower"], "tag-7")
                res = client.post("/api/workbench/save", json=dict(revision=s["revision"], profile=p))
                self.assertEqual(res.status_code, 409)


if __name__ == "__main__":
    unittest.main()
