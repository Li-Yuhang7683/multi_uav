"""Local offline WebUI API. No MAVLink transport or real flight command route."""
from contextlib import asynccontextmanager
import os
from pathlib import Path
from fastapi import FastAPI, HTTPException
from fastapi.responses import PlainTextResponse
from fastapi.staticfiles import StaticFiles
from web.mission_preview import MissionPreview
from vision.target_stream import LatestVisionTarget
from vision.yaw_alignment_preview import direction_hint
from vision.read_only_receiver import ReadOnlyVisionReceiver


def create_app(*, enable_vision=False):
    workspace=MissionPreview()
    monitor=LatestVisionTarget()

    @asynccontextmanager
    async def lifespan(app):
        receiver=ReadOnlyVisionReceiver(monitor) if enable_vision else None
        if receiver is not None:
            receiver.start()
        try:
            yield
        finally:
            if receiver is not None:
                receiver.stop()

    app=FastAPI(title="Multi-UAV Offline Mission Console", lifespan=lifespan)

    def handle(fn):
        try:
            return fn()
        except (ValueError, TypeError, OverflowError, KeyError) as exc:
            raise HTTPException(status_code=409,detail=str(exc)) from exc

    @app.get("/api/state")
    def state():
        return {"mission":workspace.snapshot(),"vision":monitor.snapshot()}

    @app.put("/api/plan")
    def configure(body: dict):
        return handle(lambda: workspace.configure(body["revision"],body["plan"],body["limits"]))

    @app.post("/api/rehearsal/{action}")
    def action(action: str, body: dict):
        return handle(lambda: workspace.action(body["revision"],action))

    @app.post("/api/next-waypoint")
    def edit(body: dict):
        return handle(lambda: workspace.edit(body["revision"],body["action"],
                                             body["expected_stage"],body["point"]))

    @app.post("/api/visual-yaw/{action}")
    def visual_yaw(action: str, body: dict):
        return handle(lambda: workspace.visual_yaw_action(body["revision"],action,body))

    @app.post("/api/visual-direction-review")
    def direction_review(body: dict):
        return handle(lambda: direction_hint(body["before"],body["after"]))

    dist=Path(__file__).resolve().parent/"frontend"/"dist"
    if dist.is_dir():
        app.mount("/",StaticFiles(directory=dist,html=True),name="frontend")
    else:
        @app.get("/",response_class=PlainTextResponse)
        def instructions():
            return "Offline API ready. Build web/frontend with npm install and npm run build."
    return app


app=create_app(enable_vision=os.getenv("MULTI_UAV_VISION_READ_ONLY")=="1")
