"""Local WebUI. Real flight routes require a separate, explicit process opt-in."""
from contextlib import asynccontextmanager
import os
from pathlib import Path
from fastapi import FastAPI, HTTPException
from fastapi.responses import PlainTextResponse
from fastapi.staticfiles import StaticFiles
from web.workbench_plans import PlanWorkspace, StaleEdit
from web.workbench_profile import PROFILE_PATH, default_profile, validate_profile
from vision.read_only_receiver import ReadOnlyVisionReceiver


def create_app(*, receiver_factory=ReadOnlyVisionReceiver,
               profile_path=PROFILE_PATH, flight_token=None, local_flight=False):
    workbench=PlanWorkspace(profile_path)

    @asynccontextmanager
    async def lifespan(app):
        try:
            yield
        finally:
            if flight is not None:
                await flight.close()

    app=FastAPI(title="Multi-UAV Mission Console", lifespan=lifespan)
    flight = None
    if flight_token or local_flight:
        if flight_token and local_flight:
            raise ValueError("本机工作台和令牌接口不能同时启用")
        from web.flight_api import install_flight_api
        flight = install_flight_api(app, workbench, flight_token, local_ui=local_flight,
                                    receiver_factory=receiver_factory)

    @app.get("/api/flight-enabled")
    async def flight_enabled():
        return {"enabled": flight is not None, "busy": bool(flight and flight.busy),
                "local_ui": local_flight}

    def handle(fn):
        try:
            return fn()
        except StaleEdit as exc:
            raise HTTPException(status_code=409, detail=str(exc),
                                headers={"X-Workbench-Conflict": "stale"}) from exc
        except (ValueError, TypeError, OverflowError, KeyError) as exc:
            raise HTTPException(status_code=409,detail=str(exc)) from exc

    @app.get("/api/workbench")
    async def plan_state():
        state = workbench.snapshot()
        if flight is not None:
            state["flight_busy"] = flight.busy
        return state

    @app.get("/api/workbench/plans")
    async def plans():
        return dict(base=workbench.edit_base(), plans=workbench.library.catalog())

    @app.get("/api/workbench/plans/{plan_id}/{version}")
    async def plan_version(plan_id: str, version: int):
        profile = handle(lambda: workbench.library.read_version(plan_id, version))
        return dict(base=workbench.edit_base(), profile=profile)

    @app.post("/api/workbench/validate")
    async def validate_import(body: dict):
        # Parse only a profile object. The client cannot select a server path.
        return handle(lambda: validate_profile(body))

    @app.get("/api/workbench/defaults")
    async def plan_defaults(visual_docking: bool = False):
        try:
            return default_profile(visual_docking=visual_docking)
        except (ValueError, TypeError, KeyError, OverflowError, OSError) as exc:
            raise HTTPException(status_code=409, detail="项目默认飞机配置不可用，当前方案未更改") from exc

    def plan_handler(action):
        async def update_plan(body: dict):
            if flight is not None and flight.busy:
                raise HTTPException(409, "实机会话期间方案已锁定")
            return handle(lambda: workbench.action(action, body))
        return update_plan

    for action in PlanWorkspace.ACTIONS:
        app.add_api_route(f"/api/workbench/{action}", plan_handler(action),
                          methods=["POST"], name=f"plan_{action}")

    dist=Path(__file__).resolve().parent/"frontend"/"dist"
    if dist.is_dir():
        app.mount("/",StaticFiles(directory=dist,html=True),name="frontend")
    else:
        @app.get("/",response_class=PlainTextResponse)
        def instructions():
            return "WebUI API ready. Build web/frontend with npm install and npm run build."
    return app


app=create_app(flight_token=os.getenv("MULTI_UAV_FLIGHT_TOKEN"),
               local_flight=os.getenv("MULTI_UAV_LOCAL_FLIGHT")=="1")
