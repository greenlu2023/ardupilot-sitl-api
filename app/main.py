import asyncio
import logging
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import Body, FastAPI, HTTPException
from fastapi.responses import FileResponse

from app.drone_controller import DroneController, DroneControllerError
from app.models import CommandResponse, DroneStatus, GotoRequest, TakeoffRequest

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)

STATIC_DIR = Path(__file__).parent / "static"
controller = DroneController()


@asynccontextmanager
async def lifespan(_app: FastAPI):
    controller.start()
    try:
        yield
    finally:
        controller.stop()


app = FastAPI(
    title="ArduPilot SITL Drone Control API",
    description=(
        "FastAPI service controlling an ArduPilot Quadcopter SITL instance via "
        "MAVLink-router (shared with QGroundControl on the host)."
    ),
    version="1.0.0",
    lifespan=lifespan,
)


@app.get("/", include_in_schema=False)
async def serve_dashboard():
    return FileResponse(STATIC_DIR / "index.html")


@app.get("/health", tags=["Telemetry"])
async def health():
    status = controller.get_status()
    return {
        "ok": True,
        "mavlink_connected": status.connected,
        "mode": status.mode,
        "armed": status.armed,
    }


@app.get("/status", response_model=DroneStatus, tags=["Telemetry"])
async def get_status():
    return controller.get_status()


@app.post("/takeoff", response_model=CommandResponse, tags=["Flight Control"])
async def takeoff(payload: TakeoffRequest = Body(default_factory=TakeoffRequest)):
    try:
        status = await asyncio.to_thread(controller.takeoff, payload.altitude)
        return CommandResponse(
            ok=True,
            command="takeoff",
            message=f"Takeoff command accepted (target altitude: {payload.altitude}m).",
            target={"altitude": payload.altitude},
            status=status,
        )
    except DroneControllerError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@app.post("/land", response_model=CommandResponse, tags=["Flight Control"])
async def land():
    try:
        status = await asyncio.to_thread(controller.land)
        return CommandResponse(
            ok=True,
            command="land",
            message="Switched to LAND mode. Drone is descending in place.",
            status=status,
        )
    except DroneControllerError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@app.post("/rtl", response_model=CommandResponse, tags=["Flight Control"])
async def rtl():
    try:
        status = await asyncio.to_thread(controller.rtl)
        return CommandResponse(
            ok=True,
            command="rtl",
            message="Switched to RTL mode. Drone is returning to launch point.",
            status=status,
        )
    except DroneControllerError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc


@app.post("/goto", response_model=CommandResponse, tags=["Flight Control"])
async def goto(payload: GotoRequest):
    try:
        target_alt, status = await asyncio.to_thread(
            controller.goto, payload.lat, payload.lon, payload.alt
        )
        return CommandResponse(
            ok=True,
            command="goto",
            message=(
                f"Guided Goto command sent to ({payload.lat:.6f}, {payload.lon:.6f}) "
                f"at {target_alt:.1f}m."
            ),
            target={"lat": payload.lat, "lon": payload.lon, "alt": target_alt},
            status=status,
        )
    except DroneControllerError as exc:
        raise HTTPException(status_code=400, detail=str(exc)) from exc
