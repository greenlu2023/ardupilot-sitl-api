from typing import Optional
from pydantic import BaseModel, Field


class TakeoffRequest(BaseModel):
    altitude: float = Field(
        default=10.0,
        ge=2.0,
        le=100.0,
        description="Target takeoff altitude in meters (relative to home).",
        examples=[10.0],
    )


class GotoRequest(BaseModel):
    lat: float = Field(
        default=25.034414,
        ge=-90.0,
        le=90.0,
        description="Target latitude in decimal degrees (WGS84).",
        examples=[25.034414],
    )
    lon: float = Field(
        default=121.564968,
        ge=-180.0,
        le=180.0,
        description="Target longitude in decimal degrees (WGS84).",
        examples=[121.564968],
    )
    alt: Optional[float] = Field(
        default=15.0,
        ge=2.0,
        le=150.0,
        description="Target altitude in meters relative to home. Defaults to current altitude if omitted.",
        examples=[15.0],
    )


class DroneStatus(BaseModel):
    connected: bool
    armed: bool
    mode: str
    lat: float
    lon: float
    alt_amsl: float
    relative_alt: float
    heading: float
    groundspeed: float
    home_lat: Optional[float] = None
    home_lon: Optional[float] = None
    battery_remaining: Optional[int] = None
    battery_voltage: Optional[float] = None
    last_statustext: Optional[str] = None


class CommandResponse(BaseModel):
    ok: bool
    command: str
    message: str
    target: Optional[dict] = None
    status: DroneStatus
