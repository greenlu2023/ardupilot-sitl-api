import logging
import os
import threading
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple

from pymavlink import mavutil

from app.models import DroneStatus

# pymavlink populates mavutil.mavlink dynamically inside set_dialect() at import time,
# leaving its static type as None; alias as Any for static type checkers.
mavlink: Any = mavutil.mavlink

logger = logging.getLogger("drone_controller")

# ArduCopter custom_mode ID <-> name mapping
COPTER_MODES: Dict[str, int] = {
    "STABILIZE": 0,
    "ACRO": 1,
    "ALT_HOLD": 2,
    "AUTO": 3,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "CIRCLE": 7,
    "LAND": 9,
    "DRIFT": 11,
    "SPORT": 13,
    "POSHOLD": 16,
    "BRAKE": 17,
    "SMART_RTL": 21,
}
COPTER_MODE_NAMES: Dict[int, str] = {v: k for k, v in COPTER_MODES.items()}

# Ignore velocity, acceleration, yaw, and yaw_rate; use position (x, y, z) only
POSITION_ONLY_TYPE_MASK = 0b0000111111111000


class DroneControllerError(RuntimeError):
    """Raised when a drone command cannot be executed or is rejected."""


@dataclass
class _TelemetryState:
    connected: bool = False
    armed: bool = False
    mode: str = "UNKNOWN"
    lat: float = 0.0
    lon: float = 0.0
    alt_amsl: float = 0.0
    relative_alt: float = 0.0
    heading: float = 0.0
    groundspeed: float = 0.0
    home_lat: Optional[float] = None
    home_lon: Optional[float] = None
    battery_remaining: Optional[int] = None
    battery_voltage: Optional[float] = None
    last_statustext: Optional[str] = None
    last_heartbeat_ts: float = 0.0
    has_position: bool = False


class DroneController:
    """Thread-safe pymavlink controller communicating through mavlink-router."""

    def __init__(
        self,
        connection_str: Optional[str] = None,
        source_system: int = 254,
        source_component: int = 190,
    ) -> None:
        self._connection_str = connection_str or os.getenv(
            "MAVLINK_CONNECTION", "udpin:127.0.0.1:14540"
        )
        self._source_system = source_system
        self._source_component = source_component

        self._mav: Any = None
        self._send_lock = threading.Lock()
        self._cmd_lock = threading.Lock()
        self._state_lock = threading.Lock()
        self._state = _TelemetryState()

        self._target_system: int = 1
        self._target_component: int = 1
        self._stream_requested: bool = False

        # Latest COMMAND_ACK per command ID: cmd_id -> (timestamp, result)
        self._ack_lock = threading.Lock()
        self._acks: Dict[int, Tuple[float, int]] = {}

        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        logger.info(
            "Connecting to MAVLink at %s (sysid=%d, compid=%d)",
            self._connection_str,
            self._source_system,
            self._source_component,
        )
        self._mav = mavutil.mavlink_connection(
            self._connection_str,
            source_system=self._source_system,
            source_component=self._source_component,
        )
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._telemetry_loop, name="mavlink-reader", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        if self._mav is not None:
            try:
                self._mav.close()
            except Exception:
                pass
            self._mav: Any = None

    def _request_data_streams(self) -> None:
        if self._mav is None:
            return
        with self._send_lock:
            self._mav.mav.request_data_stream_send(
                self._target_system,
                self._target_component,
                mavlink.MAV_DATA_STREAM_ALL,
                4,  # 4 Hz
                1,  # start
            )

    def _telemetry_loop(self) -> None:
        while not self._stop_event.is_set():
            if self._mav is None:
                time.sleep(0.1)
                continue
            try:
                msg = self._mav.recv_match(blocking=True, timeout=0.5)
            except Exception as exc:
                logger.warning("MAVLink recv error: %s", exc)
                time.sleep(0.2)
                continue

            now = time.time()
            if msg is None:
                with self._state_lock:
                    if self._state.connected and (now - self._state.last_heartbeat_ts > 5.0):
                        self._state.connected = False
                continue

            msg_type = msg.get_type()
            if msg_type == "BAD_DATA":
                continue

            src_sys = msg.get_srcSystem()
            src_comp = msg.get_srcComponent()

            if msg_type == "HEARTBEAT":
                # Ignore GCS heartbeats (e.g., QGroundControl sysid 255) and our own heartbeats
                if (
                    msg.type == mavlink.MAV_TYPE_GCS
                    or msg.autopilot == mavlink.MAV_AUTOPILOT_INVALID
                    or src_sys == self._source_system
                ):
                    continue

                self._target_system = src_sys
                self._target_component = src_comp
                armed = bool(msg.base_mode & mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                mode_name = COPTER_MODE_NAMES.get(msg.custom_mode, f"MODE_{msg.custom_mode}")

                with self._state_lock:
                    was_connected = self._state.connected
                    self._state.connected = True
                    self._state.armed = armed
                    self._state.mode = mode_name
                    self._state.last_heartbeat_ts = now

                if not was_connected or not self._stream_requested:
                    self._stream_requested = True
                    self._request_data_streams()
                    logger.info(
                        "Connected to ArduPilot (sysid=%d, compid=%d, mode=%s)",
                        src_sys,
                        src_comp,
                        mode_name,
                    )
                continue

            # Only process telemetry and ACKs originating from the target autopilot
            if src_sys != self._target_system:
                continue

            if msg_type == "GLOBAL_POSITION_INT":
                lat = msg.lat / 1e7
                lon = msg.lon / 1e7
                alt_amsl = msg.alt / 1000.0
                rel_alt = msg.relative_alt / 1000.0
                hdg = msg.hdg / 100.0 if msg.hdg != 65535 else 0.0
                with self._state_lock:
                    self._state.lat = lat
                    self._state.lon = lon
                    self._state.alt_amsl = alt_amsl
                    self._state.relative_alt = rel_alt
                    self._state.heading = hdg
                    if abs(lat) > 0.001 or abs(lon) > 0.001:
                        self._state.has_position = True
                        if self._state.home_lat is None:
                            self._state.home_lat = lat
                            self._state.home_lon = lon

            elif msg_type == "HOME_POSITION":
                with self._state_lock:
                    self._state.home_lat = msg.latitude / 1e7
                    self._state.home_lon = msg.longitude / 1e7

            elif msg_type == "VFR_HUD":
                with self._state_lock:
                    self._state.groundspeed = float(msg.groundspeed)

            elif msg_type == "SYS_STATUS":
                with self._state_lock:
                    if msg.battery_remaining >= 0:
                        self._state.battery_remaining = int(msg.battery_remaining)
                    if msg.voltage_battery != 65535 and msg.voltage_battery > 0:
                        self._state.battery_voltage = round(msg.voltage_battery / 1000.0, 2)

            elif msg_type == "STATUSTEXT":
                text = msg.text.rstrip("\x00").strip()
                if text:
                    logger.info("[SITL] %s", text)
                    with self._state_lock:
                        self._state.last_statustext = text

            elif msg_type == "COMMAND_ACK":
                with self._ack_lock:
                    self._acks[int(msg.command)] = (now, int(msg.result))

    def get_status(self) -> DroneStatus:
        with self._state_lock:
            return DroneStatus(
                connected=self._state.connected,
                armed=self._state.armed,
                mode=self._state.mode,
                lat=round(self._state.lat, 7),
                lon=round(self._state.lon, 7),
                alt_amsl=round(self._state.alt_amsl, 2),
                relative_alt=round(self._state.relative_alt, 2),
                heading=round(self._state.heading, 1),
                groundspeed=round(self._state.groundspeed, 2),
                home_lat=round(self._state.home_lat, 7)
                if self._state.home_lat is not None
                else None,
                home_lon=round(self._state.home_lon, 7)
                if self._state.home_lon is not None
                else None,
                battery_remaining=self._state.battery_remaining,
                battery_voltage=self._state.battery_voltage,
                last_statustext=self._state.last_statustext,
            )

    def _require_connected(self, timeout: float = 10.0) -> None:
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._state_lock:
                if self._state.connected:
                    return
            time.sleep(0.2)
        raise DroneControllerError("ArduPilot SITL is not connected via MAVLink-router.")

    def _wait_for_position(self, timeout: float = 20.0) -> None:
        deadline = time.time() + timeout
        while time.time() < deadline:
            with self._state_lock:
                if self._state.has_position:
                    return
            time.sleep(0.25)
        raise DroneControllerError("Timed out waiting for valid GPS/EKF position from SITL.")

    def _send_command_long_and_wait_ack(
        self,
        command: int,
        p1: float = 0,
        p2: float = 0,
        p3: float = 0,
        p4: float = 0,
        p5: float = 0,
        p6: float = 0,
        p7: float = 0,
        timeout: float = 3.0,
    ) -> Optional[int]:
        sent_at = time.time()
        with self._send_lock:
            self._mav.mav.command_long_send(
                self._target_system,
                self._target_component,
                command,
                0,
                p1,
                p2,
                p3,
                p4,
                p5,
                p6,
                p7,
            )

        deadline = sent_at + timeout
        while time.time() < deadline:
            with self._ack_lock:
                ack = self._acks.get(command)
                if ack is not None and ack[0] >= sent_at:
                    return ack[1]
            time.sleep(0.05)
        return None

    def _set_mode(self, mode_name: str, timeout: float = 6.0) -> None:
        mode_id = COPTER_MODES[mode_name]
        deadline = time.time() + timeout
        last_send = 0.0
        while time.time() < deadline:
            with self._state_lock:
                if self._state.mode == mode_name:
                    return
            if time.time() - last_send >= 1.0:
                with self._send_lock:
                    self._mav.mav.set_mode_send(
                        self._target_system,
                        mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                        mode_id,
                    )
                last_send = time.time()
            time.sleep(0.1)
        raise DroneControllerError(
            f"Timed out switching flight mode to {mode_name} (current: {self.get_status().mode})."
        )

    def _disarm_if_landed_armed(self) -> None:
        """If the drone just landed and is still armed on the ground, wait or disarm cleanly."""
        status = self.get_status()
        if not status.armed or status.relative_alt >= 1.0:
            return

        logger.info("Drone is armed on ground (alt=%.2fm); waiting for disarm...", status.relative_alt)
        # First give DISARM_DELAY a short chance to disarm automatically, then send disarm
        self._send_command_long_and_wait_ack(
            mavlink.MAV_CMD_COMPONENT_ARM_DISARM, p1=0, timeout=2.0
        )
        deadline = time.time() + 6.0
        while time.time() < deadline:
            if not self.get_status().armed:
                return
            time.sleep(0.2)

    def _arm(self, timeout: float = 25.0) -> None:
        deadline = time.time() + timeout
        last_result: Optional[int] = None
        while time.time() < deadline:
            if self.get_status().armed:
                return
            last_result = self._send_command_long_and_wait_ack(
                mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                p1=1,
                timeout=2.0,
            )
            # Wait briefly for HEARTBEAT armed bit to reflect the command
            check_until = time.time() + 1.5
            while time.time() < check_until:
                if self.get_status().armed:
                    return
                time.sleep(0.1)
            logger.info("Arm attempt returned ack=%s; retrying while EKF/pre-arm settles...", last_result)

        last_msg = self.get_status().last_statustext or "unknown"
        raise DroneControllerError(
            f"Failed to arm drone within {timeout:.0f}s (ack={last_result}, last_statustext={last_msg!r})."
        )

    def takeoff(self, altitude: float = 10.0) -> DroneStatus:
        with self._cmd_lock:
            self._require_connected()
            self._wait_for_position()

            status = self.get_status()
            if status.armed and status.relative_alt >= 1.5:
                raise DroneControllerError(
                    f"Drone is already airborne at {status.relative_alt:.1f}m. "
                    "Use /goto to change position/altitude or /land first."
                )

            # Handle consecutive takeoff right after /land
            self._disarm_if_landed_armed()

            self._set_mode("GUIDED")
            self._arm()

            ack = self._send_command_long_and_wait_ack(
                mavlink.MAV_CMD_NAV_TAKEOFF,
                p7=float(altitude),
                timeout=4.0,
            )
            if ack is not None and ack != mavlink.MAV_RESULT_ACCEPTED:
                raise DroneControllerError(
                    f"MAV_CMD_NAV_TAKEOFF rejected (MAV_RESULT={ack}, "
                    f"last_statustext={self.get_status().last_statustext!r})."
                )

            return self.get_status()

    def land(self) -> DroneStatus:
        with self._cmd_lock:
            self._require_connected()
            self._set_mode("LAND")
            return self.get_status()

    def rtl(self) -> DroneStatus:
        with self._cmd_lock:
            self._require_connected()
            self._set_mode("RTL")
            return self.get_status()

    def goto(self, lat: float, lon: float, alt: Optional[float] = None) -> Tuple[float, DroneStatus]:
        with self._cmd_lock:
            self._require_connected()
            self._wait_for_position()

            status = self.get_status()
            if not status.armed or status.relative_alt < 1.0:
                raise DroneControllerError(
                    "Drone must be armed and airborne before calling /goto. Call /takeoff first."
                )

            self._set_mode("GUIDED")

            target_alt = float(alt) if alt is not None else max(round(status.relative_alt, 1), 5.0)
            with self._send_lock:
                self._mav.mav.set_position_target_global_int_send(
                    0,
                    self._target_system,
                    self._target_component,
                    mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                    POSITION_ONLY_TYPE_MASK,
                    int(round(lat * 1e7)),
                    int(round(lon * 1e7)),
                    target_alt,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                    0,
                )

            return target_alt, self.get_status()
