"""Minimal MAVLink takeoff + land test (single-file settings)."""

from __future__ import annotations

import time
from typing import Optional

from pymavlink import mavutil


# Editable MAVLink settings.
CONNECTION = "udp:127.0.0.1:14550"
HEARTBEAT_TIMEOUT_S = 20.0
COMMAND_TIMEOUT_S = 30.0
MAX_ALTITUDE_M = 0.5

MODE = "GUIDED"
TARGET_ALTITUDE_M = 0.4
ARM_TIMEOUT_S = 8.0


class MavlinkClient:
    """Minimal MAVLink helper for takeoff/land tests."""

    def __init__(self, config: dict):
        self._cfg = config
        self.master: Optional[mavutil.mavfile] = None

    def connect(self) -> None:
        connection = self._cfg["connection"]
        heartbeat_timeout_s = float(self._cfg.get("heartbeat_timeout_s", 10.0))
        print(f"[mavlink] Connecting to {connection}")
        self.master = mavutil.mavlink_connection(connection)
        self.master.wait_heartbeat(timeout=heartbeat_timeout_s)
        print("[mavlink] Heartbeat received")

    def _require_master(self):
        if self.master is None:
            raise RuntimeError("MAVLink client is not connected")
        return self.master

    def set_mode(self, mode: str) -> None:
        master = self._require_master()
        mapping = master.mode_mapping()
        if mode not in mapping:
            raise ValueError(f"Mode {mode} is not available on this vehicle")

        mode_id = mapping[mode]
        master.mav.set_mode_send(
            master.target_system,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            mode_id,
        )
        time.sleep(0.5)

    def is_armed(self, timeout_s: float = 1.0) -> bool:
        master = self._require_master()
        msg = master.recv_match(type="HEARTBEAT", blocking=True, timeout=timeout_s)
        if msg is None:
            return False
        return bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def arm(self, timeout_s: float = 5.0) -> None:
        master = self._require_master()
        master.arducopter_arm()
        started = time.time()
        while time.time() - started < timeout_s:
            if self.is_armed(timeout_s=1.0):
                print("[mavlink] Vehicle armed")
                return
            time.sleep(0.2)
        raise TimeoutError("Timed out while arming")

    def get_relative_altitude_m(self, timeout_s: float = 1.0) -> Optional[float]:
        master = self._require_master()
        msg = master.recv_match(
            type="GLOBAL_POSITION_INT",
            blocking=True,
            timeout=timeout_s,
        )
        if msg is None:
            return None
        return float(msg.relative_alt) / 1000.0

    def takeoff(self, target_altitude_m: float) -> None:
        master = self._require_master()
        max_altitude_m = float(self._cfg.get("max_altitude_m", 3.0))
        timeout_s = float(self._cfg.get("command_timeout_s", 30.0))
        if target_altitude_m > max_altitude_m:
            raise ValueError("Requested altitude exceeds configured max altitude")

        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            target_altitude_m,
        )

        started = time.time()
        while time.time() - started < timeout_s:
            altitude = self.get_relative_altitude_m(timeout_s=1.0)
            if altitude is None:
                continue
            if abs(altitude - target_altitude_m) < 0.08:
                print(f"[mavlink] Reached target altitude {target_altitude_m:.2f}m")
                return
            time.sleep(0.15)

        raise TimeoutError("Timed out while reaching takeoff altitude")

    def land(self) -> None:
        master = self._require_master()
        timeout_s = float(self._cfg.get("command_timeout_s", 30.0))
        master.mav.command_long_send(
            master.target_system,
            master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_LAND,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
            0,
        )

        started = time.time()
        while time.time() - started < timeout_s:
            if not self.is_armed(timeout_s=10.0):
                print("[mavlink] Landing complete")
                return
            time.sleep(0.2)
        raise TimeoutError("Timed out while waiting for landing/disarm")


def main() -> None:
    mavlink_config = {
        "connection": CONNECTION,
        "heartbeat_timeout_s": HEARTBEAT_TIMEOUT_S,
        "command_timeout_s": COMMAND_TIMEOUT_S,
        "max_altitude_m": MAX_ALTITUDE_M,
    }

    mavlink = MavlinkClient(mavlink_config)
    mavlink.connect()
    print(f"[takeoff_land] Setting mode: {MODE}")
    mavlink.set_mode(MODE)

    print("[takeoff_land] Arming...")
    mavlink.arm(timeout_s=ARM_TIMEOUT_S)

    print(f"[takeoff_land] Takeoff to {TARGET_ALTITUDE_M:.2f}m...")
    mavlink.takeoff(TARGET_ALTITUDE_M)

    print("[takeoff_land] Landing...")
    mavlink.land()

    print("[takeoff_land] Done")


if __name__ == "__main__":
    main()
