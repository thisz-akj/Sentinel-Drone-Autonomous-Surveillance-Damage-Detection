#!/usr/bin/env python3
"""Run a short PX4 SITL takeoff, hover and land flight over the dock."""

import subprocess
import time
from pathlib import Path

from pymavlink import mavutil


BIN = Path(__file__).resolve().parents[1] / "external/PX4-Autopilot/build/px4_sitl_default/bin"


def px4(module, *args, check=True):
    result = subprocess.run(
        [BIN / f"px4-{module}", *args],
        capture_output=True, text=True, check=check, timeout=4,
    )
    print(result.stdout, end="", flush=True)
    return result.stdout


def keep_ground_link(link, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        link.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0
        )
        time.sleep(0.4)
        link.recv_match()


def main():
    with Path("/proc/net/unix").open() as sockets:
        if "/tmp/px4-sock-0" not in sockets.read():
            raise SystemExit("Start the local PX4 SITL dock simulation first")
    status = px4("listener", "vehicle_status")
    landed = px4("listener", "vehicle_land_detected")
    if "arming_state: 1" not in status or "landed: True" not in landed:
        raise SystemExit("Expected the simulator to be disarmed and on the ground")

    link = mavutil.mavlink_connection(
        "udpin:127.0.0.1:14550", source_system=255, source_component=190
    )
    try:
        if not link.wait_heartbeat(timeout=8):
            raise SystemExit("No PX4 MAVLink heartbeat")
        keep_ground_link(link, 3)
        if "Preflight check: OK" not in px4("commander", "check"):
            raise SystemExit("PX4 preflight check failed")
        try:
            px4("commander", "takeoff")
            airborne = False
            for _ in range(5):
                keep_ground_link(link, 4)
                px4("listener", "vehicle_local_position")
                landed = px4("listener", "vehicle_land_detected")
                airborne |= "landed: False" in landed
        finally:
            px4("commander", "land")
            for _ in range(10):
                keep_ground_link(link, 2)
                landed = px4("listener", "vehicle_land_detected")
                status = px4("listener", "vehicle_status")
                if "landed: True" in landed and "arming_state: 1" in status:
                    break
            else:
                raise SystemExit("Touchdown and disarming were not confirmed")
        if not airborne:
            raise SystemExit("No airborne state observed")
    finally:
        link.close()


if __name__ == "__main__":
    main()
