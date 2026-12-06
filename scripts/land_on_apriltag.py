#!/usr/bin/env python3
"""Run a simulator-only AprilTag alignment and landing with PX4 Offboard."""

from collections import deque
from contextlib import contextmanager
import json
import math
import socket
import time

import numpy as np
from pymavlink import mavutil

from fly_dock import px4
from make_large_x500 import SCALE


MAV = mavutil.mavlink
POSE_ENDPOINT = ("127.0.0.1", 14660)
OPTICAL_TO_LINK = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
LINK_TO_BODY = np.diag([1, -1, -1])
CAMERA_ORIGIN_BODY = np.array([0.0, 0.0, (0.24 - 0.10) * SCALE])
SETPOINT_MASK = (MAV.POSITION_TARGET_TYPEMASK_X_IGNORE |
                 MAV.POSITION_TARGET_TYPEMASK_Y_IGNORE |
                 MAV.POSITION_TARGET_TYPEMASK_Z_IGNORE |
                 MAV.POSITION_TARGET_TYPEMASK_AX_IGNORE |
                 MAV.POSITION_TARGET_TYPEMASK_AY_IGNORE |
                 MAV.POSITION_TARGET_TYPEMASK_AZ_IGNORE |
                 MAV.POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE)
MAX_POSE_AGE = 0.35
MAX_ATTITUDE_SKEW = 150   # milliseconds in the Gazebo/PX4 lockstep clock
LAND_HANDOFF_HEIGHT = 1.75


def rotation(roll, pitch, yaw):
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    return np.array([[cp * cy, sr * sp * cy - cr * sy, cr * sp * cy + sr * sy],
                     [cp * sy, sr * sp * sy + cr * cy, cr * sp * sy - sr * cy],
                     [-sp, sr * cp, cr * cp]])


CAMERA_TO_BODY = LINK_TO_BODY @ rotation(0, 1.5707, 0) @ OPTICAL_TO_LINK


def angle_diff(target, current):
    return math.atan2(math.sin(target - current), math.cos(target - current))


class Flight:
    def __init__(self, gcs, onboard, observations, vehicle):
        self.gcs = gcs
        self.onboard = onboard
        self.observations = observations
        self.vehicle = vehicle
        self.attitudes = deque(maxlen=120)
        self.position = None
        self.heartbeat = None
        self.pose = None
        self.next_heartbeat = 0

    def poll(self):
        now = time.monotonic()
        if now >= self.next_heartbeat:
            self.gcs.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.next_heartbeat = now + 0.4
        self.gcs.recv_match()
        for _ in range(200):
            message = self.onboard.recv_match()
            if message is None:
                break
            if (message.get_srcSystem(), message.get_srcComponent()) != self.vehicle:
                continue
            kind = message.get_type()
            if kind == "ATTITUDE":
                self.attitudes.append(message)
            elif kind == "LOCAL_POSITION_NED":
                self.position = message
            elif kind == "HEARTBEAT":
                self.heartbeat = message
        while self.observations is not None:
            try:
                payload = self.observations.recv(2048)
            except BlockingIOError:
                break
            self.pose = json.loads(payload)

    def wait(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            self.poll()
            time.sleep(0.05)

    def setpoint(self, vx, vy, vz, yaw):
        self.onboard.mav.set_position_target_local_ned_send(
            self.attitudes[-1].time_boot_ms, *self.vehicle,
            MAV.MAV_FRAME_LOCAL_NED, SETPOINT_MASK,
            0, 0, 0, vx, vy, vz, 0, 0, 0, yaw, 0,
        )

    def target(self, now):
        if self.pose is None or now - self.pose["received_at"] > MAX_POSE_AGE:
            return None
        image_ms = self.pose["sim_ns"] / 1e6
        if abs(self.attitudes[-1].time_boot_ms - image_ms) > 1000 * MAX_POSE_AGE:
            return None
        attitude = min(self.attitudes, key=lambda item: abs(item.time_boot_ms - image_ms))
        if abs(attitude.time_boot_ms - image_ms) > MAX_ATTITUDE_SKEW:
            return None
        body_to_local = rotation(attitude.roll, attitude.pitch, attitude.yaw)
        displacement = body_to_local @ (
            CAMERA_ORIGIN_BODY + CAMERA_TO_BODY @ self.pose["translation"]
        )
        heading = body_to_local @ CAMERA_TO_BODY @ self.pose["tag_x_axis"]
        if np.linalg.norm(heading[:2]) < 0.5 or not 0.3 < displacement[2] < 5:
            return None
        return displacement, math.atan2(heading[1], heading[0])

    def takeoff(self):
        initial_z = self.position.z
        px4("commander", "takeoff")
        deadline = time.monotonic() + 25
        stable_since = None
        while time.monotonic() < deadline:
            self.wait(0.1)
            if initial_z - self.position.z > 1.8 and abs(self.position.vz) < 0.25:
                stable_since = stable_since or time.monotonic()
                if time.monotonic() - stable_since >= 1:
                    return
            else:
                stable_since = None
        raise RuntimeError("Takeoff hover was not confirmed")

    def enter_offboard(self):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            self.setpoint(0, 0, 0, self.attitudes[-1].yaw)
            self.wait(0.1)
        px4("commander", "mode", "offboard")
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            self.setpoint(0, 0, 0, self.attitudes[-1].yaw)
            self.wait(0.1)
            if self.heartbeat is not None and (self.heartbeat.custom_mode >> 16) & 0xff == 6:
                return
        raise RuntimeError("PX4 did not report Offboard mode")

    def approach(self):
        if self.heartbeat is None or (self.heartbeat.custom_mode >> 16) & 0xff != 6:
            self.enter_offboard()
        deadline = time.monotonic() + 55
        last_state = None
        stable_since = None
        last_valid = time.monotonic()
        next_report = 0
        while time.monotonic() < deadline:
            now = time.monotonic()
            if (self.heartbeat.custom_mode >> 16) & 0xff != 6:
                raise RuntimeError("PX4 left Offboard mode before landing handoff")
            yaw = self.attitudes[-1].yaw
            vx = vy = vz = 0.0
            sample = self.target(now)
            details = {}
            if sample is None:
                state = "hold_for_tag"
                stable_since = None
                if now - last_valid > 7:
                    raise RuntimeError("AprilTag pose unavailable for seven seconds")
            else:
                last_valid = now
                displacement, target_yaw = sample
                horizontal_error = float(np.linalg.norm(displacement[:2]))
                heading_error = angle_diff(target_yaw, yaw)
                vx, vy = displacement[:2] * min(0.7, 0.45 / max(horizontal_error, 0.01))
                yaw += float(np.clip(heading_error, -0.20, 0.20))
                details = {"error_m": round(horizontal_error, 3),
                           "height_m": round(float(displacement[2]), 3),
                           "heading_deg": round(math.degrees(heading_error), 1)}
                state = "align"
                if horizontal_error < 0.11 and abs(heading_error) < math.radians(12):
                    stable_since = stable_since or now
                    if now - stable_since >= 0.8:
                        if displacement[2] <= LAND_HANDOFF_HEIGHT:
                            print(json.dumps({"state": "landing_handoff", **details}), flush=True)
                            return
                        vz = 0.23
                        state = "descend"
                else:
                    stable_since = None
            if state != last_state or now >= next_report:
                print(json.dumps({"state": state, "down_mps": vz, **details}), flush=True)
                last_state = state
                next_report = now + 1
            self.setpoint(float(vx), float(vy), vz, yaw)
            self.wait(0.08)
        raise RuntimeError("Visual approach timed out")

    def land(self):
        px4("commander", "land")
        for _ in range(14):
            self.wait(2)
            status = px4("listener", "vehicle_status")
            landed = px4("listener", "vehicle_land_detected")
            if "landed: True" in landed and "arming_state: 1" in status:
                return
        raise RuntimeError("Touchdown and disarming were not confirmed")


@contextmanager
def ready_flight(observations=None):
    status = px4("listener", "vehicle_status")
    landed = px4("listener", "vehicle_land_detected")
    if "arming_state: 1" not in status or "landed: True" not in landed:
        raise SystemExit("Start with the SITL drone landed and disarmed")
    gcs = mavutil.mavlink_connection("udpin:127.0.0.1:14550", source_system=255,
                                     source_component=190)
    onboard = mavutil.mavlink_connection("udpin:127.0.0.1:14540", source_system=245,
                                         source_component=191)
    try:
        if not gcs.wait_heartbeat(timeout=8):
            raise SystemExit("PX4 SITL ground link did not report a heartbeat")
        onboard_heartbeat = onboard.wait_heartbeat(timeout=8)
        if onboard_heartbeat is None or onboard_heartbeat.autopilot != MAV.MAV_AUTOPILOT_PX4:
            raise SystemExit("Onboard MAVLink channel did not report a PX4 heartbeat")
        vehicle = (onboard_heartbeat.get_srcSystem(), onboard_heartbeat.get_srcComponent())
        flight = Flight(gcs, onboard, observations, vehicle)
        flight.wait(3)
        if flight.position is None or not flight.attitudes:
            raise SystemExit("No PX4 local position or attitude telemetry")
        for _ in range(10):
            if "Preflight check: OK" in px4("commander", "check", check=False):
                break
            flight.wait(1)
        else:
            raise SystemExit("PX4 preflight check failed")
        yield flight
    finally:
        onboard.close()
        gcs.close()


@contextmanager
def tag_observations():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as observations:
        observations.bind(POSE_ENDPOINT)
        observations.setblocking(False)
        yield observations


def main():
    with tag_observations() as observations, ready_flight(observations) as flight:
        try:
            flight.takeoff()
            flight.approach()
        except (RuntimeError, KeyboardInterrupt) as error:
            print(f"Aborting visual approach and requesting PX4 landing: {error}", flush=True)
            raise
        finally:
            flight.land()


if __name__ == "__main__":
    main()
