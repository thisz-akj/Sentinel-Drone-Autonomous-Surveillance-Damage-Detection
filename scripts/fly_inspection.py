#!/usr/bin/env python3
"""Fly the mapped process-yard inspection route using PX4 SITL position feedback."""

import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import subprocess
import socket
import time

import numpy as np

from aisle_navigation import AisleNavigator
from inspection_link import SCAN, BODY_ABOVE_PAD_M, NED_TO_ENU, PREVIEW, RESULT, STATE
from inspection_link import read_messages, send_message, udp_listener
from land_on_apriltag import angle_diff, ready_flight, rotation, tag_observations


ROOT = Path(__file__).resolve().parents[1]
HEADING = math.pi / 2  # East in NED


def event(flight, name, panel_id=None, **fields):
    print(json.dumps({"event": name, "panel_id": panel_id,
                      "sim_ns": flight.position.time_boot_ms * 1_000_000, **fields}), flush=True)


class Vision:
    def __init__(self, listener, sender, start, pad):
        self.listener, self.sender = listener, sender
        self.start_ned = np.array([start.x, start.y, start.z])
        self.body_at_launch = np.array(pad) + [0, 0, BODY_ABOVE_PAD_M]

    def sample(self, flight, panel, phase, first_stamp):
        attitude = flight.attitudes[-1]
        p = flight.position
        if abs(attitude.time_boot_ms - p.time_boot_ms) <= 150:
            body_enu = self.body_at_launch + NED_TO_ENU @ (
                np.array([p.x, p.y, p.z]) - self.start_ned
            )
            body_to_enu = NED_TO_ENU @ rotation(attitude.roll, attitude.pitch, attitude.yaw)
            send_message(self.sender, STATE, {
                "sim_ns": min(attitude.time_boot_ms, p.time_boot_ms) * 1_000_000,
                "received_at": time.monotonic(), "panel_id": panel, "phase": phase,
                "body_enu_m": body_enu.tolist(), "body_to_enu": body_to_enu.tolist(),
            })
        now = time.monotonic()
        return [result for result in read_messages(self.listener)
                if result["panel_id"] == panel and result["phase"] == phase
                and result["sim_ns"] >= first_stamp and now - result["received_at"] < 0.5]


def consensus(samples):
    positives = [sample for sample in samples if sample["location_enu_m"] is not None]
    if len(samples) < 3 or len(positives) < 3 or len(positives) * 2 < len(samples):
        return None
    midpoint = np.median([sample["fraction"] for sample in positives])
    return min(positives, key=lambda sample: abs(sample["fraction"] - midpoint))


def visit(flight, destination, panel_id=None, vision=None, phase="survey", navigator=None, heading=HEADING):
    deadline = time.monotonic() + 90
    in_position_since = None
    capturing = False
    samples = []
    capture = "capture" if phase == "survey" else "confirmation"
    while time.monotonic() < deadline:
        if (flight.heartbeat.custom_mode >> 16) & 0xff != 6:
            raise RuntimeError("PX4 left Offboard during the inspection pass")
        p = flight.position
        error = destination - np.array([p.x, p.y, p.z])
        horizontal = float(np.linalg.norm(error[:2]))
        vx, vy = error[:2] * min(0.8, 0.65 / max(horizontal, 0.01))
        vz = float(np.clip(error[2] * 0.7, -0.28, 0.28))
        yaw_error = angle_diff(heading, flight.attitudes[-1].yaw)
        aligned = horizontal < 0.20 and abs(error[2]) < 0.18 and abs(yaw_error) < 0.10
        if navigator:
            (vx, vy), mode = navigator.steer(
                np.array([vx, vy]), flight.attitudes[-1].yaw, horizontal,
                measured_velocity=np.array([p.vx, p.vy]), position=[p.x, p.y],
                sim_time=p.time_boot_ms*.001, attitudes=flight.attitudes)
            if mode != navigator.mode:
                event(flight, "navigation", panel_id, mode=mode, north_m=p.x, east_m=p.y)
                navigator.mode = mode
            aligned = aligned and mode == "tracking"
        if aligned:
            now = time.monotonic()
            in_position_since = in_position_since or now
            if not capturing and now - in_position_since >= 0.55:
                if panel_id is None:
                    return
                first_stamp = flight.position.time_boot_ms * 1_000_000
                event(flight, capture + "_start", panel_id)
                capturing = True
            if capturing:
                if vision:
                    samples.extend(vision.sample(flight, panel_id, phase, first_stamp))
                if now - in_position_since >= (2.60 if vision else 2.05):
                    event(flight, capture + "_end", panel_id, observations=len(samples))
                    if vision and len(samples) < 3:
                        raise RuntimeError(f"Insufficient live vision frames at {panel_id}")
                    return consensus(samples)
        else:
            if capturing:
                event(flight, capture + "_interrupted", panel_id)
                samples.clear()
            in_position_since = None
            capturing = False
        flight.setpoint(float(vx), float(vy), vz, heading)
        flight.wait(0.08)
    raise RuntimeError(f"Timed out at {panel_id or 'return point'}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ml", action="store_true", help="Use the live rust model to confirm candidates")
    args = parser.parse_args()
    scene = json.loads((ROOT / "logs/warehouse_inspection.json").read_text())
    topics = subprocess.run(["gz", "topic", "-l"], check=True, capture_output=True,
                            text=True, timeout=5).stdout.splitlines()
    if f"/world/{scene['world']}/clock" not in topics:
        raise SystemExit("Start the warehouse inspection simulation first")
    if args.ml and PREVIEW not in topics:
        raise SystemExit("Launch the warehouse with INSPECTION_ML=1 first")

    with ExitStack() as stack:
        observations = stack.enter_context(tag_observations())
        flight = stack.enter_context(ready_flight(observations))
        start = flight.position
        vision = None
        if args.ml:
            listener = stack.enter_context(udp_listener(RESULT))
            sender = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            vision = Vision(listener, sender, start, scene["pad_enu_m"])
        navigator = AisleNavigator(stack.enter_context(udp_listener(SCAN))) if scene.get("traffic") else None
        home = np.array([start.x, start.y, start.z - 2.5])
        spawn_east, spawn_north = scene["spawn_enu_m"][:2]
        launch_body_z = scene["pad_enu_m"][2] + BODY_ABOVE_PAD_M

        def waypoint(east, north, height=None):
            down = 0 if height is None else launch_body_z + 2.5 - height
            return home + [north - spawn_north, east - spawn_east, down]

        try:
            event(flight, "takeoff")
            flight.takeoff()
            flight.enter_offboard()
            return_legs = []
            previous_stop = home
            for panel in scene["panels"]:
                if navigator:
                    navigator.start_leg()
                xy = panel.get("view_xy_m", [spawn_east, panel["center_enu_m"][1]])
                destination = waypoint(*xy)
                if "body_height_enu_m" in panel:
                    destination[2] = start.z - (panel["body_height_enu_m"] - launch_body_z)
                heading = HEADING - panel.get("yaw_rad", 0.0)
                heading = angle_diff(heading, 0)

                for via in panel.get("via_xy_m", []):
                    target = waypoint(*via)
                    if len(via) == 2 and scene.get("route_type") == "full_tank_orbits":
                        target[2] = destination[2]
                    visit(flight, target, navigator=navigator, heading=heading)
                candidate = visit(flight, destination, panel["id"], vision, navigator=navigator, heading=heading)
                if navigator and "return_via_xy_m" not in scene and not np.array_equal(previous_stop, destination):
                    # Reversing travel reverses the steering sign for the same aisle side.
                    return_legs.append((previous_stop, -(navigator.last_detour_side or 1)))
                previous_stop = destination
                if args.ml:
                    confirmation = None
                    if candidate:
                        event(flight, "rust_candidate", panel["id"], observation=candidate)
                        closer = destination.copy()
                        closer[:2] += 0.23 * np.array([math.cos(heading), math.sin(heading)])
                        confirmation = visit(flight, closer, panel["id"], vision, phase="confirm", navigator=navigator, heading=heading)
                        visit(flight, destination, navigator=navigator, heading=heading)
                    if candidate and "asset" in panel:
                        observation = confirmation or candidate
                        east, north, up = observation["location_enu_m"]
                        print(f"{panel['asset']} · {panel['zone']} · rust candidate "
                              f"at east {east:.2f}, north {north:.2f}, up {up:.2f} m "
                              f"({observation['method']})", flush=True)
                    event(flight, "inspection_result", panel["id"],
                          survey=candidate, confirmation=confirmation)
                for xy in panel.get("exit_xy_m", []):
                    visit(flight, waypoint(*xy, panel["body_height_enu_m"]), navigator=navigator,
                          heading=angle_diff(HEADING-panel["exit_yaw_rad"], 0))
                if panel.get("exit_xy_m"):
                    event(flight, "orbit_complete", panel["id"], asset=panel["asset"])
            if "return_via_xy_m" in scene:
                for xy in [*scene["return_via_xy_m"], scene["pad_enu_m"][:2]]:
                    if navigator:
                        navigator.start_leg()
                    visit(flight, waypoint(*xy), navigator=navigator)
            elif navigator:
                for stop, side in reversed(return_legs):
                    navigator.start_leg(side)
                    visit(flight, stop, navigator=navigator)
            else:
                visit(flight, home)
            event(flight, "return_complete")
            flight.approach()
            event(flight, "visual_handoff")
        finally:
            flight.land()
            event(flight, "landed_and_disarmed")


if __name__ == "__main__":
    main()
