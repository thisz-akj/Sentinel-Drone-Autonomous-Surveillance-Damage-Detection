"""Publish the planned inspection route and live Gazebo vehicle track."""
import argparse
from collections import deque
import json
import math
from pathlib import Path
import time
import os

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image, RGB_INT8
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

OUTPUT = "/warehouse_inspection/route/map"
ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recording", type=Path, help="Seed the track from an ongoing recording")
    args = parser.parse_args()
    scene = json.loads((ROOT / "logs/warehouse_inspection.json").read_text())
    track = deque(maxlen=20000)
    current = None
    received = 0
    stamp = None
    route = [scene["spawn_enu_m"][:2]]
    for panel in scene["panels"]:
        route.extend(panel.get("via_xy_m", []))
        route.append(panel["view_xy_m"])
        route.extend(panel.get("exit_xy_m", []))
    route.extend(scene.get("return_via_xy_m", []))
    route.append(scene["pad_enu_m"][:2])
    centers = [p["cylinder"]["axis_xy_m"] for p in scene["panels"] if "cylinder" in p]
    bounds = np.array([xy[:2] for xy in [*route, *centers]])
    low, high = bounds.min(axis=0)-4, bounds.max(axis=0)+4
    scale = min(560/(high-low))

    def pixel(xy):
        return (round(40+(xy[0]-low[0])*scale), round(600-(xy[1]-low[1])*scale))

    def remember(x, y):
        if not track or math.hypot(x-track[-1][0], y-track[-1][1]) > .08:
            track.append((x, y))

    if args.recording:
        with (args.recording / "pose.jsonl").open() as stream:
            for line in stream:
                try:
                    sample = json.loads(line)
                except json.JSONDecodeError:
                    continue
                for pose in sample["poses"]:
                    if pose["name"] == scene["model"]:
                        p = pose.get("position", {})
                        remember(p.get("x", 0), p.get("y", 0))
    node = Node()
    publisher = node.advertise(OUTPUT, Image)

    def on_pose(message):
        nonlocal current, received, stamp
        for pose in message.pose:
            if pose.name == scene["model"]:
                current, received = pose, time.monotonic()
                stamp = message.header.stamp
                remember(pose.position.x, pose.position.y)

    node.subscribe(Pose_V, f"/world/{scene['world']}/pose/info", on_pose)
    while True:
        image = np.full((640, 640, 3), (18, 26, 32), dtype=np.uint8)
        cv2.polylines(image, [np.array([pixel(xy) for xy in route])], False, (105, 118, 134), 1)
        assets = set()
        for panel in scene["panels"]:
            xy = panel["view_xy_m"]
            cv2.circle(image, pixel(xy), 3, (210, 210, 220), -1)
            cylinder = panel.get("cylinder")
            if cylinder and panel["asset"] not in assets:
                assets.add(panel["asset"])
                center = pixel(cylinder["axis_xy_m"])
                cv2.circle(image, center, round(cylinder["radius_m"]*scale), (69, 94, 109), -1)
                cv2.putText(image, panel["asset"], (center[0]-22, center[1]),
                            cv2.FONT_HERSHEY_SIMPLEX, .32, (230, 235, 240), 1)
        points = list(track)
        if len(points)>1:
            cv2.polylines(image, [np.array([pixel(xy) for xy in points])], False, (83, 230, 195), 2)
        cv2.drawMarker(image, pixel(scene["pad_enu_m"]), (255, 203, 82), cv2.MARKER_SQUARE, 12, 2)
        pose = current
        status = "Waiting for vehicle pose"
        if pose is not None:
            p, q = pose.position, pose.orientation
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            center = pixel((p.x, p.y))
            cv2.circle(image, center, 6, (255, 193, 71), -1)
            cv2.arrowedLine(image, center, pixel((p.x+1.5*math.cos(yaw), p.y+1.5*math.sin(yaw))), (255, 193, 71), 2)
            status = f"E {p.x:.1f} m   N {p.y:.1f} m   height {p.z:.1f} m"
        if time.monotonic()-received > .65:
            status = "POSE STALE | "+status
        for i, line in enumerate(("LIVE ROUTE | North up | Gazebo ground truth", status,
                                  "Gray planned | Green flown | Yellow vehicle / dock")):
            cv2.putText(image, line, (12, 20+i*21), cv2.FONT_HERSHEY_SIMPLEX, .45, (232, 239, 243), 1, cv2.LINE_AA)
        output = Image(width=640, height=640, step=640*3,
                       pixel_format_type=RGB_INT8, data=image.tobytes())
        if stamp is not None:
            output.header.stamp.CopyFrom(stamp)
        publisher.publish(output)
        time.sleep(1/30 if os.environ.get("INSPECTION_RECORDING") == "1" else .1)


if __name__ == "__main__":
    main()
