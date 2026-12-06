"""Publish a body-frame lidar image with the inspection drone's safety buffer."""
import math
import time
import os

import cv2
import numpy as np
from gz.msgs10.image_pb2 import Image, RGB_INT8
from gz.msgs10.laserscan_pb2 import LaserScan
from gz.transport13 import Node

from aisle_navigation import AisleNavigator
from lidar_scan import horizontal_ranges

OUTPUT = "/warehouse_inspection/lidar/overlay"


def render(scan, stale):
    canvas = np.full((480, 480, 3), (18, 26, 32), dtype=np.uint8)
    center, scale = (240, 255), 28
    for meters in (2, 4, 6, 8):
        cv2.circle(canvas, center, meters*scale, (51, 65, 73), 1)
        cv2.putText(canvas, f"{meters} m", (245, 255-meters*scale),
                    cv2.FONT_HERSHEY_SIMPLEX, .35, (150, 166, 178), 1)
    nearest = math.inf
    if scan is not None:
        for i, distance in enumerate(horizontal_ranges(scan)):
            if not math.isfinite(distance) or distance <= 0:
                continue
            nearest = min(nearest, distance)
            angle = scan.angle_min + i*scan.angle_step
            # Gazebo lidar uses body FLU. Forward is up and left is left.
            point = (round(center[0]-scale*distance*math.sin(angle)),
                     round(center[1]-scale*distance*math.cos(angle)))
            color = (255, 86, 78) if distance < AisleNavigator.radius else (92, 223, 198)
            cv2.circle(canvas, point, 2, color, -1)
    cv2.circle(canvas, center, round(AisleNavigator.radius*scale), (255, 184, 65), 2)
    cv2.circle(canvas, center, round(AisleNavigator.rotor_radius*scale), (140, 158, 172), 1)
    cv2.arrowedLine(canvas, center, (240, 220), (225, 235, 240), 2)
    lines = ["LIDAR  |  body frame  |  forward up",
             f"Buffer radius {AisleNavigator.radius:.2f} m",
             "SCAN STALE - HOLD" if stale else f"Nearest return {nearest:.2f} m"]
    for i, line in enumerate(lines):
        cv2.putText(canvas, line, (12, 22+i*23), cv2.FONT_HERSHEY_SIMPLEX,
                    .48, (235, 240, 245), 1, cv2.LINE_AA)
    return canvas


def main():
    node = Node()
    publisher = node.advertise(OUTPUT, Image)
    latest, received = None, 0

    def on_scan(scan):
        nonlocal latest, received
        latest, received = scan, time.monotonic()

    node.subscribe(LaserScan, "/warehouse_inspection/lidar", on_scan)
    while True:
        scan = latest
        pixels = render(scan, time.monotonic()-received > .65)
        message = Image(width=480, height=480, step=480*3, pixel_format_type=RGB_INT8,
                        data=pixels.tobytes())
        if scan is not None:
            message.header.CopyFrom(scan.header)
        publisher.publish(message)
        time.sleep(1/30 if os.environ.get("INSPECTION_RECORDING") == "1" else .1)


if __name__ == "__main__":
    main()
