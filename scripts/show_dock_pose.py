#!/usr/bin/env python3
"""Publish the downward image with the live AprilTag pose drawn on it."""

import argparse
import json
import socket
import time
import os

import cv2
import numpy as np
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image, RGB_INT8
from gz.transport13 import Node

from evaluate_dock_pose import estimate, tag_detector
from record_dock import CAMERA, rgb_image, timestamp_ns


OUTPUT = "/inspection_dock/camera/pose_overlay"
POSE_ENDPOINT = ("127.0.0.1", 14660)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", default=CAMERA, help="Gazebo camera topic prefix")
    camera = parser.parse_args().camera
    node = Node()
    publisher = node.advertise(OUTPUT, Image)
    pose_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    detect = tag_detector("apriltag")
    calibration = None
    last_stamp = None

    def read_calibration(message):
        nonlocal calibration
        calibration = (np.asarray(message.intrinsics.k).reshape(3, 3),
                       np.asarray(message.distortion.k))

    def draw_frame(message):
        nonlocal last_stamp
        stamp = timestamp_ns(message.header)
        if last_stamp is not None and 0 <= stamp - last_stamp < (30_000_000 if os.environ.get("INSPECTION_RECORDING") == "1" else 100_000_000):
            return
        last_stamp = stamp
        rgb = rgb_image(message)
        preview = cv2.resize(rgb, (640, 480), interpolation=cv2.INTER_AREA)
        lines = ["AprilTag 0: waiting for camera calibration"]
        if calibration is not None:
            corners, ids, _ = detect(cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY))
            matches = [] if ids is None else np.flatnonzero(ids.ravel() == 0)
            lines = ["AprilTag 0: out of view"]
            if len(matches) > 1:
                lines = ["AprilTag 0: duplicate detection"]
            elif len(matches) == 1:
                points = corners[matches[0]].reshape(4, 2)
                points_preview = points * np.array([640 / message.width, 480 / message.height])
                cv2.polylines(preview, [points_preview.astype(np.int32)], True, (0, 255, 110), 3)
                status, result = estimate(points, *calibration)
                lines = ["AprilTag 0: " + status.replace("_", " ")]
                if result is not None:
                    rotation, translation, reprojection = result
                    pose_socket.sendto(json.dumps({
                        "sim_ns": stamp,
                        "received_at": time.monotonic(),
                        "translation": translation.tolist(),
                        "tag_x_axis": rotation[:, 0].tolist(),
                    }).encode(), POSE_ENDPOINT)
                    rvec, _ = cv2.Rodrigues(rotation)
                    roll, pitch, yaw = cv2.RQDecomp3x3(rotation)[0]
                    intrinsics, distortion = calibration
                    scale = np.diag([640 / message.width, 480 / message.height, 1])
                    cv2.drawFrameAxes(preview, scale @ intrinsics, distortion,
                                      rvec, translation, 0.30, 3)
                    x, y, z = translation
                    lines = [
                        f"AprilTag 0   error {reprojection:.2f} px",
                        f"Camera XYZ: {x:+.2f} {y:+.2f} {z:+.2f} m",
                        f"Camera RPY: {roll:+.0f} {pitch:+.0f} {yaw:+.0f} deg",
                    ]
        cv2.rectangle(preview, (0, 0), (639, 8 + len(lines) * 34), (20, 24, 28), -1)
        for row, line in enumerate(lines, start=1):
            cv2.putText(preview, line, (10, row * 34 - 3), cv2.FONT_HERSHEY_SIMPLEX,
                        0.84, (255, 255, 255), 2, cv2.LINE_AA)
        overlay = Image(width=640, height=480, step=640 * 3,
                        pixel_format_type=RGB_INT8, data=preview.tobytes())
        overlay.header.CopyFrom(message.header)
        publisher.publish(overlay)

    node.subscribe(CameraInfo, f"{camera}/camera_info", read_calibration)
    node.subscribe(Image, f"{camera}/image", draw_frame)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        node.unsubscribe(f"{camera}/image")
        node.unsubscribe(f"{camera}/camera_info")
        del node
        pose_socket.close()


if __name__ == "__main__":
    main()
