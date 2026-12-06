#!/usr/bin/env python3
"""Record timestamped Gazebo frames, calibration and ground-truth poses."""

import argparse
import json
import os
import signal
import time
from pathlib import Path

import cv2
import numpy as np
from google.protobuf.json_format import MessageToDict
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image, RGB_INT8
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node


WORLD = "/world/inspection_dock"
MODEL = "x500_mono_cam_down_0"
CAMERA = f"{WORLD}/model/{MODEL}/link/camera_link/sensor/imager"


def timestamp_ns(header):
    return header.stamp.sec * 1_000_000_000 + header.stamp.nsec


def rgb_image(message):
    if message.pixel_format_type != RGB_INT8:
        raise ValueError(f"Expected RGB_INT8, got {message.pixel_format_type}")
    rows = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
    return rows[:, :message.width * 3].reshape(message.height, message.width, 3)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--seconds", type=int, default=45)
    parser.add_argument("--inspection", action="store_true", help="Record the forward inspection camera")
    args = parser.parse_args()
    if args.seconds < 1:
        parser.error("--seconds must be positive")
    frames = args.output / "frames"
    frames.mkdir(parents=True)
    world, model = WORLD, MODEL
    if args.inspection:
        manifest_path = Path(__file__).resolve().parents[1] / "logs/warehouse_inspection.json"
        manifest = json.loads(manifest_path.read_text())
        world, model = "/world/" + manifest["world"], manifest["model"]
        (args.output / "inspection_scene.json").write_text(json.dumps(manifest, indent=2))
    camera = f"{world}/model/{model}/link/camera_link/sensor/imager"
    last_frame = None
    failure = None
    camera_info = args.output / "camera_info.json"
    family_file = args.output / "tag_family.txt"
    family_saved = False
    pose_count = 0
    stopping = False

    def stop_recording(signum, frame):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop_recording)

    def record_image(message):
        nonlocal last_frame, failure
        stamp = timestamp_ns(message.header)
        if last_frame is not None and stamp - last_frame < (1 if args.inspection else 100_000_000):
            return
        try:
            rgb = rgb_image(message)
            path = frames / f"{stamp:019d}.jpg"
            if not cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
                raise OSError(f"Could not write {path}")
            last_frame = stamp
        except (ValueError, OSError, cv2.error) as error:
            failure = error

    def record_info(message):
        nonlocal failure
        if not camera_info.exists():
            try:
                camera_info.write_text(json.dumps(MessageToDict(message), indent=2))
            except OSError as error:
                failure = error

    pose_names = {model, "base_link", "camera_link"}
    if args.inspection:
        pose_names.update(manifest.get("moving_obstacles", []))

    def record_pose(message):
        nonlocal pose_count, failure, family_saved
        poses = [MessageToDict(pose) for pose in message.pose
                 if pose.name in pose_names]
        if poses:
            try:
                if not args.inspection and not family_saved:
                    names = {pose.name for pose in message.pose}
                    for name, family in (("apriltag_dock", "apriltag"), ("aruco_dock", "aruco")):
                        if name in names:
                            family_file.write_text(family + "\n")
                            family_saved = True
                            break
                with (args.output / "pose.jsonl").open("a") as stream:
                    print(json.dumps({"sim_ns": timestamp_ns(message.header),
                                      "poses": poses}), file=stream)
                pose_count += 1
            except OSError as error:
                failure = error

    node = Node()
    node.subscribe(Image, f"{camera}/image", record_image)
    node.subscribe(CameraInfo, f"{camera}/camera_info", record_info)
    node.subscribe(Pose_V, f"{world}/pose/info", record_pose)
    end = time.monotonic() + args.seconds
    try:
        while time.monotonic() < end and failure is None and not stopping:
            time.sleep(0.2)
    finally:
        for topic in (f"{camera}/image", f"{camera}/camera_info", f"{world}/pose/info"):
            node.unsubscribe(topic)
        del node
    if failure is not None:
        raise SystemExit(str(failure))
    if last_frame is None or not camera_info.is_file() or pose_count == 0:
        raise SystemExit("Incomplete recording: expected frames, calibration and poses")
    print(f"Recorded {len(list(frames.glob('*.jpg')))} frames and {pose_count} pose samples",
          flush=True)


if __name__ == "__main__":
    main()
    # Gazebo Transport 13 can abort during interpreter teardown even after
    # unsubscription. At this point every recording file has been closed.
    os._exit(0)
