#!/usr/bin/env python3
"""Run ONNX segmentation on the forward camera and publish inspection observations."""

import json
import socket
from pathlib import Path
import time
import os

import cv2
import numpy as np
from gz.msgs10.camera_info_pb2 import CameraInfo
from gz.msgs10.image_pb2 import Image, RGB_INT8
from gz.transport13 import Node

from inspection_link import PREVIEW, RESULT, STATE, read_messages, send_message, udp_listener
from panel_projection import surface_plane, CAMERA_IN_BODY_M, OPTICAL_TO_BODY, locate_pixel, project_panel
from record_dock import rgb_image, timestamp_ns
from rust_model import color_baseline, inspection_model


ROOT = Path(__file__).resolve().parents[1]
MIN_MASK_FRACTION = 0.02
PANEL_INTERIOR_SCALE = 0.64


def panel_interior(polygon, scale=PANEL_INTERIOR_SCALE):
    # Leave a guard band for localization error at the projected edges.
    center = polygon.mean(axis=0)
    return np.rint(center + scale * (polygon - center)).astype(np.int32)


def score_panel(rgb, model, polygon, allow_color_fallback=True):
    h, w = rgb.shape[:2]
    x0, y0 = np.maximum(0, polygon.min(axis=0))
    x1, y1 = np.minimum([w, h], polygon.max(axis=0) + 1)
    if (x1 - x0) * (y1 - y0) < 1500:
        return None
    roi = cv2.cvtColor(rgb[y0:y1, x0:x1], cv2.COLOR_RGB2BGR)
    panel_mask = np.zeros(roi.shape[:2], dtype=np.uint8)
    cv2.fillConvexPoly(panel_mask, (polygon - [x0, y0]).astype(np.int32), 255)
    panel_mask = cv2.erode(panel_mask, np.ones((7, 7), dtype=np.uint8)) != 0
    if np.count_nonzero(panel_mask) < 1000:
        return None
    start = time.perf_counter()
    probability = model.probabilities(roi)
    latency_ms = (time.perf_counter() - start) * 1000
    mask = np.uint8((probability >= model.threshold) & panel_mask)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8))
    fraction = np.count_nonzero(mask) / np.count_nonzero(panel_mask)
    method = "ml"
    if fraction < MIN_MASK_FRACTION and allow_color_fallback:
        mask = np.uint8(color_baseline(roi) & panel_mask)
        fraction = np.count_nonzero(mask) / np.count_nonzero(panel_mask)
        method = "color_fallback"
    selected = mask.astype(bool)
    view = rgb[y0:y1, x0:x1]
    color = [255, 105, 24] if method == "ml" else [236, 194, 82]
    view[selected] = (0.53 * view[selected] + 0.47 * np.array(color)).astype(np.uint8)
    if fraction < MIN_MASK_FRACTION:
        return fraction, latency_ms, None, None, "none"
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count <= 1:
        return fraction, latency_ms, None, None, "none"
    cluster = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    cluster_mask = labels == cluster
    distance = cv2.distanceTransform(np.uint8(cluster_mask), cv2.DIST_L2, 3)
    _, _, _, (x, y) = cv2.minMaxLoc(distance)
    pixel = (int(x + x0), int(y + y0))
    cv2.drawMarker(rgb, pixel, (255, 245, 225), cv2.MARKER_CROSS, 17, 2)
    confidence = float(np.mean(probability[cluster_mask])) if method == "ml" else None
    return fraction, latency_ms, pixel, confidence, method


def main():
    cv2.setNumThreads(2)
    scene = json.loads((ROOT / "logs/warehouse_inspection.json").read_text())
    model = inspection_model(scene)
    panels = {panel["id"]: panel for panel in scene["panels"]}
    camera = f"/world/{scene['world']}/model/{scene['model']}/link/camera_link/sensor/imager"
    node = Node()
    publisher = node.advertise(PREVIEW, Image)
    states = udp_listener(STATE)
    result_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    calibration = None
    last_stamp = None
    latest = None

    def read_calibration(message):
        nonlocal calibration
        calibration = (np.asarray(message.intrinsics.k).reshape(3, 3),
                       np.asarray(message.distortion.k))

    def process(message):
        nonlocal last_stamp, latest
        stamp = timestamp_ns(message.header)
        if last_stamp is not None and 0 <= stamp - last_stamp < (30_000_000 if os.environ.get("INSPECTION_RECORDING") == "1" else 120_000_000):
            return
        last_stamp = stamp
        for state in read_messages(states):
            latest = state
        image = rgb_image(message).copy()
        title = "Rust segmentation   |   Awaiting capture"
        location_text = None
        if (calibration is not None and latest and latest["panel_id"] in panels and
                abs(latest["sim_ns"] - stamp) <= 160_000_000 and
                time.monotonic() - latest["received_at"] < 0.45):
            intrinsics, distortion = calibration
            body_rotation = np.array(latest["body_to_enu"])
            camera_position = np.array(latest["body_enu_m"]) + body_rotation @ CAMERA_IN_BODY_M
            optical_to_world = body_rotation @ OPTICAL_TO_BODY
            panel_id = latest["panel_id"]
            polygon = project_panel(panels[panel_id], scene, camera_position,
                                    optical_to_world, intrinsics, distortion)
            if polygon is not None:
                polygon = panel_interior(polygon, .90 if scene.get("target_type") in ("freight_container","liquid_tank") else PANEL_INTERIOR_SCALE)
                result = score_panel(image, model, polygon)
                cv2.polylines(image, [polygon], True, (78, 231, 213), 2, cv2.LINE_AA)
                if result is not None:
                    fraction, latency_ms, pixel, probability, method = result
                    point = None if pixel is None else locate_pixel(
                        pixel, surface_plane(panels[panel_id], scene), camera_position, optical_to_world,
                        intrinsics, distortion, panels[panel_id].get("cylinder"))
                    status = {"ml": "model candidate", "color_fallback": "color candidate",
                              "none": "no candidate"}[method]
                    asset = panels[panel_id].get("asset", panel_id)
                    title = f"{asset}   |   {status}   |   {100 * fraction:.1f}% mask"
                    if point is not None:
                        location_text = f"Map (m)   E {point[0]:.2f}   N {point[1]:.2f}   Up {point[2]:.2f}"
                    send_message(result_socket, RESULT, {
                        "sim_ns": stamp, "received_at": time.monotonic(),
                        "panel_id": panel_id, "phase": latest["phase"],
                        "fraction": fraction, "pixel": pixel, "region_probability": probability,
                        "location_enu_m": point, "inference_ms": latency_ms,
                        "panel_polygon": polygon.tolist(), "method": method,
                    })
        cv2.rectangle(image, (0, 0), (image.shape[1], 38), (16, 24, 35), -1)
        cv2.putText(image, title, (11, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.70,
                    (245, 250, 255), 2, cv2.LINE_AA)
        if location_text:
            cv2.rectangle(image, (0, 38), (image.shape[1], 64), (16, 24, 35), -1)
            cv2.putText(image, location_text, (11, 58), cv2.FONT_HERSHEY_SIMPLEX, .55,
                        (210, 230, 245), 1, cv2.LINE_AA)
        overlay = Image(width=message.width, height=message.height, step=message.width * 3,
                        data=image.tobytes(), pixel_format_type=RGB_INT8)
        overlay.header.CopyFrom(message.header)
        publisher.publish(overlay)

    node.subscribe(CameraInfo, f"{camera}/camera_info", read_calibration)
    node.subscribe(Image, f"{camera}/image", process)
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass
    finally:
        node.unsubscribe(f"{camera}/image")
        node.unsubscribe(f"{camera}/camera_info")
        states.close()
        result_socket.close()


if __name__ == "__main__":
    main()
