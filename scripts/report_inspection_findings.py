#!/usr/bin/env python3
"""Find rust-colored regions on surveyed panels and write local review findings."""

import argparse
from bisect import bisect_left
from collections import defaultdict
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from panel_projection import project_panel, locate_pixel, surface_plane
from evaluate_dock_pose import OPTICAL_TO_LINK, transform


MIN_AREA_FRACTION = 0.015
MIN_POSITIVE_FRAMES = 3


def inspect_frame(image, poses, panel, scene, intrinsics, distortion):
    model_rotation, model_position = transform(poses[scene["model"]])
    link_rotation, link_position = transform(poses["camera_link"])
    optical_to_world = model_rotation @ link_rotation @ OPTICAL_TO_LINK
    camera_position = model_position + model_rotation @ link_position
    pixels = project_panel(panel, scene, camera_position, optical_to_world, intrinsics, distortion)
    if pixels is None:
        return None
    panel_mask = np.zeros(image.shape[:2], dtype=np.uint8)
    cv2.fillConvexPoly(panel_mask, np.rint(pixels.reshape(4, 2)).astype(np.int32), 255)
    panel_mask = cv2.erode(panel_mask, np.ones((9, 9), dtype=np.uint8))
    area = cv2.countNonZero(panel_mask)
    if area < 500:
        return None

    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    color_mask = cv2.inRange(hsv, (3, 75, 20), (29, 255, 220))
    mask = cv2.bitwise_and(color_mask, panel_mask)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), dtype=np.uint8))
    fraction = cv2.countNonZero(mask) / area
    if fraction < MIN_AREA_FRACTION:
        return fraction, None
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    if count <= 1:
        return fraction, None
    cluster = 1 + np.argmax(stats[1:, cv2.CC_STAT_AREA])
    distance = cv2.distanceTransform(np.uint8(labels == cluster), cv2.DIST_L2, 3)
    _, _, _, point = cv2.minMaxLoc(distance)
    return fraction, locate_pixel(point, surface_plane(panel, scene), camera_position,
                                  optical_to_world, intrinsics, distortion, panel.get("cylinder"))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    root = parser.parse_args().recording
    scene = json.loads((root / "inspection_scene.json").read_text())
    calibration = json.loads((root / "camera_info.json").read_text())
    intrinsics = np.array(calibration["intrinsics"]["k"]).reshape(3, 3)
    distortion = np.array(calibration["distortion"]["k"])
    panels = {panel["id"]: panel for panel in scene["panels"]}
    poses = {}
    with (root / "pose.jsonl").open() as stream:
        for line in stream:
            sample = json.loads(line)
            poses[sample["sim_ns"]] = {pose["name"]: pose for pose in sample["poses"]}
    times = sorted(poses)
    if not times:
        raise SystemExit("No Gazebo camera and model poses are available")

    observations = defaultdict(list)
    with (root / "panel_frames.csv").open() as stream:
        for row in csv.DictReader(stream):
            stamp = int(row["sim_ns"])
            index = bisect_left(times, stamp)
            nearest = min(times[max(0, index - 1):index + 1], key=lambda t: abs(t - stamp))
            sample = poses[nearest]
            if (abs(nearest - stamp) > 40_000_000 or
                    scene["model"] not in sample or "camera_link" not in sample):
                continue
            image = cv2.imread(str(root / row["image"]))
            if image is None:
                continue
            panel_id = row["panel_id"]
            result = inspect_frame(image, sample, panels[panel_id], scene, intrinsics, distortion)
            if result is not None:
                observations[panel_id].append((*result, row["image"], stamp))

    results = []
    for panel_id in panels:
        samples = observations[panel_id]
        fractions = [sample[0] for sample in samples]
        area_fraction = float(np.median(fractions)) if fractions else 0.0
        positives = [sample for sample in samples if sample[1] is not None]
        finding = {
            "panel_id": panel_id, "checked_frames": len(samples),
            "median_rust_color_fraction": round(area_fraction, 4),
            "status": "no_candidate" if samples else "not_evaluated",
        }
        if len(positives) >= MIN_POSITIVE_FRAMES and area_fraction >= MIN_AREA_FRACTION:
            _, point, evidence, stamp = min(positives, key=lambda row: abs(row[0] - area_fraction))
            finding.update(status="suspected_surface_rust_review_required",
                           location_enu_m=[round(x, 3) for x in point],
                           evidence=evidence, evidence_sim_ns=stamp)
        results.append(finding)
        message = f"{panel_id}: {finding['status']}"
        if "location_enu_m" in finding:
            message += f" at ENU {finding['location_enu_m']} m, evidence {finding['evidence']}"
        print(message)
    report = {"method": "rust_color_threshold_known_panel_planes",
              "localization": "simulator_ground_truth_for_prototype",
              "results": results}
    (root / "findings.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
