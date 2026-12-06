#!/usr/bin/env python3
"""Estimate dock tag poses offline and compare them with Gazebo ground truth."""

import argparse
from bisect import bisect_left
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from record_dock import MODEL


HALF_SIDE = 0.45
MARKER_HEIGHT = 0.002
CORNERS = HALF_SIDE * np.array([[-1, 1, 0], [1, 1, 0], [1, -1, 0], [-1, -1, 0]],
                               dtype=np.float64)
OPTICAL_TO_LINK = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
MAX_POSE_GAP_NS = 30_000_000
TAG_FAMILIES = {"aruco": cv2.aruco.DICT_4X4_50,
                "apriltag": cv2.aruco.DICT_APRILTAG_36h11}


def tag_detector(family):
    dictionary = cv2.aruco.getPredefinedDictionary(TAG_FAMILIES[family])
    if hasattr(cv2.aruco, "ArucoDetector"):
        parameters = cv2.aruco.DetectorParameters()
        parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        return cv2.aruco.ArucoDetector(dictionary, parameters).detectMarkers
    parameters = cv2.aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return lambda image: cv2.aruco.detectMarkers(image, dictionary, parameters=parameters)


def transform(pose):
    position = pose.get("position", {})
    orientation = pose.get("orientation", {})
    xyz = np.array([position.get(axis, 0) for axis in "xyz"])
    vector = np.array([orientation.get(axis, 0) for axis in "xyz"])
    norm = np.linalg.norm(vector)
    rotation = np.eye(3)
    if norm:
        angle = 2 * np.arctan2(norm, orientation.get("w", 0))
        rotation, _ = cv2.Rodrigues(vector * (angle / norm))
    return rotation, xyz


def angle_degrees(a, b):
    cosine = np.clip((np.trace(a.T @ b) - 1) / 2, -1, 1)
    return float(np.degrees(np.arccos(cosine)))


def estimate(image_points, intrinsics, distortion):
    _, rotations, translations, errors = cv2.solvePnPGeneric(
        CORNERS, image_points, intrinsics, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE
    )
    candidates = []
    for rvec, tvec, error in zip(rotations, translations, errors if errors is not None else ()):
        rotation, _ = cv2.Rodrigues(rvec)
        translation = tvec.ravel()
        if ((CORNERS @ rotation.T + translation)[:, 2] > 0).all() and (
            rotation[:, 2] @ translation < 0
        ):
            candidates.append((rotation, translation, float(error.item())))
    if not candidates:
        return "invalid_pose", None
    candidates.sort(key=lambda candidate: candidate[2])
    best = candidates[0]
    if best[2] > 1:
        return "high_reprojection_error", None
    if len(candidates) > 1:
        alternate = candidates[1]
        if alternate[2] - best[2] < 0.1 and angle_degrees(best[0], alternate[0]) > 5:
            return "ambiguous_pose", None
    return "accepted", best


def ground_truth(poses):
    model_rotation, model_position = transform(poses[MODEL])
    link_rotation, link_position = transform(poses["camera_link"])
    camera_to_world = model_rotation @ link_rotation @ OPTICAL_TO_LINK
    camera_position = model_position + model_rotation @ link_position
    marker_in_world = np.array([0, 0, MARKER_HEIGHT])
    return camera_to_world.T, camera_to_world.T @ (marker_in_world - camera_position)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--family", choices=TAG_FAMILIES)
    args = parser.parse_args()
    root = args.recording
    info = json.loads((root / "camera_info.json").read_text())
    intrinsics = np.asarray(info["intrinsics"]["k"]).reshape(3, 3)
    distortion = np.asarray(info["distortion"]["k"])
    samples = []
    with (root / "pose.jsonl").open() as stream:
        for line in stream:
            sample = json.loads(line)
            poses = {pose["name"]: pose for pose in sample["poses"]}
            if MODEL in poses and "camera_link" in poses:
                samples.append((sample["sim_ns"], poses))
    samples.sort(key=lambda sample: sample[0])
    timestamps = [sample[0] for sample in samples]
    if not timestamps:
        raise SystemExit("No model and camera poses in the recording")
    frames = sorted((root / "frames").glob("*.jpg"))
    if not frames:
        raise SystemExit("No recorded camera images")

    family_file = root / "tag_family.txt"
    family = args.family or (family_file.read_text().strip() if family_file.exists() else "aruco")
    detect = tag_detector(family)
    counts = {}
    elevated_counts = {}
    translation_errors = []
    rotation_errors = []
    with (root / "dock-pose.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["sim_ns", "status", "pose_gap_ms", "tx_m", "ty_m", "tz_m",
                         "rx_rad", "ry_rad", "rz_rad", "reprojection_px",
                         "translation_error_m", "rotation_error_deg"])
        for frame in frames:
            stamp = int(frame.stem)
            index = bisect_left(timestamps, stamp)
            nearby = range(max(0, index - 1), min(len(timestamps), index + 1))
            index = min(nearby, key=lambda i: abs(timestamps[i] - stamp))
            gap = abs(timestamps[index] - stamp)
            image = cv2.imread(str(frame), cv2.IMREAD_GRAYSCALE)
            row = []
            if image is None:
                status = "unreadable_image"
            else:
                corners, ids, _ = detect(image)
                matches = [] if ids is None else np.flatnonzero(ids.ravel() == 0)
                if len(matches) != 1:
                    status = "marker_missing" if len(matches) == 0 else "duplicate_marker"
                else:
                    status, result = estimate(corners[matches[0]].reshape(4, 2),
                                              intrinsics, distortion)
                    if result is not None:
                        rotation, translation, reprojection = result
                        rvec, _ = cv2.Rodrigues(rotation)
                        row = [*translation, *rvec.ravel(), reprojection]
                        if gap > MAX_POSE_GAP_NS:
                            status = "no_nearby_ground_truth"
                        else:
                            true_rotation, true_translation = ground_truth(samples[index][1])
                            translation_error = np.linalg.norm(translation - true_translation)
                            rotation_error = angle_degrees(rotation, true_rotation)
                            translation_errors.append(float(translation_error))
                            rotation_errors.append(rotation_error)
                            row.extend([translation_error, rotation_error])
            writer.writerow([stamp, status, gap / 1e6, *row])
            counts[status] = counts.get(status, 0) + 1
            if gap <= MAX_POSE_GAP_NS:
                model_pose = samples[index][1][MODEL]
                height = model_pose.get("position", {}).get("z", 0)
                if height >= 2:
                    elevated_counts[status] = elevated_counts.get(status, 0) + 1

    print(json.dumps(counts, indent=2))
    if elevated_counts:
        print("Results at model height >= 2 m:", json.dumps(elevated_counts))
    if not translation_errors:
        print("No accepted pose could be compared with ground truth")
        return
    for label, errors in (("translation (m)", translation_errors), ("rotation (deg)", rotation_errors)):
        median, p95 = np.percentile(errors, [50, 95])
        print(f"{label}: median {median:.3f}, p95 {p95:.3f}")


if __name__ == "__main__":
    main()
