#!/usr/bin/env python3
"""Compare model-only responses on one recorded simulator panel pass."""

import argparse
from bisect import bisect_left
from collections import defaultdict
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from evaluate_dock_pose import transform
from panel_projection import OPTICAL_TO_LINK, project_panel
from rust_model import RustModel
from show_rust_inspection import MIN_MASK_FRACTION, panel_interior, score_panel


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("models", nargs="+", type=Path)
    args = parser.parse_args()
    root = args.recording
    scene = json.loads((root / "inspection_scene.json").read_text())
    info = json.loads((root / "camera_info.json").read_text())
    k = np.asarray(info["intrinsics"]["k"]).reshape(3, 3)
    distortion = np.asarray(info["distortion"]["k"])
    panels = {panel["id"]: panel for panel in scene["panels"]}
    poses = {}
    with (root / "pose.jsonl").open() as stream:
        for line in stream:
            row = json.loads(line)
            links = {link["name"]: link for link in row["poses"]}
            if scene["model"] in links and "camera_link" in links:
                poses[row["sim_ns"]] = links
    timestamps = sorted(poses)
    if not timestamps:
        raise SystemExit("No simulator poses available")

    cv2.setNumThreads(2)
    models = {path.name: RustModel(path) for path in args.models}
    totals = {name: defaultdict(list) for name in models}
    with (root / "panel_frames.csv").open() as stream:
        for row in csv.DictReader(stream):
            stamp = int(row["sim_ns"])
            index = bisect_left(timestamps, stamp)
            nearest = min(timestamps[max(0, index - 1):index + 1], key=lambda t: abs(t - stamp))
            if abs(nearest - stamp) > 40_000_000:
                continue
            links = poses[nearest]
            model_rotation, model_position = transform(links[scene["model"]])
            link_rotation, link_position = transform(links["camera_link"])
            panel_id = row["panel_id"]
            polygon = project_panel(panels[panel_id], scene,
                                    model_position + model_rotation @ link_position,
                                    model_rotation @ link_rotation @ OPTICAL_TO_LINK, k, distortion)
            image = cv2.imread(str(root / row["image"]))
            if polygon is None or image is None:
                continue
            polygon = panel_interior(polygon)
            rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            for name, model in models.items():
                result = score_panel(rgb.copy(), model, polygon, allow_color_fallback=False)
                if result is not None:
                    totals[name][panel_id].append(result)

    report = {}
    for name, results in totals.items():
        if results.keys() != panels.keys():
            raise SystemExit(f"Not every mapped panel could be scored for {name}")
        report[name] = {}
        for panel, observations in results.items():
            fractions = [row[0] for row in observations]
            report[name][panel] = {
                "frames_evaluated": len(observations),
                "candidate_frames": sum(row[2] is not None for row in observations),
                "median_mask_fraction": float(np.median(fractions)),
                "area_threshold": MIN_MASK_FRACTION,
            }
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
