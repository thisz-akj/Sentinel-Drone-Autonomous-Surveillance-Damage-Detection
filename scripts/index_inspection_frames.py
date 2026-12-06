#!/usr/bin/env python3
"""Index inspection capture windows against frames and Gazebo ground truth."""

import argparse
from bisect import bisect_left
import csv
import json
from pathlib import Path
import shutil


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()
    root = args.recording
    scene = json.loads((root / "inspection_scene.json").read_text())
    panels = {panel["id"]: panel for panel in scene["panels"]}
    windows = {}
    starts = {}
    with (root / "flight.log").open() as stream:
        for line in stream:
            if not line.startswith("{"):
                continue
            event = json.loads(line)
            if event.get("event") not in {"capture_start", "capture_interrupted", "capture_end"}:
                continue
            panel_id = event["panel_id"]
            if event["event"] == "capture_start":
                starts[panel_id] = event["sim_ns"]
            elif event["event"] == "capture_interrupted":
                starts.pop(panel_id, None)
            elif event["event"] == "capture_end":
                windows[panel_id] = (starts.pop(panel_id), event["sim_ns"])
    if panels.keys() != windows.keys():
        raise SystemExit("Flight log does not contain a completed window for every panel")

    positions = {}
    with (root / "pose.jsonl").open() as stream:
        for line in stream:
            row = json.loads(line)
            for pose in row["poses"]:
                if pose["name"] == scene["model"]:
                    positions[row["sim_ns"]] = pose.get("position", {})
                    break
    poses = sorted(positions)
    if not poses:
        raise SystemExit("No aircraft poses available")
    frames = sorted((root / "frames").glob("*.jpg"))
    samples = root / "samples"
    samples.mkdir(exist_ok=True)
    with (root / "panel_frames.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["panel_id", "surface", "image", "sim_ns",
                         "vehicle_east_m", "vehicle_north_m", "vehicle_up_m", "pose_gap_ms"])
        for panel_id, (start, end) in windows.items():
            matched = []
            for frame in frames:
                stamp = int(frame.stem)
                if not start <= stamp <= end:
                    continue
                index = bisect_left(poses, stamp)
                closest = min(poses[max(0, index - 1):index + 1],
                              key=lambda item: abs(item - stamp))
                gap = abs(closest - stamp)
                if gap > 40_000_000:
                    continue
                position = positions[closest]
                writer.writerow([panel_id, panels[panel_id]["surface"], frame.relative_to(root),
                                 stamp, *(position.get(axis, 0) for axis in "xyz"), gap / 1e6])
                matched.append(frame)
            if not matched:
                raise SystemExit(f"No timestamp-matched camera frames for {panel_id}")
            shutil.copyfile(matched[len(matched) // 2], samples / f"{panel_id}.jpg")
            print(f"{panel_id}: {len(matched)} frames")


if __name__ == "__main__":
    main()
