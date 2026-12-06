#!/usr/bin/env python3
"""Score a recorded dock flight using Gazebo poses and PX4's ULog."""

import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path

from pyulog import ULog


MODEL = "x500_mono_cam_down_0"


def measurements(pose, landing_point):
    p = pose.get("position", {})
    q = pose.get("orientation", {})
    x, y, z, w = (q.get(axis, 0.0) for axis in "xyzw")
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return {
        "horizontal_error_m": round(math.hypot(p.get("x", 0) - landing_point[0],
                                                p.get("y", 0) - landing_point[1]), 4),
        "heading_error_deg": round(math.degrees(yaw), 2),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("ulog", type=Path)
    args = parser.parse_args()
    manifest = args.recording / "inspection_scene.json"
    scene = json.loads(manifest.read_text()) if manifest.exists() else {}
    model_name = scene.get("model", MODEL)
    landing_point = scene.get("pad_enu_m", [0, 0, 0])
    model_poses = {}
    with (args.recording / "pose.jsonl").open() as stream:
        for line in stream:
            sample = json.loads(line)
            model = next((pose for pose in sample["poses"] if pose["name"] == model_name), None)
            if model is not None:
                model_poses[sample["sim_ns"]] = model
    stamps = sorted(model_poses)
    if not stamps:
        raise SystemExit("Recording contains no model ground truth")

    log = ULog(str(args.ulog))
    land = log.get_dataset("vehicle_land_detected").data
    status = log.get_dataset("vehicle_status").data
    airborne_at = None
    touchdown_at = None
    for stamp, landed in zip(land["timestamp"], land["landed"]):
        if airborne_at is None and not landed:
            airborne_at = int(stamp)
        elif airborne_at is not None and landed:
            touchdown_at = int(stamp)
            break
    if touchdown_at is None:
        raise SystemExit("ULog contains no confirmed airborne-to-landed transition")
    ns = touchdown_at * 1000
    index = bisect_left(stamps, ns)
    matches = stamps[max(0, index - 1):index + 1]
    closest = min(matches, key=lambda stamp: abs(stamp - ns))
    if abs(closest - ns) > 100_000_000:
        raise SystemExit("No Gazebo ground truth within 100 ms of PX4 touchdown")

    print(json.dumps({
        "start": measurements(model_poses[stamps[0]], landing_point),
        "touchdown": measurements(model_poses[closest], landing_point),
        "settled": measurements(model_poses[stamps[-1]], landing_point),
        "airborne_seconds": round((touchdown_at - airborne_at) / 1e6, 2),
        "touchdown_pose_gap_ms": round(abs(closest - ns) / 1e6, 2),
        "offboard_seen": bool((status["nav_state"] == 14).any()),
        "disarmed_after_touchdown": bool(
            ((status["timestamp"] >= touchdown_at) & (status["arming_state"] == 1)).any()
        ),
        "failsafe_seen": bool(status["failsafe"].any()),
    }, indent=2))


if __name__ == "__main__":
    main()
