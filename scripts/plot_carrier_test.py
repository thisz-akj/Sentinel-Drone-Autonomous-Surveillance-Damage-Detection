"""Plot measured drone and carrier motion during a recorded traffic mission."""
import argparse
import json
from pathlib import Path

from aisle_navigation import AisleNavigator

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    root = parser.parse_args().recording
    scene = json.loads((root / "inspection_scene.json").read_text())
    names = [scene["model"], *scene["moving_obstacles"]]
    events = [json.loads(line) for line in (root / "flight.log").read_text().splitlines()
              if line.startswith("{")]
    start = next(e["sim_ns"] for e in events if e.get("event") == "takeoff")
    end = next((e["sim_ns"] for e in events if e.get("event") == "landed_and_disarmed"), np.inf)
    rows = []
    with (root / "pose.jsonl").open() as stream:
        for line in stream:
            sample = json.loads(line)
            if start <= sample["sim_ns"] <= end:
                poses = {p["name"]: p.get("position", {}) for p in sample["poses"]}
                if all(name in poses for name in names):
                    rows.append([(sample["sim_ns"] - start) * 1e-9,
                                 *(poses[n].get(axis, 0) for n in names for axis in "xyz")])
    if not rows:
        raise SystemExit("No synchronized drone and carrier poses in the flight window")
    data = np.asarray(rows)
    fig, (route, gap) = plt.subplots(1, 2, figsize=(10, 5), constrained_layout=True)
    route.plot(data[:, 1], data[:, 2], color="#19475f", label="Drone")
    evaluation = {"clearance_threshold_m": AisleNavigator.radius,
                  "landed_and_disarmed": bool(np.isfinite(end)), "carriers": {}}
    for i, name in enumerate(names[1:]):
        xy = data[:, 4+i*3:6+i*3]
        label = name.replace("_", " ").capitalize()
        route.plot(*xy.T, lw=4, alpha=.65, label=label)
        delta = data[:, 1:3] - xy
        distance = np.linalg.norm(delta, axis=1)
        # Older recordings have smaller pallet carriers; newer runs store forklift bounds.
        bounds = scene.get("carrier_bounds", {"min": [-.375, -.325], "max": [.375, .325]})
        yaw = scene.get("carrier_yaw_rad", {}).get(name, 0.0)
        c, s = np.cos(yaw), np.sin(yaw)
        local_delta = delta @ np.array([[c, -s], [s, c]])
        nearest = np.clip(local_delta, bounds["min"][:2], bounds["max"][:2])
        edge = np.linalg.norm(local_delta - nearest, axis=1)
        clearance = edge
        if len(bounds["max"]) >= 3:
            relative_height = data[:, 3] - data[:, 6+i*3]
            vertical_gap = relative_height - np.clip(relative_height, bounds["min"][2], bounds["max"][2])
            clearance = np.hypot(edge, vertical_gap)
        spans = np.ptp(xy, axis=0)
        evaluation["carriers"][name] = {
            "measured_travel_m": round(float(np.linalg.norm(spans)), 3),
            "east_span_m": round(float(spans[0]), 3),
            "north_span_m": round(float(spans[1]), 3),
            "minimum_horizontal_center_distance_m": round(float(distance.min()), 3),
            "minimum_horizontal_center_to_load_edge_m": round(float(edge.min()), 3),
            "minimum_center_to_carrier_envelope_m": round(float(clearance.min()), 3),
            "margin_breached": bool(clearance.min() < AisleNavigator.radius),
        }
        gap.plot(data[:,0], clearance, label=label)
        print(f"{name}: east/north span {spans[0]:.2f}/{spans[1]:.2f} m, "
              f"minimum horizontal center distance {distance.min():.2f} m")
    route.scatter(*scene["pad_enu_m"][:2], color="black", marker="s", label="Dock")
    route.set(xlabel="East (m)", ylabel="North (m)", aspect="equal", title="Recorded paths")
    gap.set(xlabel="Time from takeoff command (s)", ylabel="Center-to-envelope clearance (m)",
            title="Drone separation from each carrier")
    for ax in (route, gap):
        ax.legend(fontsize=8)
        ax.grid(alpha=.2)
    fig.savefig(root / "traffic-test.png", dpi=150)
    evaluation["fixed_obstacles"] = {}
    for obstacle in scene.get("fixed_obstacles", []):
        delta = data[:,1:3] - obstacle["xy_m"]
        radius = obstacle["radius_m"]
        # Conservative top-down footprint of base plate, collars and horizontal branch.
        base = np.linalg.norm(np.maximum(np.abs(delta)-.34, 0), axis=1)
        collar = np.maximum(np.linalg.norm(delta, axis=1)-radius-.045, 0)
        elbow = np.linalg.norm(delta-np.clip(delta, [-.08, -radius], [.60, radius]), axis=1)
        minimum = float(np.minimum.reduce([base, collar, elbow]).min())
        evaluation["fixed_obstacles"][obstacle["name"]] = {
            "minimum_center_to_footprint_m": round(minimum, 3),
            "margin_breached": minimum < AisleNavigator.radius,
        }
    evaluation["tanks"] = {}
    for panel in scene.get("panels", []):
        cylinder = panel.get("cylinder")
        asset = panel.get("asset")
        if not cylinder or asset in evaluation["tanks"]:
            continue
        distance = np.linalg.norm(data[:, 1:3] - cylinder["axis_xy_m"], axis=1)
        shell_gap = float((distance - cylinder["radius_m"]).min())
        # The outlet extends 0.78 m beyond the shell. This circular envelope
        # conservatively includes the foundation, roof and external fittings.
        envelope_gap = shell_gap - .78
        evaluation["tanks"][asset] = {
            "minimum_center_to_shell_m": round(shell_gap, 3),
            "minimum_center_to_conservative_fitting_envelope_m": round(envelope_gap, 3),
            "margin_breached": envelope_gap < AisleNavigator.radius,
        }
    measured = [*evaluation["carriers"].values(), *evaluation["fixed_obstacles"].values(),
                *evaluation["tanks"].values()]
    evaluation["margin_breached"] = any(c["margin_breached"] for c in measured)
    (root / "traffic-evaluation.json").write_text(json.dumps(evaluation, indent=2) + "\n")
    print("Traffic clearance test:", "FAIL" if evaluation["margin_breached"] else "PASS")


if __name__ == "__main__":
    main()
