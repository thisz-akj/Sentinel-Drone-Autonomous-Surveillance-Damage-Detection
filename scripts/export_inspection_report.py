#!/usr/bin/env python3
"""Export the live ML mission's evidence and ground-truth localization checks."""

import argparse
from bisect import bisect_left
from html import escape
import json
from pathlib import Path

import cv2
import numpy as np

from evaluate_dock_pose import transform
from panel_projection import surface_plane, OPTICAL_TO_LINK, locate_pixel
from rust_model import inspection_model
from show_rust_inspection import score_panel


def closest(stamps, stamp):
    index = bisect_left(stamps, stamp)
    return min(stamps[max(0, index - 1):index + 1], key=lambda item: abs(item - stamp))


def evidence(root, panel, observation, frames, poses, scene, intrinsics, distortion, model):
    panel_id = panel["id"]
    stamp = observation["sim_ns"]
    frame_stamp = closest(sorted(frames), stamp)
    if abs(frame_stamp - stamp) > 45_000_000:
        raise RuntimeError(f"No synchronized evidence image available for {panel_id}")
    source = frames[frame_stamp]
    image = cv2.imread(str(source))
    if image is None:
        raise RuntimeError(f"Could not read evidence frame {source}")
    directory = root / "evidence"
    directory.mkdir(exist_ok=True)
    annotated = directory / f"{panel_id}.jpg"
    rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    polygon = np.asarray(observation["panel_polygon"], dtype=np.int32)
    score_panel(rgb, model, polygon)
    cv2.polylines(rgb, [polygon], True, (78, 231, 213), 2, cv2.LINE_AA)
    cv2.drawMarker(rgb, tuple(observation["pixel"]), (255, 245, 225), cv2.MARKER_CROSS, 20, 2)
    if not cv2.imwrite(str(annotated), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
        raise OSError(f"Could not write {annotated}")
    result = {
        "location_enu_m": [round(value, 3) for value in observation["location_enu_m"]],
        "mask_fraction": round(observation["fraction"], 4),
        "method": observation["method"],
        "evidence_sim_ns": stamp,
        "evidence": str(source.relative_to(root)),
        "annotated_evidence": str(annotated.relative_to(root)),
        "evidence_time_gap_ms": abs(frame_stamp - stamp) / 1e6,
    }
    pose_stamp = closest(sorted(poses), stamp)
    if abs(pose_stamp - stamp) <= 40_000_000:
        sample = poses[pose_stamp]
        body_rotation, body_position = transform(sample[scene["model"]])
        link_rotation, link_position = transform(sample["camera_link"])
        point = locate_pixel(observation["pixel"], surface_plane(panel, scene),
                             body_position + body_rotation @ link_position,
                             body_rotation @ link_rotation @ OPTICAL_TO_LINK,
                             intrinsics, distortion, panel.get("cylinder"))
        if point is not None:
            error = np.linalg.norm(np.array(point) - observation["location_enu_m"])
            result["simulator_localization_check_m"] = round(float(error), 3)
    return result


def write_yard_map(root, scene, findings, poses):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(9, 7), constrained_layout=True)
    if scene.get("environment") == "berlin_factory_scan":
        from matplotlib.collections import LineCollection
        from factory_scan import read_scan
        # Slice the actual scanned geometry at inspection elevation for the map.
        for vertices, _, _, triangles in read_scan()[0]:
            faces = vertices[triangles]
            z = faces[:, :, 2] - 3.3
            crossed = (z.min(axis=1) < 0) & (z.max(axis=1) > 0)
            faces = faces[crossed]
            segments = []
            for tri in faces:
                points = []
                for a, b in zip(tri, np.roll(tri, -1, axis=0)):
                    if (a[2] < 3.3) != (b[2] < 3.3):
                        points.append(a[:2] + (b[:2] - a[:2]) * (3.3-a[2]) / (b[2]-a[2]))
                if len(points) == 2:
                    segments.append(points)
            ax.add_collection(LineCollection(segments, colors="#adb5af", linewidths=.8))
    if scene.get("environment") == "steel_production_hall":
        # Three enclosed sides of the 24 x 40 m steel hall; the west end is open.
        ax.plot([-20, 20, 20, -20], [-12, -12, 12, 12], color="#87958c",
                linewidth=1.8, label="Hall walls")
    track = [poses[t][scene["model"]].get("position", {}) for t in sorted(poses)]
    ax.plot([p.get("x", 0) for p in track], [p.get("y", 0) for p in track],
            color="#346688", linewidth=1.7, label="Recorded flight")
    ax.scatter(*scene["pad_enu_m"][:2], marker="s", color="#233743", label="AprilTag dock")
    for obstacle in scene.get("fixed_obstacles", []):
        ax.scatter(*obstacle["xy_m"], marker="s", s=15, color="#626b69")
    labelled = set()
    for panel, finding in zip(scene["panels"], findings):
        center, normal = surface_plane(panel, scene)
        tangent = np.array([-normal[1], normal[0]])
        ends = center[:2] + np.array([-.9, .9])[:, None] * tangent
        ax.plot(*ends.T, color="#4a5355", linewidth=4, solid_capstyle="butt")
        point = finding.get("location_enu_m")
        if point:
            ax.scatter(*point[:2], marker="X", color="#be522f", s=65, zorder=4)
        else:
            ax.scatter(*center[:2], marker="o", facecolors="white", edgecolors="#4a5355", zorder=4)
        if panel["asset"] not in labelled:
            if "cylinder" in panel:
                tank = panel["cylinder"]
                ax.add_patch(plt.Circle(tank["axis_xy_m"], tank["radius_m"], color="#b4c3c0", alpha=.42))
            ax.annotate(panel["asset"], center[:2], xytext=(6, 7), textcoords="offset points")
            labelled.add(panel["asset"])
    ax.scatter([], [], marker="X", color="#be522f", label="Reported candidate")
    ax.scatter([], [], facecolors="white", edgecolors="#4a5355", label="No reported candidate")
    east, north = scene["yard_center_xy_m"]
    width, height = scene["yard_size_m"]
    ax.set(xlim=(east-width/2, east+width/2), ylim=(north-height/2, north+height/2),
           aspect="equal", xlabel="Map east (m)", ylabel="Map north (m)",
           title={"berlin_factory_scan": "Berlin factory hall inspection",
                  "steel_production_hall": "Steel production hall inspection"}.get(scene.get("environment"), "Process yard inspection"))
    ax.grid(alpha=.2)
    ax.legend(loc="lower right")
    fig.savefig(root / "inspection-map.png", dpi=150)
    plt.close(fig)


def container_summaries(findings):
    groups = {}
    for section in findings:
        row = groups.setdefault(section["asset"], {
            "asset": section["asset"], "zone": section["zone"], "cargo": section["cargo"],
            "sections_planned": section["section_count"], "sections_inspected": 0,
            "findings": [],
        })
        if section["status"] != "not_inspected":
            row["sections_inspected"] += 1
        if "location_enu_m" in section:
            row["findings"].append(section)
    for row in groups.values():
        if row["findings"]:
            row["status"] = "Rust candidate for review"
        elif row["sections_inspected"] == row["sections_planned"]:
            row["status"] = "No rust candidate on surveyed side"
        else:
            row["status"] = "Inspection incomplete"
    return list(groups.values())


def write_review_page(root, report):
    cards = []
    for finding in report["panels"]:
        name = escape(finding.get("asset", finding["panel_id"]))
        if finding.get("zone"):
            name += " · " + escape(finding["zone"])
        status = escape(finding["status"].replace("_", " ").capitalize())
        details = ""
        if "annotated_evidence" in finding:
            coordinates = ", ".join(f"{value:.2f}" for value in finding["location_enu_m"])
            details = (f'<img src="{escape(finding["annotated_evidence"])}" alt="Rust mask on {name}">'
                       f'<p><strong>Location</strong> {coordinates} m ENU</p>'
                       f'<p><strong>Mask area</strong> {100 * finding["mask_fraction"]:.1f}% of surveyed region</p>'
                       f'<p><strong>Signal</strong> {escape(finding["method"].replace("_", " "))}</p>'
                       f'<p><a href="{escape(finding["evidence"])}">Open original evidence</a></p>')
        cards.append(f"<article><h2>{name.replace('_', ' ').title()}</h2>"
                     f"<p>{status}</p>{details}</article>")
    if "containers" in report or "tanks" in report:
        cards = []
        for item in report.get("tanks", report.get("containers", [])):
            body = [f'<p>{escape(item["status"])}</p>',
                    f'<p>{escape(item["cargo"])} · {escape(item["zone"])}</p>',
                    f'<p>{item["sections_inspected"]}/{item["sections_planned"]} side sections inspected</p>']
            for patch in item["findings"]:
                coords = ", ".join(f"{v:.2f}" for v in patch["location_enu_m"])
                body.append(f'<p>Section {patch["section"]} · {coords} m ENU · {escape(patch["method"])}</p>'
                            f'<a href="{escape(patch["evidence"])}"><img src="{escape(patch["annotated_evidence"])}" '
                            f'alt="Surface corrosion candidate"></a>')
            cards.append(f'<article><h2>{escape(item["asset"])}</h2>{"".join(body)}</article>')
    mission = "Completed with AprilTag landing" if report["mission_completed"] else "Incomplete"
    landing = report.get("landing_score")
    touchdown = (f'<p class="metric">{landing["touchdown"]["horizontal_error_m"] * 100:.1f} cm'
                 ' from pad center at touchdown</p>') if landing else ""
    traffic = report.get("traffic_evaluation")
    traffic_note = ""
    if traffic:
        outcome = "Failed" if traffic["margin_breached"] else "Passed"
        traffic_note = (f'<p>Obstacle clearance test · {outcome}</p>'
                        '<p><a style="color:inherit" href="traffic-test.png">View measured flight paths</a></p>')
    map_image = ('<img src="inspection-map.png" alt="Recorded route and reported corrosion locations">'
                 if "inspection_map" in report else "")
    attribution = ""
    if report.get("environment") == "berlin_factory_scan":
        attribution = ('<p>Factory imagery from <a href="https://sketchfab.com/3d-models/b7866279b7224c48a31b85fe7cedae59">'
                       'Abandoned Factory Hall Scan</a> by Pers Scans, '
                       '<a href="https://creativecommons.org/licenses/by/4.0/">CC BY 4.0</a>. '
                       'Converted for Gazebo. Inspection coupons, traffic and dock added for this experiment.</p>')
    if report.get("environment") == "steel_production_hall":
        attribution = ('<p>Factory hall, forklifts, freight containers and pallet loads by Tevy, CC0 1.0. '
                       '<a href="https://tevy.dev/models/factory-hall">Hall model</a> · '
                       '<a href="https://tevy.dev/models/forklift">Forklift model</a></p>')
    demo_note = ""
    if "first_alert_after_takeoff_command_sim_s" in report:
        demo_note = f'<p>First rust candidate {report["first_alert_after_takeoff_command_sim_s"]:.1f} simulated seconds after takeoff command</p>'
    page = f"""<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Warehouse inspection findings</title><style>
body {{margin:0;background:#edf0ee;color:#182923;font:16px/1.5 system-ui,sans-serif}}
header {{background:#102c24;color:#f3f8f4;padding:2.5rem max(5vw,1rem)}}
h1 {{font-size:clamp(1.75rem,4vw,3.1rem);line-height:1.08;margin:0 0 1rem}}
h2 {{font-size:1.25rem;margin:.25rem 0}}
header p {{margin:.3rem 0;color:#d4e5db}}
main {{max-width:1100px;margin:auto;padding:1.5rem max(4vw,1rem)}}
section {{display:grid;grid-template-columns:repeat(auto-fit,minmax(230px,1fr));gap:1rem}}
article {{background:white;border:1px solid #c9d7ce;border-radius:10px;padding:1rem}}
article p {{margin:.55rem 0}}
img {{display:block;width:100%;height:auto;border-radius:5px}}
a {{color:#005e50}}
.note {{color:#41554b;margin-top:1.5rem}}
</style></head><body><header>
<h1>Warehouse inspection findings</h1><p>{mission}</p>{demo_note}{traffic_note}{touchdown}
</header><main>{map_image}<section>{"".join(cards)}</section>
<p class="note">Simulation run. Candidate findings require inspector review.
Coordinates use the launch-pad survey and PX4 estimates. The camera evaluates the central
region of each panel. Orange marks the model mask and gold marks a separate rust-color candidate.</p>
<a href="ml_findings.json">Download the structured report</a>
{attribution}</main></body></html>"""
    (root / "inspection-report.html").write_text(page)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    root = parser.parse_args().recording
    scene = json.loads((root / "inspection_scene.json").read_text())
    calibration = json.loads((root / "camera_info.json").read_text())
    intrinsics = np.asarray(calibration["intrinsics"]["k"]).reshape(3, 3)
    distortion = np.asarray(calibration["distortion"]["k"])
    frames = {int(path.stem): path for path in (root / "frames").glob("*.jpg")}
    poses = {}
    with (root / "pose.jsonl").open() as stream:
        for line in stream:
            row = json.loads(line)
            sample = {pose["name"]: pose for pose in row["poses"]}
            if scene["model"] in sample and "camera_link" in sample:
                poses[row["sim_ns"]] = sample
    if not frames or not poses:
        raise SystemExit("Recording is missing frames or ground-truth poses")
    results, phases = {}, set()
    first_alert_ns = takeoff_ns = None
    with (root / "flight.log").open() as stream:
        for line in stream:
            if line.startswith("{"):
                event = json.loads(line)
                if event.get("event") == "inspection_result":
                    results[event["panel_id"]] = event
                if event.get("event") == "takeoff":
                    takeoff_ns = event["sim_ns"]
                if event.get("event") == "rust_candidate" and first_alert_ns is None:
                    first_alert_ns = event["sim_ns"]
                phases.add(event.get("event"))
    model = inspection_model(scene)
    report = {"mission_completed": {"visual_handoff", "landed_and_disarmed"} <= phases,
              "segmentation_model": model.metadata["architecture"],
              "measurement_frame": "warehouse_ENU_m",
              "localization": "PX4 estimate aligned to surveyed launch pad",
              "panels": []}
    if first_alert_ns is not None and takeoff_ns is not None:
        report["first_alert_after_takeoff_command_sim_s"] = round((first_alert_ns - takeoff_ns) / 1e9, 2)
    report["environment"] = scene.get("environment", "warehouse")
    traffic_file = root / "traffic-evaluation.json"
    if traffic_file.exists():
        report["traffic_evaluation"] = json.loads(traffic_file.read_text())
    score_file = root / "landing-score.json"
    if score_file.exists():
        report["landing_score"] = json.loads(score_file.read_text())
    for panel in scene["panels"]:
        panel_id = panel["id"]
        finding = {"panel_id": panel_id, "status": "not_inspected"}
        if "asset" in panel:
            finding.update(asset=panel["asset"], zone=panel["zone"])
        if "cargo" in panel:
            finding.update(cargo=panel["cargo"], section=panel["section"], section_count=panel["section_count"])
        result = results.get(panel_id)
        if result:
            followup, survey = result["confirmation"], result["survey"]
            finding["status"] = ("repeat_detection_review_required" if followup else
                                 "suspected_review_required" if survey else "no_candidate")
            if followup or survey:
                finding.update(evidence(root, panel, followup or survey, frames, poses,
                                        scene, intrinsics, distortion, model))
        report["panels"].append(finding)
        print(panel_id, finding["status"], finding.get("location_enu_m", ""))
    if scene.get("target_type") == "freight_container":
        report["containers"] = container_summaries(report["panels"])
    if scene.get("target_type") == "liquid_tank":
        report["tanks"] = container_summaries(report["panels"])
    if "yard_size_m" in scene:
        write_yard_map(root, scene, report["panels"], poses)
        report["inspection_map"] = "inspection-map.png"
    (root / "ml_findings.json").write_text(json.dumps(report, indent=2) + "\n")
    write_review_page(root, report)
    if not report["mission_completed"]:
        raise SystemExit("Report generated for an incomplete mission")


if __name__ == "__main__":
    main()
