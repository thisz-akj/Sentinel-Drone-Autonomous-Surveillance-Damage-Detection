"""Evaluate completed tank survey events against the authored simulated targets."""
import argparse
import json
import math
from pathlib import Path

from liquid_tanks import TANKS, BOTTOM, TOP


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    root = parser.parse_args().recording
    scene = json.loads((root / "inspection_scene.json").read_text())
    events = [json.loads(line) for line in (root / "flight.log").read_text().splitlines()
              if line.startswith("{")]
    results = {e["panel_id"]: e for e in events if e.get("event") == "inspection_result"}
    definitions = {tank.asset: tank for tank in TANKS}
    tanks = {}
    for panel in scene["panels"]:
        asset = panel["asset"]
        tank = definitions.get(asset)
        result = results.get(panel["id"])
        row = tanks.setdefault(asset, {"rust_target": tank.rust_offset is not None if tank else None,
                                      "stations": []})
        station = {"id": panel["id"], "completed": result is not None}
        if result is not None:
            observation = result.get("confirmation") or result.get("survey")
            station["detected"] = observation is not None
            if observation:
                east, north, up = observation["location_enu_m"]
                axis = panel["cylinder"]["axis_xy_m"]
                radius = panel["cylinder"]["radius_m"]
                station["shell_residual_m"] = round(abs(math.hypot(east-axis[0], north-axis[1])-radius), 3)
                if tank and tank.rust_offset is not None:
                    # The texture inserts a 2.05 m square, feathered rust region
                    # centered vertically and at the first survey bearing.
                    first = next(p for p in scene["panels"] if p["asset"] == asset)
                    bearing = first["yaw_rad"] + math.pi
                    angle = math.atan2(north-axis[1], east-axis[0])
                    arc = abs(math.atan2(math.sin(angle-bearing), math.cos(angle-bearing))*radius)
                    vertical = abs(up-(BOTTOM+TOP)/2)
                    station["inside_authored_patch_envelope"] = arc <= 1.025 and vertical <= 1.025
                    station["distance_to_patch_envelope_m"] = round(math.hypot(max(arc-1.025, 0), max(vertical-1.025, 0)), 3)
        row["stations"].append(station)
    completed = [s for row in tanks.values() for s in row["stations"] if s["completed"]]
    output = {
        "expected_stations": len(scene["panels"]), "completed_stations": len(completed),
        "returned": any(e.get("event") == "return_complete" for e in events),
        "completed_orbits": [e["asset"] for e in events if e.get("event") == "orbit_complete"],
        "landed_and_disarmed": any(e.get("event") == "landed_and_disarmed" for e in events),
        "false_alert_stations": sum(s.get("detected", False) for row in tanks.values() if row["rust_target"] is False for s in row["stations"]),
        "missed_rust_tanks": [asset for asset, row in tanks.items() if row["rust_target"] and all(s["completed"] for s in row["stations"]) and not any(s.get("detected", False) for s in row["stations"])],
        "tanks": tanks,
        "evaluation_scope": "Asset labels and authored patch envelopes. Pixel-level accuracy requires labeled masks. Shell residual uses the same mapped cylinder as the estimator.",
    }
    (root / "tank-evaluation.json").write_text(json.dumps(output, indent=2)+"\n")
    print(json.dumps({key: value for key, value in output.items() if key != "tanks"}, indent=2))


if __name__ == "__main__":
    main()
