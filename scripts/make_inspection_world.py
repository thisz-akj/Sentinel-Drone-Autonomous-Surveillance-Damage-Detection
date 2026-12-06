#!/usr/bin/env python3
"""Build the process yard, surveyed inspection stations and PX4 camera model."""

from copy import deepcopy
import json
import math
import os
from pathlib import Path
from xml.etree import ElementTree as ET

from make_dock_world import DEFAULT_WORLD, ROOT, add_launch_pad
from make_large_x500 import generate_models
from carrier_routes import CARRIERS
from liquid_tanks import FIXED, TRANSIT_HEIGHT_M, populate, survey_stations



MATERIALS = ROOT / "external/inspection-materials"
MODELS = ROOT / "logs/inspection-models"
MODEL_NAME = "x500_inspection_0"
WORLD = "warehouse_inspection"
PAD_HEIGHT = 0.10
SPAWN = [-17.0, 0.0, PAD_HEIGHT]
def save(tree, path):
    ET.indent(tree)
    tree.write(path, encoding="utf-8", xml_declaration=True)


def box(link, name, size, pose, color):
    collision = ET.SubElement(link, "collision", name=name)
    visual = ET.SubElement(link, "visual", name=name + "_visual")
    for element in (collision, visual):
        ET.SubElement(element, "pose").text = pose
        shape = ET.SubElement(ET.SubElement(element, "geometry"), "box")
        ET.SubElement(shape, "size").text = size
    material = ET.SubElement(visual, "material")
    for property_name in ("ambient", "diffuse"):
        ET.SubElement(material, property_name).text = color


def build_camera_model(traffic=False):
    generate_models(MODELS)
    aircraft = MODELS / "x500_mono_cam_down/model.sdf"
    tree = ET.parse(aircraft)
    camera_mount = tree.getroot().find("model/include[name='mono_cam']/pose")
    camera_mount.text = "0.56 0 0.39 0 0 0"
    tree.getroot().find("model/joint/pose").text = "0 0 0 0 0 0"
    save(tree, aircraft)
    camera = MODELS / "mono_cam/model.sdf"
    tree = ET.parse(camera)
    sensor = tree.getroot().find("model/link/sensor")
    dock_sensor = deepcopy(sensor)
    dock_sensor.set("name", "dock_imager")
    dock_sensor.find("pose").text = "0 0 -0.21 0 1.5707 0"
    dock_sensor.find("update_rate").text = "30" if os.environ.get("INSPECTION_RECORDING") == "1" else "12"
    dock_sensor.find("camera/image/width").text = "800"
    dock_sensor.find("camera/image/height").text = "600"
    dock_sensor.find("visualize").text = "false"
    base = MODELS / "x500_base/model.sdf"
    base_tree = ET.parse(base)
    base_tree.getroot().find("model/link[@name='base_link']").append(dock_sensor)
    if os.environ.get("INSPECTION_RECORDING") == "1":
        chase = deepcopy(sensor)
        chase.set("name", "follow_imager")
        chase.find("pose").text = "-4 -4 2.8 0 0.44 0.785398"
        chase.find("update_rate").text = "30"
        chase.find("camera/image/width").text = "1280"
        chase.find("camera/image/height").text = "720"
        chase.find("camera/horizontal_fov").text = "1.4"
        ET.SubElement(chase, "topic").text = "/warehouse_inspection/follow/image"
        base_tree.getroot().find("model/link[@name='base_link']").append(chase)
    if traffic:
        lidar = ET.fromstring("""<sensor name="aisle_scan" type="gpu_lidar">
          <pose>0 0 0.56 0 0 0</pose><topic>/warehouse_inspection/lidar</topic>
          <update_rate>12</update_rate><always_on>true</always_on>
          <lidar><scan><horizontal><samples>180</samples><resolution>1</resolution>
          <min_angle>-3.14159</min_angle><max_angle>3.14159</max_angle>
          </horizontal><vertical><samples>5</samples><resolution>1</resolution>
          <min_angle>-0.35</min_angle><max_angle>0.15</max_angle></vertical>
          </scan><range><min>0.12</min><max>8</max><resolution>0.01</resolution>
          </range></lidar></sensor>""")
        base_tree.getroot().find("model/link[@name='base_link']").append(lidar)
    save(base_tree, base)
    for field, value in (
        ("camera/horizontal_fov", "1.40"), ("camera/image/width", "640"),
        ("camera/image/height", "480"), ("update_rate", "12"), ("visualize", "false"),
    ):
        sensor.find(field).text = ("30" if field == "update_rate" and os.environ.get("INSPECTION_RECORDING") == "1" else value)
    save(tree, camera)
    return aircraft


def add_mesh(world, name, path, east, north, z=0, yaw=0):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{east} {north} {z} 0 0 {yaw}"
    link = ET.SubElement(model, "link", name="body")
    for kind in ("visual", "collision"):
        obj = ET.SubElement(link, kind, name=name + "_" + kind)
        mesh = ET.SubElement(ET.SubElement(obj, "geometry"), "mesh")
        ET.SubElement(mesh, "uri").text = str(path)


def main():
    assets = ROOT / "external/factory-hall"
    if not (assets / "hall.obj").is_file() or not (assets / "forklift.obj").is_file():
        raise SystemExit("Run bash scripts/setup_factory_hall.sh to download and convert the 3D models")
    tree = ET.parse(DEFAULT_WORLD)
    world = tree.getroot().find("world")
    world.set("name", WORLD)
    world.remove(world.find("model[@name='ground_plane']"))
    world.find("scene/ambient").text = "0.68 0.68 0.68 1"
    world.find("scene/shadows").text = "false"
    add_mesh(world, "production_hall", assets / "hall.obj", 0, 0)
    for mesh in world.findall("model[@name='production_hall']/link/*/geometry/mesh"):
        ET.SubElement(mesh, "scale").text = "1.2 1.4 1"
    for i, x in enumerate((-15, 0, 15)):
        lamp = ET.SubElement(world, "light", name=f"hall_fill_{i}", type="point")
        ET.SubElement(lamp, "pose").text = f"{x} 0 7 0 0 0"
        ET.SubElement(lamp, "diffuse").text = "0.55 0.54 0.52 1"
        attenuation = ET.SubElement(lamp, "attenuation")
        for key, value in (("range", "22"), ("constant", "1"), ("linear", "0.09"), ("quadratic", "0.012")):
            ET.SubElement(attenuation, key).text = value
    traffic = os.environ.get("INSPECTION_TRAFFIC") == "1"
    panels = survey_stations(SPAWN[:2])
    demo_tanks = int(os.environ.get("INSPECTION_DEMO_TANKS", "0"))
    if demo_tanks:
        assets_in_order = list(dict.fromkeys(p["asset"] for p in panels))[:demo_tanks]
        panels = [p for p in panels if p["asset"] in assets_in_order and p["section"] <= 2]
        for panel in panels:
            if panel["section"] == 2:
                first = next(p for p in panels if p["asset"] == panel["asset"])
                panel["exit_xy_m"] = [first["view_xy_m"]]
                panel["exit_yaw_rad"] = first["yaw_rad"]
    final_entry = panels[-1]["exit_xy_m"][-1]
    if traffic:
        for route in CARRIERS:
            add_mesh(world, route.name, assets / "forklift.obj", *route.xy(0), yaw=route.yaw)

    populate(world, assets, MATERIALS, add_mesh)
    pad = add_launch_pad(world, SPAWN[0], SPAWN[1], PAD_HEIGHT)
    box(pad, "platform", "1.42 1.42 0.08", "0 0 -0.04 0 0 0", "0.95 0.62 0.04 1")
    drone = ET.SubElement(world, "include")
    ET.SubElement(drone, "uri").text = str(build_camera_model(traffic))
    ET.SubElement(drone, "name").text = MODEL_NAME
    ET.SubElement(drone, "pose").text = " ".join(map(str, [*SPAWN, 0, 0, 0]))
    output = ROOT / "logs/warehouse_inspection.sdf"
    save(tree, output)
    manifest = {"environment": "steel_production_hall", "world": WORLD, "model": MODEL_NAME, "spawn_enu_m": SPAWN,
                "moving_obstacles": [r.name for r in CARRIERS] if traffic else [],
                "traffic": traffic, "pad_enu_m": [*SPAWN[:2], PAD_HEIGHT],
                "yard_size_m": [48, 27], "yard_center_xy_m": [-3, 0],
                "carrier_yaw_rad": {r.name: r.yaw for r in CARRIERS},
                "carrier_bounds": json.loads((assets / "forklift-bounds.json").read_text()),
                "return_via_xy_m": [[*final_entry, TRANSIT_HEIGHT_M],
                                    [final_entry[0], 0.0, TRANSIT_HEIGHT_M],
                                    [*SPAWN[:2], TRANSIT_HEIGHT_M]],
                "route_type": "full_tank_orbits", "hall_scale": [1.2, 1.4, 1],
                "fixed_obstacles": [{"name": name, "xy_m": [x,y], "radius_m": r, "height_m": h} for name,x,y,r,h in FIXED],
                "target_type": "liquid_tank", "panel_size_m": [2.45, 2.10], "panels": panels}
    if os.environ.get("INSPECTION_ML") == "1":
        model_dir = Path(os.environ["INSPECTION_MODEL_DIR"]).resolve()
        manifest["segmentation_model_dir"] = str(
            model_dir.relative_to(ROOT) if model_dir.is_relative_to(ROOT) else model_dir
        )
    output.with_suffix(".json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(output)


if __name__ == "__main__":
    main()
