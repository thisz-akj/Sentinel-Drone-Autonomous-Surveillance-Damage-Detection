#!/usr/bin/env python3
"""Generate the inspection dock world from the pinned PX4 default world."""

import math
import os
from pathlib import Path
from xml.etree import ElementTree as ET

import cv2

from make_large_x500 import OUTPUT as MODEL_DIRECTORY


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_WORLD = ROOT / "external/PX4-Autopilot/Tools/simulation/gz/worlds/default.sdf"
OUTPUT = ROOT / "logs/inspection_dock.sdf"


def tile(link, name, x, y, z, size, shade):
    visual = ET.SubElement(link, "visual", name=name)
    ET.SubElement(visual, "pose").text = f"{x} {y} {z} 0 0 0"
    plane = ET.SubElement(ET.SubElement(visual, "geometry"), "plane")
    ET.SubElement(plane, "normal").text = "0 0 1"
    ET.SubElement(plane, "size").text = f"{size} {size}"
    material = ET.SubElement(visual, "material")
    for property_name in ("ambient", "diffuse"):
        ET.SubElement(material, property_name).text = f"{shade} {shade} {shade} 1"


def add_launch_pad(world, x=0, y=0, z=0):
    dock = ET.SubElement(world, "model", name="apriltag_dock")
    ET.SubElement(dock, "static").text = "true"
    ET.SubElement(dock, "pose").text = f"{x} {y} {z} 0 0 0"
    link = ET.SubElement(dock, "link", name="pad")
    tile(link, "white_pad", 0, 0, 0.001, 1.2, 1)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw_marker = getattr(cv2.aruco, "generateImageMarker", None) or cv2.aruco.drawMarker
    marker = draw_marker(dictionary, 0, 8)
    cell = 0.90 / marker.shape[0]
    center = (marker.shape[0] - 1) / 2
    for row, col in zip(*((marker == 0).nonzero())):
        tile(link, f"black_{row}_{col}", (col - center) * cell,
             (center - row) * cell, 0.002, cell, 0)
    return link


def main():
    tree = ET.parse(DEFAULT_WORLD)
    world = tree.getroot().find("world")
    world.set("name", "inspection_dock")
    yaw_degrees = os.environ.get("DOCK_SPAWN_YAW_DEG")
    if yaw_degrees is not None:
        try:
            yaw = math.radians(float(yaw_degrees))
            position = [float(value) for value in
                        os.environ.get("PX4_GZ_MODEL_POSE", "0,0,0").split(",")]
        except ValueError as error:
            raise SystemExit("Expected numeric dock spawn coordinates and heading") from error
        if len(position) != 3 or not all(math.isfinite(value) for value in [*position, yaw]):
            raise SystemExit("Expected three finite dock spawn coordinates and a finite heading")
        drone = ET.SubElement(world, "include")
        ET.SubElement(drone, "uri").text = str(MODEL_DIRECTORY / "x500_mono_cam_down/model.sdf")
        ET.SubElement(drone, "name").text = "x500_mono_cam_down_0"
        ET.SubElement(drone, "pose").text = " ".join(map(str, [*position, 0, 0, yaw]))
    add_launch_pad(world)
    OUTPUT.parent.mkdir(exist_ok=True)
    ET.indent(tree)
    tree.write(OUTPUT, encoding="utf-8", xml_declaration=True)
    print(OUTPUT)


if __name__ == "__main__":
    main()
