#!/usr/bin/env python3
"""Generate a larger dock airframe from the pinned Gazebo model files."""

from pathlib import Path
from shutil import copyfile
from xml.etree import ElementTree as ET


ROOT = Path(__file__).resolve().parents[1]
SOURCE = ROOT / "external/PX4-Autopilot/Tools/simulation/gz/models"
OUTPUT = ROOT / "logs/dock-models"
SCALE = 1.5


def multiply(element, factor):
    element.text = " ".join(f"{float(value) * factor:.12g}"
                            for value in element.text.split())


def generate_models(output):
    for name in ("x500_base", "x500", "mono_cam", "x500_mono_cam_down"):
        original = SOURCE / name
        destination = output / name
        destination.mkdir(parents=True, exist_ok=True)
        copyfile(original / "model.config", destination / "model.config")
        for asset in ("meshes", "materials"):
            if (original / asset).is_dir() and not (destination / asset).is_symlink():
                (destination / asset).symlink_to(original / asset, target_is_directory=True)

        tree = ET.parse(original / "model.sdf")
        for pose in tree.iter("pose"):
            values = pose.text.split()
            pose.text = " ".join(
                [f"{float(value) * SCALE:.12g}" for value in values[:3]] + values[3:]
            )
        for geometry in tree.iter("geometry"):
            for shape in geometry:
                for dimension in shape:
                    if dimension.tag in {"size", "radius", "length", "scale"}:
                        multiply(dimension, SCALE)
        for inertia in tree.iter("inertia"):
            for component in inertia:
                multiply(component, SCALE ** 2)
        for moment in tree.iter("momentConstant"):
            multiply(moment, SCALE)
        for include in tree.iter("include"):
            uri = include.find("uri")
            uri.text = str(output / uri.text.removeprefix("model://") / "model.sdf")

        ET.indent(tree)
        tree.write(destination / "model.sdf", encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    generate_models(OUTPUT)
