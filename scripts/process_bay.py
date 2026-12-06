"""Gazebo geometry for a steel process-equipment service bay, in meters ENU."""
import math
from pathlib import Path
from xml.etree import ElementTree as ET

from carrier_routes import CARRIERS

import cv2
import numpy as np


STEEL = "0.23 0.29 0.30 1"
GALV = "0.55 0.58 0.56 1"
TEAL = "0.17 0.31 0.32 1"
DARK = "0.09 0.12 0.13 1"
YELLOW = "0.83 0.56 0.11 1"
PI2 = math.pi / 2


def link_at(world, name, x=0, y=0):
    model = ET.SubElement(world, "model", name=name)
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{x} {y} 0 0 0 0"
    return ET.SubElement(model, "link", name="assembly")


def part(link, name, shape, dimensions, xyz, color, rpy=(0, 0, 0), solid=False):
    visual = ET.SubElement(link, "visual", name=name)
    pose = " ".join(map(str, (*xyz, *rpy)))
    for item in [visual] + ([ET.SubElement(link, "collision", name=name+"_collision")] if solid else []):
        ET.SubElement(item, "pose").text = pose
        geometry = ET.SubElement(ET.SubElement(item, "geometry"), shape)
        if shape == "box":
            ET.SubElement(geometry, "size").text = " ".join(map(str, dimensions))
        elif shape == "cylinder":
            for field, value in zip(("radius", "length"), dimensions):
                ET.SubElement(geometry, field).text = str(value)
        elif shape == "sphere":
            ET.SubElement(geometry, "radius").text = str(dimensions[0])
    material = ET.SubElement(visual, "material")
    for field in ("ambient", "diffuse"):
        ET.SubElement(material, field).text = color
    return visual


def plate(link, name, xyz, title, detail):
    directory = Path(__file__).resolve().parents[1] / "logs/process-bay-materials"
    directory.mkdir(exist_ok=True)
    image = np.full((144, 512, 3), (201, 215, 215), np.uint8)
    cv2.rectangle(image, (4, 4), (506, 138), (50, 57, 51), 4)
    for y, text, scale in [(77, title, 1.75), (119, detail, 0.76)]:
        cv2.putText(image, text, (22, y), cv2.FONT_HERSHEY_DUPLEX, scale,
                    (35, 42, 37), 2, cv2.LINE_AA)
    path = directory / f"{name}.png"
    if not cv2.imwrite(str(path), image):
        raise OSError(path)
    v = ET.SubElement(link, "visual", name=name)
    ET.SubElement(v, "pose").text = " ".join(map(str, (*xyz, PI2, 0, -PI2)))
    plane = ET.SubElement(ET.SubElement(v, "geometry"), "plane")
    ET.SubElement(plane, "normal").text = "0 0 1"
    ET.SubElement(plane, "size").text = "1.02 0.287"
    metal = ET.SubElement(ET.SubElement(ET.SubElement(v, "material"), "pbr"), "metal")
    ET.SubElement(metal, "albedo_map").text = str(path)
    ET.SubElement(metal, "metalness").text = "0"


def build_bay(world, panels):
    bay = link_at(world, "process_service_gallery")
    def beam(name, size, pos, color=STEEL, solid=True):
        return part(bay, name, "box", size, pos, color, solid=solid)

    beam("yard_slab", (48, 40, .22), (-2, 0, -.12), "0.46 0.46 0.43 1")
    for j, y in enumerate((-19.7, 19.7)):
        beam(f"yard_kerb_{j}", (47.5, .25, .22), (-2, y, .11), GALV)
    beam("west_workshop", (3, 18, 4.8), (-21.5, 0, 2.4), TEAL)
    beam("west_workshop_roof", (3.6, 18.6, .16), (-21.5, 0, 4.85), GALV)
    for j, y in enumerate((-7, -2, 3, 7)):
        beam(f"shutter_{j}", (.07, 2.5, 3.2), (-19.97, y, 1.6), STEEL)
    for station in panels:
        ident = station["asset"]
        x, y, _ = station["center_enu_m"]
        angle = station["yaw_rad"]
        # Housing geometry uses the cover's local frame, with its face at x=2.55.
        model = ET.SubElement(world, "model", name=ident + "_skid")
        ET.SubElement(model, "static").text = "true"
        ET.SubElement(model, "pose").text = (
            f"{x-2.55*math.cos(angle)} {y-2.55*math.sin(angle)} 0 0 0 {angle}")
        skid = ET.SubElement(model, "link", name="filter")
        north = 0
        def skid_beam(name, size, pos, color=STEEL):
            return part(skid, name, "box", size, pos, color, solid=True)
        skid_beam(ident+"_housing", (2.3, 1.99, 2.8), (3.78, north, 2.35), TEAL)
        skid_beam(ident+"_skid", (2.65, 2.06, .24), (3.8, north, .15), DARK)
        for j, y in enumerate((north-.84, north+.84)):
            for k, x in enumerate((2.82, 4.67)):
                skid_beam(f"{ident}_leg{j}{k}", (.15, .15, .95), (x, y, .68))
        for j, z in enumerate((1.08, 1.91, 3.64)):
            skid_beam(f"{ident}_rim{j}", (2.38, 2.03, .07), (3.78, north, z), GALV)
        plate(skid, ident, (2.60, north, 1.62), ident, "FILTER ACCESS")
        for j, y in enumerate((north-.82, north+.82)):
            for k, z in enumerate((2.08, 2.75, 3.42)):
                part(skid, f"{ident}_stud{j}{k}", "cylinder", (.035,.028),
                     (2.497,y,z), GALV, (0,PI2,0))
        part(skid, ident+"_branch", "cylinder", (.17, 1.26),
             (4.2,north,4.37), GALV, solid=True)
        part(skid, ident+"_flange", "cylinder", (.24,.085), (4.2,north,3.92), STEEL)

    for j, (x, z, radius, color) in enumerate(((4.2,5,.24,GALV),(4.94,5,.18,TEAL),
                                               (5.55,5,.13,GALV))):
        part(bay, f"header{j}", "cylinder", (radius,20), (x,0,z), color, (PI2,0,0), True)
        for k, y in enumerate((-8,-4,0,4,8)):
            part(bay, f"coupling{j}_{k}", "cylinder", (radius+.045,.105),
                 (x,y,z), STEEL, (PI2,0,0))
    for j,y in enumerate((-9,-6,6,9)):
        for k,x in enumerate((3.7,5.95)):
            beam(f"column{j}_{k}", (.16,.2,4.65), (x,y,2.33))
            beam(f"foot{j}_{k}", (.45,.45,.12), (x,y,.06), GALV)
        beam(f"gantry{j}", (2.6,.24,.23), (4.82,y,4.66))
    for j,y in enumerate((-6.6,0,6.6)):
        vessel = link_at(world, f"receiver_{j+1}", 8.3,y)
        part(vessel, "foundation", "cylinder", (1.72,.34), (0,0,.17), GALV, solid=True)
        part(vessel, "shell", "cylinder", (1.46,5.3), (0,0,3), GALV, solid=True)
        part(vessel, "head", "sphere", (1.46,), (0,0,5.60), GALV, solid=True)
        for k,z in enumerate((.55,2.2,3.85,5.6)):
            part(vessel, f"weld_{k}", "cylinder", (1.478,.055), (0,0,z), STEEL)
        for k,yoff in enumerate((-.22,.22)):
            part(vessel,f"ladder_rail{k}", "cylinder", (.032,5.9), (-1.62,yoff,3.1), YELLOW)
        for k in range(18):
            part(vessel, f"rung{k}", "cylinder", (.022,.44), (-1.62,0,.48+.31*k),
                 GALV,(PI2,0,0))
    for j,x in enumerate((-3.5,1.96)):
        beam(f"aisle_line{j}", (.065,18,.004), (x,0,.012), YELLOW, False)
    for j,y in enumerate((-9.1,9.1)):
        beam(f"curb{j}", (17,.22,.18), (3,y,.09), GALV)
    # Back wall and roof edge of the pump house behind the receivers.
    beam("pump_house", (4,23,7.4), (13,0,3.7), "0.35 0.41 0.42 1")
    beam("eaves", (4.6,23.5,.18), (13,0,7.48), STEEL)
    for j in range(47):
        beam(f"cladding{j}", (.055,.055,7.3), (10.98,-11.45+j*.49,3.7), GALV, False)


def traffic_equipment(world):
    for name, x, y, width, depth, count in (
        *((route.name, *route.xy(0), .75, .65, 4) for route in CARRIERS),
        ("stacked_pallet",-2.85,3.4,.85,.75,4),
        ("aisle_endcap",-2.8,.2,.65,2,4),
    ):
        link = link_at(world,name,x,y)
        moving = any(route.name == name for route in CARRIERS)
        part(link,"chassis","box",(width+.12,depth+.1,.22),(0,0,.25),
             YELLOW if moving else STEEL,solid=True)
        for j in range(count):
            z=.4+j*.78
            part(link,f"bin{j}","box",(width,depth,.73),(0,0,z+.365),
                 "0.42 0.46 0.43 1" if moving else TEAL,solid=True)
            part(link,f"rolled_lip{j}","box",(width+.035,depth+.035,.06),
                 (0,0,z+.71),GALV)
            for k,side in enumerate((-.28,.28)):
                part(link,f"rib{j}_{k}","box",(width+.016,.038,.68),
                     (0,side*depth,z+.36),STEEL)
        for j,xoff in enumerate((-.32,.32)):
            for k,yoff in enumerate((-.21,.21)):
                if moving:
                    part(link,f"wheel{j}_{k}","cylinder",(.13,.10),
                         (xoff,yoff,.13),DARK,(PI2,0,0),True)
                else:
                    part(link,f"foot{j}_{k}","box",(.1,.14,.15),(xoff,yoff,.075),DARK,solid=True)
