"""Model atmospheric steel liquid tanks and the surveyed maintenance aisle."""
from dataclasses import dataclass
import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

from freight import finish_texture
from process_bay import part, STEEL, GALV, DARK, YELLOW, PI2


@dataclass(frozen=True)
class Tank:
    asset: str
    east: float
    north: float
    radius: float
    heading: int
    cargo: str
    zone: str
    fill: float
    paint_bgr: tuple
    rust_offset: float | None

    @property
    def length(self):
        return 2*math.pi*self.radius


TANKS = (
    Tank("TK-101",-14,8.8,2,90,"Rinse water","North-west bay",.72,(153,143,120),0),
    Tank("TK-103",-3,8.8,1.85,90,"Process water","North utility bay",.83,(132,144,112),None),
    Tank("TK-104",10,8.8,2.1,90,"Wash water","North-east bay",.64,(158,146,122),0),
    Tank("TK-105",13,-8.8,2,-90,"Chilled water","South-east bay",.49,(147,133,104),None),
    Tank("TK-107",3,-8.8,1.8,-90,"Fire reserve water","South utility bay",.61,(145,139,118),0),
    Tank("TK-106",-7,-8.8,1.9,-90,"Recovered water","South utility bay",.68,(138,145,132),None),
    Tank("TK-102",-17,-8.8,1.8,-90,"Water-based coolant","South-west bay",.56,(155,150,125),0),
)
# Pipework stays clear of every inspection orbit and the central aisle.
FIXED = (
    ("transfer_pipe_support",-25,10,.19,3.6),
    ("west_valve_stand",-25,-10,.23,3.7),
    ("north_pipe_support",20,10,.2,3.8),
    ("east_valve_stand",20,-10,.25,3.7),
)
ORBIT_STANDOFF_M = 2.5
TRANSIT_HEIGHT_M = 5.7

BOTTOM, TOP = .32, 4.36


def survey_stations(pad_xy):
    stations = []
    previous_entry = pad_xy
    for tank in TANKS:
        axis = np.array([tank.east, tank.north])
        orbit_radius = tank.radius + ORBIT_STANDOFF_M

        def view(bearing):
            angle = math.radians(bearing)
            return (axis-orbit_radius*np.array([math.cos(angle), math.sin(angle)])).tolist()

        for index in range(8):
            bearing = tank.heading + index*45
            angle = math.radians(bearing)
            normal = np.array([math.cos(angle), math.sin(angle)])
            face = [*(axis-tank.radius*normal), 2.48]
            station = {
                "id": f"{tank.asset}_{index+1:02}", "asset": tank.asset,
                "section": index+1, "section_count": 8,
                "cargo": tank.cargo, "zone": tank.zone,
                "surface": "painted steel tank shell", "yaw_rad": angle,
                "center_enu_m": face, "face_center_enu_m": face,
                "view_xy_m": view(bearing), "body_height_enu_m": 2.65,
                "rust_target": tank.rust_offset is not None,
                "cylinder": {"axis_xy_m": axis.tolist(), "radius_m": tank.radius,
                             "z_min_m": BOTTOM, "z_max_m": TOP},
            }
            if index == 0:
                entry = station["view_xy_m"]
                station["via_xy_m"] = [
                    [*previous_entry, TRANSIT_HEIGHT_M],
                    [previous_entry[0], 0.0, TRANSIT_HEIGHT_M],
                    [tank.east, 0.0, TRANSIT_HEIGHT_M],
                    [*entry, TRANSIT_HEIGHT_M],
                ]
            else:
                station["via_xy_m"] = [view(bearing-22.5)]
            if index == 7:
                station["exit_xy_m"] = [view(tank.heading+337.5), view(tank.heading)]
                station["exit_yaw_rad"] = math.radians(tank.heading)
            stations.append(station)
        previous_entry = view(tank.heading)
    return stations


def shell_mesh(tank, assets, materials):
    r = tank.radius
    theta0 = math.radians(tank.heading)
    tex = assets / (tank.asset+".jpg")
    finish_texture(tank, materials, tex, physical_height=TOP-BOTTOM)
    # Wrap U=0.5 around the first inspection bearing; close the UV seam at the rear.
    obj = [f"mtllib {tank.asset}.mtl","usemtl tank_paint"]
    segments = 96
    for i in range(segments+1):
        theta = theta0 + 2*math.pi*i/segments
        cx, cy = math.cos(theta), math.sin(theta)
        for h,v in ((BOTTOM,0),(TOP,1)):
            obj.extend((f"v {r*cx:.6f} {r*cy:.6f} {h}",
                        f"vt {i/segments:.7f} {v}",f"vn {cx:.7f} {cy:.7f} 0"))
    for i in range(segments):
        a=2*i+1
        for tri in ((a,a+2,a+1),(a+1,a+2,a+3)):
            obj.append("f "+" ".join(f"{j}/{j}/{j}" for j in tri))
    path=assets/(tank.asset+".obj")
    path.write_text("\n".join(obj)+"\n")
    (assets/(tank.asset+".mtl")).write_text(
        f"newmtl tank_paint\nKa 1 1 1\nKd 1 1 1\nKs .15 .15 .15\nmap_Kd {tex.name}\n")
    return path


def populate(world, assets, materials, add_mesh):
    for tank in TANKS:
        add_mesh(world,tank.asset,shell_mesh(tank,assets,materials),tank.east,tank.north)
        link=world.find(f"model[@name='{tank.asset}']/link")
        r=tank.radius
        def cyl(name,radius,length,pos,color,rot=(0,0,0),solid=False):
            return part(link,name,"cylinder",(radius,length),pos,color,rot,solid)
        cyl("foundation",r+.18,.30,(0,0,.15),GALV,solid=True)
        cyl("bottom_ring",r+.035,.1,(0,0,BOTTOM),STEEL,solid=True)
        cyl("roof",r+.015,.12,(0,0,TOP+.04),GALV,solid=True)
        cyl("manway",.48,.12,(.45,0,TOP+.15),STEEL,solid=True)
        cyl("vent",.11,.48,(-.5,0,TOP+.28),GALV,solid=True)
        cyl("vent_cap",.19,.05,(-.5,0,TOP+.52),DARK)
        # The sight glass and scale sit beside the inspected sector and show fill level.
        a=math.radians(tank.heading)+2.12
        x,y=(r+.10)*math.cos(a),(r+.10)*math.sin(a)
        cyl("level_gauge",.09,3.3,(x,y,2.05),GALV)
        x,y=(r+.17)*math.cos(a),(r+.17)*math.sin(a)
        cyl("liquid_column",.06,3.15*tank.fill,(x,y,.48+1.575*tank.fill),"0.04 0.43 0.53 1")
        for i in range(6):
            cyl(f"scale_{i}",.094,.025,(x,y,.48+.63*i),DARK)
        cyl("outlet",.15,.64,(0,r+.22,.62),GALV,(PI2,0,0),True)
        cyl("flange",.23,.08,(0,r+.55,.62),STEEL,(PI2,0,0),True)
        cyl("valve_stem",.035,.35,(0,r+.38,.86),STEEL)
        cyl("valve_handle",.14,.035,(0,r+.38,1.04),"0.59 0.11 0.06 1")
    for name,x,y,r,h in FIXED:
        model=ET.SubElement(world,"model",name=name)
        ET.SubElement(model,"static").text="true"
        ET.SubElement(model,"pose").text=f"{x} {y} 0 0 0 0"
        link=ET.SubElement(model,"link",name="pipework")
        part(link,"base","box",(.68,.68,.13),(0,0,.065),GALV,solid=True)
        part(link,"upright","cylinder",(r,h),(0,0,h/2),STEEL,solid=True)
        for i,z in enumerate((.35,1.,2.8,h-.10)):
            part(link,f"collar_{i}","cylinder",(r+.045,.11),(0,0,z),YELLOW)
        part(link,"elbow","cylinder",(r,.68),(.26,0,h-.2),GALV,(0,PI2,0),True)
