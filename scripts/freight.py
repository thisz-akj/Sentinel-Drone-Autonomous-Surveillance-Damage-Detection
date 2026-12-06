"""Populate the production hall with loaded ISO containers and survey their aisle faces."""
from dataclasses import dataclass
import math
from pathlib import Path

import cv2
import numpy as np


@dataclass(frozen=True)
class Container:
    asset: str
    feet: int
    east: float
    north: float
    yaw: float
    side: int
    cargo: str
    zone: str
    paint_bgr: tuple
    rust_offset: float | None

    @property
    def length(self):
        return 6.06 if self.feet == 20 else 12.19

    def xy(self, x, y):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return [self.east + c*x - s*y, self.north + s*x + c*y]


LOADS = (
    Container("CT-101",20,-13,9,0,-1,"Motor spares","North receiving",(137,126,94),None),
    Container("CT-102",40,-10,-9,0,1,"Valve assemblies","South receiving",(143,134,114),-2.9),
    Container("CT-103",20,6,-9,0,1,"Pump seals","South dispatch",(111,125,98),None),
    Container("CT-104",20,17,0,math.pi/2,1,"Bearing kits","East dispatch",(152,142,120),0.0),
    Container("CT-105",40,7.5,9,0,-1,"Machined fittings","North storage",(150,140,115),3.0),
    Container("CT-106",20,-4.6,9,0,-1,"Control modules","North storage",(134,113,85),None),
)


def survey_stations():
    stations = []
    for load in LOADS:
        count = 3 if load.feet == 20 else 6
        pitch = load.length / count
        offsets = (np.arange(count) + .5)*pitch - load.length/2
        if load.asset in ("CT-105", "CT-106"):
            offsets = offsets[::-1]
        heading = load.yaw - load.side*math.pi/2
        for i, offset in enumerate(offsets, 1):
            face = [*load.xy(offset, load.side*1.20), 1.38]
            stations.append({
                "id": f"{load.asset}_{i:02}", "asset": load.asset, "zone": load.zone,
                "cargo": load.cargo, "section": i, "section_count": count,
                "surface": "corrugated container side", "yaw_rad": heading,
                "center_enu_m": face, "face_center_enu_m": face,
                "view_xy_m": load.xy(offset, load.side*4.25), "body_height_enu_m": 1.52,
            })
    return stations


def finish_texture(load, materials, out, physical_height=2.59):
    height = 540
    width = round(height * load.length / physical_height)
    rng = np.random.default_rng(int(load.asset[-3:]))
    noise = cv2.resize(rng.normal(0, 4, (36, width//12)).astype('float32'), (width,height))
    noise += rng.normal(0, 1.5, (height,width)).astype('float32')
    color = np.clip(np.array(load.paint_bgr)[None,None,:] + noise[:,:,None], 0,255)
    if load.rust_offset is not None:
        # Feather a photographed weathered steel region directly into the paint UVs.
        photo = cv2.imread(str(materials / "PaintedMetal015_1K-JPG_Color.jpg"))
        if photo is None:
            raise FileNotFoundError("Missing PaintedMetal015 inspection material")
        hsv = cv2.cvtColor(photo, cv2.COLOR_BGR2HSV)
        rust = cv2.inRange(hsv, (1,65,12), (28,255,225))
        side = 400
        density = cv2.boxFilter(rust.astype('float32'), -1, (side,side))
        interior = density[side//2:-side//2,side//2:-side//2]
        y,x = np.unravel_index(np.argmax(interior), interior.shape)
        crop = photo[y:y+side,x:x+side]
        # Preserve corrosion colour and texture, and let intact areas retain their paint.
        mask = rust[y:y+side,x:x+side].astype('float32')/255
        yy,xx = np.mgrid[-1:1:complex(side),-1:1:complex(side)]
        mask *= np.clip((1 - xx**2 - yy**2)*5,0,1)
        extent = round(height*2.05/physical_height)
        crop = cv2.resize(crop,(extent,extent))
        alpha = cv2.resize(mask,(extent,extent))[:,:,None]
        left = round(width*(.5 + load.rust_offset/load.length))-extent//2
        top = (height-extent)//2
        roi = color[top:top+extent,left:left+extent]
        roi[:] = roi*(1-alpha) + crop*alpha
    color = color.astype('uint8')
    cv2.putText(color, load.asset, (44, 62), cv2.FONT_HERSHEY_DUPLEX,
                1.55, (216, 222, 218), 3, cv2.LINE_AA)
    if not cv2.imwrite(str(out),color):
        raise OSError(out)


def finish_mesh(load, assets, materials):
    name = f"freight{load.feet}"
    source = (assets / f"{name}.obj").read_text().splitlines()
    vertices = np.array([[float(v) for v in line.split()[1:]] for line in source if line.startswith("v ")])
    uv_count = sum(line.startswith("vt ") for line in source)
    # Re-map only the outer corrugated wall triangles. Doors, inner lining, frame,
    # floor and corner castings retain the original authored geometry and materials.
    extra_uv = [f"vt {x/load.length+.5:.7f} {z/2.59:.7f}" for x,_,z in vertices]
    # OBJ indices are absolute. Append new coordinates after all original vt records
    # and emit faces afterwards, so readers can resolve the remapped indices.
    attributes = [s for s in source if s.startswith(("v ","vt ","vn "))]
    normals = [line for line in source if line.startswith("vn ")]
    back_normals = ["vn " + " ".join(f"{-float(v):.7f}" for v in line.split()[1:]) for line in normals]
    faces = []
    group = material = active = ""
    for line in source:
        if line.startswith("g "):
            group = line[2:]
        elif line.startswith("usemtl "):
            material = line[7:]
        elif line.startswith("f "):
            fields = [f.split("/") for f in line.split()[1:]]
            idx = [int(f[0])-1 for f in fields]
            tri = vertices[idx]
            wall = (group == f"container_{load.feet}_mesh" and
                    np.min(tri[:,1]*load.side) > 1.10 and np.ptp(tri[:,2]) > .15)
            selected = "exterior" if wall else material
            if selected != active:
                faces.append("usemtl " + selected)
                active = selected
            if wall:
                for f,i in zip(fields,idx):
                    f[1] = str(uv_count+i+1)
                line = "f " + " ".join("/".join(f) for f in fields)
            faces.append(line)
            # The source glTF explicitly uses double-sided materials. Ogre culls
            # back faces of OBJ materials, so supply the other winding and normal.
            backs = [f"{v}/{uv}/{int(n)+len(normals)}" for v,uv,n in reversed(fields)]
            faces.append("f " + " ".join(backs))
    if "usemtl exterior" not in faces:
        raise ValueError(f"No corrugated wall triangles found for {load.asset}")
    finish_texture(load,materials,assets / f"{load.asset}.jpg")
    (assets / f"{load.asset}.mtl").write_text((assets / f"{name}.mtl").read_text() +
        f"\nnewmtl exterior\nKa 1 1 1\nKd 1 1 1\nmap_Kd {load.asset}.jpg\n")
    mesh = assets / f"{load.asset}.obj"
    mesh.write_text("\n".join([f"mtllib {load.asset}.mtl", *attributes, *extra_uv, *back_normals, *faces])+"\n")
    return mesh


def populate(world, assets, materials, add_mesh):
    for load in LOADS:
        mesh = finish_mesh(load,assets,materials)
        add_mesh(world,load.asset,mesh,load.east,load.north,yaw=load.yaw)
        for i, offset in enumerate(np.arange(-load.length/2+.85, load.length/2-.65, 1.65)):
            x,y = load.xy(offset,0)
            add_mesh(world,f"{load.asset}_pallet_{i+1}",assets/"cargo.obj",x,y,z=.19,yaw=load.yaw)
