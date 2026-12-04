"""Export the assembled compact foot and the four-foot neutral reference in millimetres."""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import BRepPrimAPI_MakeSphere
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from PIL import Image, ImageDraw, ImageFont

BASE = Path(__file__).resolve().parents[1]
OUT = BASE / "original"
sys.path.insert(0, str(BASE / "cad"))
import design as cad


def triangles(shape):
    BRepMesh_IncrementalMesh(shape, .035, False, .12, True)
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    result = []
    while ex.More():
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(TopoDS.Face_s(ex.Current()), location)
        if mesh is not None and mesh.NbTriangles():
            nodes = np.array([mesh.Node(i).Transformed(location.Transformation()).Coord()
                              for i in range(1, mesh.NbNodes()+1)])
            ids = np.array([mesh.Triangle(i).Get() for i in range(1, mesh.NbTriangles()+1)])
            result.append(nodes[ids-1])
        ex.Next()
    return np.concatenate(result)


def draw_panel(draw, scene, view, rect):
    t = np.concatenate([m for m, c in scene])
    colors = np.concatenate([np.tile(c, (len(m), 1)) for m, c in scene])
    v = np.array(view, dtype=float)
    v /= np.linalg.norm(v)
    u = np.cross([0, 0, 1], v)
    u /= np.linalg.norm(u)
    p = t @ np.stack([u, -np.cross(v, u), v], axis=1)
    lo, hi = p[:, :, :2].min((0, 1)), p[:, :, :2].max((0, 1))
    x, y, w, h = rect
    scale = min(w / (hi[0]-lo[0]), h / (hi[1]-lo[1]))
    xy = (p[:, :, :2] - (lo+hi)/2) * scale + [x+w/2, y+h/2]
    normals = np.cross(p[:,1]-p[:,0], p[:,2]-p[:,0])
    normals /= np.maximum(np.linalg.norm(normals, axis=1)[:, None], 1e-12)
    shade = .55 + .45*np.abs(normals @ [-.35, -.50, .792])
    rgb = np.uint8(colors * shade[:,None])
    for i in np.argsort(p[:,:,2].mean(1)):
        draw.polygon(xy[i].reshape(-1).tolist(), fill=tuple(rgb[i]))


def main():
    src_names = ["oe_foot.step", "oe_square_clevis.step", "oe_retained_pins.step", "oe_upper_clearance.step"]
    head, fork, pins, upper = [cad.read(OUT / n) for n in src_names]
    distal = cad.group([head, fork, pins])
    ball = BRepPrimAPI_MakeSphere(25.75).Shape()
    bodies = [ball]
    frames = json.loads((BASE.parent / "solidworks/OriginalEnvelope/baseline.json").read_bytes())["neutral_link_to_base_transforms_mm"]
    for leg in range(1, 5):
        for level, shape in [("upper", upper), ("lower", distal)]:
            f = np.array(frames[f"leg_{leg}_{level}"])
            bodies.append(cad.pose(shape, f[:3,:3], f[:3,3]))
    proof = {"input_sha256": {n: hashlib.sha256((OUT/n).read_bytes()).hexdigest() for n in src_names}}
    for name, shape, solids in [("oe_retained_foot", distal, 60), ("oe_four_leg", cad.group(bodies), 245)]:
        file = OUT/(name+".step")
        cad.write(file, shape)
        restored = cad.read(file)
        count = len(cad.solids(restored))
        v, _ = cad.metrics(restored)
        dv = abs(v - cad.metrics(shape)[0])
        assert count == solids and dv < .001, (name, count, dv)
        proof[name] = {"solids": count, "volume_mm3": v, "volume_roundtrip_difference_mm3": dv,
                       "sha256": hashlib.sha256(file.read_bytes()).hexdigest()}
    (OUT/"exchange_check.json").write_text(json.dumps(proof, indent=2)+"\n", encoding="utf-8")

    # Colour by function. The back body can be recognized by its distinctive volume.
    mount_v = json.loads((OUT/"summary.json").read_bytes())["mount_volume_mm3"]
    end = [(triangles(s), (85,168,162) if abs(cad.metrics(s)[0]-mount_v)<.01 else (207,187,150))
           for s in cad.solids(head)]
    end.extend([(triangles(fork), (121,156,183)), (triangles(pins), (76,89,106))])
    tr_upper = triangles(upper)
    full = [(triangles(ball), (172,184,187))]
    for leg in range(1, 5):
        for level, items in [("upper", [(tr_upper, (130,152,163))]), ("lower", end)]:
            f = np.array(frames[f"leg_{leg}_{level}"])
            full.extend([(m@f[:3,:3].T + f[:3,3], c) for m, c in items])
    img = Image.new("RGB", (1500, 850), "#f8faf9")
    draw = ImageDraw.Draw(img)
    font = lambda n: ImageFont.truetype("C:/Windows/Fonts/msyh.ttc", n)
    draw.text((54,32),"紧凑足端与四足零位装配",font=font(42), fill="#213e47")
    draw_panel(draw, end + [(tr_upper-[0,0,20.60], (165,178,184))], [1.25,.83,.80], (70,145,600,515))
    draw_panel(draw, full, [1.30,-1.04,.70], (760,145,650,515))
    draw.text((70,688),"双销拨叉、开槽上段与收钩状态",font=font(24),fill="#203941")
    draw.text((765,688),"原机坐标系中的四个足端与机身参考球",font=font(24),fill="#203941")
    draw.line((54,753,1445,753),fill="#acc4c5",width=2)
    for x,c,title in [(65,"#55a8a2","一体背座与足台"),(455,"#799cb7","方孔拨叉"),(790,"#cfbb96","对接机构"),(1115,"#a5b2b8","上段与机身")]:
        draw.rectangle((x,789,x+20,809),fill=c)
        draw.text((x+30,780),title,font=font(22),fill="#203941")
    img.save(OUT/"assembly.png")


if __name__ == "__main__":
    main()
