from n20run import *
import json, math
from OCP.BRepPrimAPI import BRepPrimAPI_MakePrism
from OCP.gp import gp_Vec
from OCP.BRepAlgoAPI import BRepAlgoAPI_Fuse
from OCP.GeomAbs import GeomAbs_Plane

new = solids(d / "bench_N20.step")[-5:]
shaft = new[3]


# Uniform-section drive components translated axially. Sweep their leading/trailing planar faces.
def swept(s, delta):
    end = place(s, np.eye(3), delta)
    shape = s
    e = TopExp_Explorer(s, TopAbs_FACE)
    while e.More():
        f = TopoDS.Face_s(e.Current())
        b = bounds(f)
        if b[5] - b[2] < 1e-5 and abs(b[2] - bounds(s)[2]) < 1e-5:
            extra = BRepPrimAPI_MakePrism(f, gp_Vec(*delta)).Shape()
            shape = BRepAlgoAPI_Fuse(shape, extra).Shape()
        e.Next()
    return shape


def common(s, ob):
    p = GProp_GProps()
    BRepGProp.VolumeProperties_s(BRepAlgoAPI_Common(s, ob).Shape(), p)
    return abs(p.Mass())


def overlap(s, ob):
    b = bounds(s)
    c = bounds(ob)
    if np.min(np.minimum(b[3:], c[3:]) - np.maximum(b[:3], c[:3])) < 0.00001:
        return 0
    return common(s, ob)


tests = {}
for j, s in enumerate(new[:4]):
    path = swept(s, np.array([0.0, 0.0, -14.0]))
    assert BRepCheck_Analyzer(path).IsValid()
    for i, ob in enumerate(a[:99] + [new[4]]):
        if i == 6:
            continue
        value = overlap(path, ob)
        if value > 0.0001:
            tests[f"{j}/{i}"] = value
print(tests, flush=True)
res = {
    "insertion_travel_mm": 14,
    "fixture": "bare leg with spacer and indexed pinion; before bench posts/base",
    "positive_volume_overlaps_mm3": tests,
    "checked_solid_validity": [BRepCheck_Analyzer(s).IsValid() for s in new],
    "readback_solid_count": len(solids(d / "bench_N20.step")),
}
(d / "assembly_path.json").write_text(json.dumps(res, indent=2))
assert not tests and all(res["checked_solid_validity"])
