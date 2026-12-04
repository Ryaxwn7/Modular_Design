from n20run import *
import json

rad = np.array([0.5, np.sqrt(0.75), 0])
up = np.array([0, 0, 1])
tan = np.cross(up, rad)
origin = np.array([8.4, 16.8 * np.sqrt(0.75), -9.4])


def frame(z):
    return np.column_stack([np.cross(up, z), up, z])


def install(s, z):
    R = frame(z)
    return place(s, R, origin - 24.13 * up)


def box(x, y, z, X, Y, Z):
    return BRepPrimAPI_MakeBox(gp_Pnt(x, y, z), X, Y, Z).Shape()


def cyl(x, y, r):
    return BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(x, y, -1), gp_Dir(0, 0, 1)), r, 4
    ).Shape()


shim = box(-6, -5, 0, 12, 10, 1.4)
for x, r in [(0, 2.5), (-4.5, 0.9), (4.5, 0.9)]:
    shim = BRepAlgoAPI_Cut(shim, cyl(x, 0, r)).Shape()
sp = place(shim, np.column_stack([rad, tan, up]), origin)


def cy(y, h, r):
    return BRepPrimAPI_MakeCylinder(
        gp_Ax2(gp_Pnt(0, y, 0), gp_Dir(0, 1, 0)), r, h
    ).Shape()


motor = [
    box(-5.01, 0, -6.01, 10.02, 24.13, 12.02),
    box(-13.5, -6, -6, 18.5, 6, 12),
    cy(24.13, 0.97, 2),
    cy(25.1, 9.2, 1.5),
]
motor[3] = BRepAlgoAPI_Cut(motor[3], box(-2, 25, -2, 4, 10, 1)).Shape()
assert all(BRepCheck_Analyzer(s).IsValid() for s in [*motor, sp])


def hits(group):
    result = {}
    for j, s in enumerate(group):
        b = bounds(s)
        for i, o in obstacles:
            ob = bb[i]
            if np.min(np.minimum(b[3:], ob[3:]) - np.maximum(b[:3], ob[:3])) < 0.00001:
                continue
            c = BRepAlgoAPI_Common(s, o).Shape()
            g = GProp_GProps()
            BRepGProp.VolumeProperties_s(c, g)
            if abs(g.Mass()) > 0.0001:
                result[f"{j}/{i}"] = round(g.Mass(), 5)
    return result


obstacles = [(i, s) for i, s in enumerate(a) if i != 6]
bb = {i: bounds(s) for i, s in obstacles}
for sign in (1, -1):
    group = [install(s, sign * rad if i != 3 else tan) for i, s in enumerate(motor)]
    service = install(box(-23.5, -8, -6, 10, 9, 12), sign * rad)
    h = hits([*group, sp, service])
    print(sign, h, flush=True)
    if not h:
        break
else:
    raise RuntimeError("collision")
write("bench_N20.step", compound([s for _, s in obstacles] + group + [sp]))
write("face_spacer.step", shim)
write("plug_service_space.step", service)
BRepMesh_IncrementalMesh(shim, 0.02, False, 0.1, True)
w = StlAPI_Writer()
w.ASCIIMode = False
assert w.Write(shim, str(d / "face_spacer.stl"))
report = {
    "reference": "R23 neutral, mm",
    "motor_bounds": bounds(compound(group)).tolist(),
    "plug_trial_bounds": bounds(service).tolist(),
    "bench_bounds": bounds(compound([s for _, s in obstacles] + group + [sp])).tolist(),
    "clock_sign": sign,
    "intersections_mm3": h,
    "motor_solids": len(group),
    "reference_bench_solids": len(obstacles),
}
(d / "geometry.json").write_text(json.dumps(report, indent=2))
print(report)
