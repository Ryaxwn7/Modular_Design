from n20run import *
import csv, json, math, xml.etree.ElementTree as ET


def rz(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy(x, y, z):
    c, s = np.cos(y), np.sin(y)
    cy = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    c, s = np.cos(x), np.sin(x)
    return rz(z) @ cy @ np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


from OCP.BRepExtrema import BRepExtrema_DistShapeShape

base = root / "swarm-bots/runs/mechanical_design_300g"
labels = list(
    csv.DictReader((root / "solidworks/FourLeg/Verification/source_bodies.csv").open())
)
shapes = solids(base / "r18_foot_datum/r18_four_leg_datum_assembly.step")
assert len(labels) == len(shapes) == 394
tree = ET.parse(base / "generate/robot.urdf")
bench = solids(d / "bench_N20.step")
new = compound(bench[-5:])
plug = solids(d / "plug_service_space.step")[0]


def pose(n):
    origin = tree.find(f".//joint[@name='leg_{n}_joint_1']/origin")
    return rpy(*map(float, origin.get("rpy").split())), np.fromstring(
        origin.get("xyz"), sep=" "
    ) * 1000


rot, tr = pose(2)
pocket = place(
    BRepPrimAPI_MakeBox(gp_Pnt(3.25, -3, -12.8), 7.35, 6, 4.8).Shape(), rot, tr
)
shapes[0] = BRepAlgoAPI_Cut(shapes[0], pocket).Shape()
out = [s for s, l in zip(shapes, labels) if l["part"] != "yaw_motor"]
idx = [
    (l["leg"] + "/" + l["part"], s, bounds(s))
    for s, l in zip(shapes, labels)
    if l["part"] != "yaw_motor"
]
report = []
for n, az in enumerate([150, 90, 210, 210], 1):
    R, t = pose(n)
    M = R @ rz(math.radians(az - 150))
    changed = place(new, M, t)
    service = place(plug, M, t)
    out.append(changed)
    report.append(
        {
            "leg": n,
            "motor_and_spacer_bounds_mm": bounds(changed).tolist(),
            "service_bounds_mm": bounds(service).tolist(),
            "overlaps_mm3": {},
        }
    )
    for key, part in [("drive", changed), ("plug", service)]:
        b = bounds(part)
        for name, s, ob in idx:
            if np.min(np.minimum(b[3:], ob[3:]) - np.maximum(b[:3], ob[:3])) < 0.001:
                continue
            common = BRepAlgoAPI_Common(part, s).Shape()
            g = GProp_GProps()
            BRepGProp.VolumeProperties_s(common, g)
            if abs(g.Mass()) > 0.01:
                report[-1]["overlaps_mm3"][key + " vs " + name] = round(g.Mass(), 3)
    idx.extend(
        [
            (str(n) + "/N20", changed, bounds(changed)),
            (str(n) + "/plug", service, bounds(service)),
        ]
    )
    print(report[-1], flush=True)
(d / "four_leg_layout.json").write_text(json.dumps(report, indent=2))
