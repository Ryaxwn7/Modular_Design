from n20geom import *
import itertools, json
from math import hypot, sin, radians


def corners(b):
    return np.array(list(itertools.product(*zip(b[:3], b[3:]))))


def ring(points):
    lo = points.min(0)
    hi = points.max(0)
    rlo = np.linalg.norm(np.maximum(0, np.maximum(lo[:2], -hi[:2])))
    rhi = np.linalg.norm(points[:, :2], axis=1).max()
    return np.array([rlo, lo[2]]), np.array([rhi, hi[2]])


new = solids(d / "bench_N20.step")[-5:] + solids(d / "plug_service_space.step")
new.extend(a[99:105])
ob = [ring(corners(bounds(s))) for s in new]
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from OCP.TopLoc import TopLoc_Location
from OCP.BRep import BRep_Tool


def patches(s):
    BRepMesh_IncrementalMesh(s, 0.025, False, 0.08, True)
    ex = TopExp_Explorer(s, TopAbs_FACE)
    triangles = []
    while ex.More():
        loc = TopLoc_Location()
        m = BRep_Tool.Triangulation_s(TopoDS.Face_s(ex.Current()), loc)
        pts = np.array(
            [
                m.Node(i).Transformed(loc.Transformation()).Coord()
                for i in range(1, m.NbNodes() + 1)
            ]
        )
        ix = np.array([m.Triangle(i).Get() for i in range(1, m.NbTriangles() + 1)]) - 1
        triangles.extend(pts[ix])
        ex.Next()
    return np.asarray(triangles)


def refine(tris, rb, zb, rt, zt, depth=0):
    lo = tris.min(1)
    hi = tris.max(1)
    rl = np.linalg.norm(np.maximum(0, np.maximum(lo[:, :2], -hi[:, :2])), axis=1)
    rh = np.linalg.norm(tris[:, :, :2], axis=2).max(1)
    g = np.hypot(
        np.maximum(0, np.maximum(rl - rt, rb - rh)),
        np.maximum(0, np.maximum(lo[:, 2] - zt, zb - hi[:, 2])),
    )
    mask = g < 0.65
    if not mask.any() or depth == 8:
        return g.min()
    q = tris[mask]
    x, y, z = q[:, 0], q[:, 1], q[:, 2]
    xy = (x + y) / 2
    yz = (y + z) / 2
    zx = (z + x) / 2
    sub = np.concatenate(
        [np.stack(k, 1) for k in [(x, xy, zx), (xy, y, yz), (zx, yz, z), (xy, yz, zx)]]
    )
    return min(g[~mask].min(initial=1e6), refine(sub, rb, zb, rt, zt, depth + 1))


worst = (999, None)
for i in range(57, 99):
    p = patches(a[i])
    c = np.array([0, 0, 20.6])
    v = p - c
    pitch = i >= 89
    pad = 0.10 + (
        2 * np.linalg.norm(v[:, :, [0, 2]], axis=2).max() * sin(radians(0.125))
        if pitch
        else 0
    )
    for deg in np.arange(-120, 120.1, 0.5) if pitch else [0]:
        angle = radians(deg)
        cs = np.cos(angle)
        sn = np.sin(angle)
        R = np.array([[cs, 0, sn], [0, 1, 0], [-sn, 0, cs]])
        pts = v @ R.T + c
        lo = pts.min(1)
        hi = pts.max(1)
        rl = np.linalg.norm(np.maximum(0, np.maximum(lo[:, :2], -hi[:, :2])), axis=1)
        rh = np.linalg.norm(pts[:, :, :2], axis=2).max(1)
        for j, ((r0, z0), (r1, z1)) in enumerate(ob):
            gap = (
                np.hypot(
                    np.maximum(0, np.maximum(rl - r1, r0 - rh)),
                    np.maximum(0, np.maximum(lo[:, 2] - z1, z0 - hi[:, 2])),
                ).min()
                - pad
            )
            if gap < 0.35:
                gap = refine(pts, r0, z0, r1, z1) - pad
            if gap < worst[0]:
                worst = (gap, (i, j, float(deg)))
print(worst)
(d / "motion_bounds.json").write_text(
    json.dumps(
        {
            "yaw_deg": "all",
            "pitch_deg": [-120, 120],
            "pitch_step_deg": 0.5,
            "minimum_clearance_lower_estimate_mm": worst[0],
            "worst_R23_solid_new_part_pitch_deg": worst[1],
            "method": "Per-triangle radial/Z envelopes under full yaw; subtract half-step travel and 0.10 mm mesh allowance",
        },
        indent=2,
    )
)


assert worst[0] > 0
