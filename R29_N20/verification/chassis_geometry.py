from n20run import *
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_Sewing,
)
from OCP.BRepLib import BRepLib
from OCP.gp import gp_Vec
import json, math, itertools

# Identical leg cartridges. Each local +Z follows the corresponding original tetrahedral joint.
normals = [
    np.array(x)
    for x in [
        (0, 0, 1),
        (np.sqrt(8 / 9), 0, -1 / 3),
        (-np.sqrt(2 / 9), np.sqrt(2 / 3), -1 / 3),
        (-np.sqrt(2 / 9), -np.sqrt(2 / 3), -1 / 3),
    ]
]


def frame(n):
    az = math.atan2(n[1], n[0])
    y = np.array([-math.sin(az), math.cos(az), 0])
    clock = math.radians(
        [30, 110, 215, 230][next(i for i, v in enumerate(normals) if np.allclose(n, v))]
    )
    c = math.cos(clock)
    s = math.sin(clock)
    return np.column_stack([np.cross(y, n), y, n]) @ np.array(
        [[c, -s, 0], [s, c, 0], [0, 0, 1]]
    )


def tetra(r):
    verts = [-3 * r * n for n in normals]
    sew = BRepBuilderAPI_Sewing(1e-6)
    for ix in itertools.combinations(range(4), 3):
        poly = BRepBuilderAPI_MakePolygon()
        for j in ix:
            poly.Add(gp_Pnt(*verts[j]))
        poly.Close()
        sew.Add(BRepBuilderAPI_MakeFace(poly.Wire()).Face())
    sew.Perform()
    shell = TopoDS.Shell_s(sew.SewedShape())
    obj = BRepBuilderAPI_MakeSolid(shell).Solid()
    BRepLib.OrientClosedSolid_s(obj)
    return obj


def cylinder(p, n, r, h):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(*p), gp_Dir(*n)), r, h).Shape()


def volume(s):
    g = GProp_GProps()
    BRepGProp.VolumeProperties_s(s, g)
    return g.Mass()


pads = [
    (-14.554844, 12.212965, 1.35),
    (-3.473, -19.6962, 1.35),
    (9.3194, 24.6417, 1.65),
    (16.6806, 20.3917, 1.65),
    (-14, 5, 1.65),
]
