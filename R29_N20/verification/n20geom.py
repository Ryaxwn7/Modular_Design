from pathlib import Path
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_SOLID
from OCP.STEPControl import STEPControl_Reader
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Trsf
import numpy as np

d = Path(__file__).resolve().parents[1]
root = d.parent
old = root / "swarm-bots/runs/mechanical_design_300g/r23_first_article"


def solids(p):
    r = STEPControl_Reader()
    r.ReadFile(str(p))
    r.TransferRoots()
    ex = TopExp_Explorer(r.OneShape(), TopAbs_SOLID)
    out = []
    while ex.More():
        out.append(ex.Current())
        ex.Next()
    return out


def bounds(s):
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(s, b, False, False)
    return np.round(b.Get(), 4)


a = solids(old / "leg_1_neutral_on_bench.step")
