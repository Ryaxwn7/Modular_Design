"""Plot radial sections of the actual seated rotor and both receivers."""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Patch
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Dir,gp_Lin,gp_Pnt
from build_heads import FACE,HERE,placed,read_servo,rz
from check_stroke import FLIP


def bands(solid,xs):
    query=IntCurvesFace_ShapeIntersector()
    query.Load(solid,1e-8)
    xy=[]
    for lo,hi in zip(xs,xs[1:]):
        query.Perform(gp_Lin(gp_Pnt((lo+hi)/2,.001,0.),gp_Dir(0,0,1)),-10.,10.)
        z=sorted({round(query.Pnt(i).Z(),6) for i in range(1,query.NbPnt()+1)})
        if len(z)%2:
            raise ValueError("Open section through solid")
        for bottom,top in zip(z[::2],z[1::2]):
            xy.append([(lo,bottom),(hi,bottom),(hi,top),(lo,top)])
    return xy


def draw(ax,study,azimuth=0.):
    meta=json.loads((study/"Loads/cad_inputs.json").read_bytes())
    state=json.loads((study/"SeatedPair/full_head_check.json").read_bytes())["loaded_seating"]
    seat=state["face_gap_mm"]
    def part(name):
        path=HERE.parent/meta[name]["path"]
        if hashlib.sha256(path.read_bytes()).hexdigest()!=meta[name]["sha256"]:
            raise ValueError("Input changed since seating analysis")
        return read_servo(path)[0]
    hook=part("lift_rotor");cap=part("receiver_plate")
    solids=[(placed(cap,rz(-26.),np.array([0.,0.,-FACE])),"#bbc7d0"),
            (placed(cap,rz(34.)@FLIP,np.array([0.,0.,FACE+seat])),"#287d76"),
            (placed(hook,np.eye(3),np.array([0.,0.,state.get("lift_mm",.83)-FACE])),"#d9803d")]
    inner_radius=3.89 if azimuth else 3.99
    for body,color in solids:
        body=placed(body,rz(-azimuth),np.zeros(3))
        ax.add_collection(PolyCollection(bands(body,np.linspace(inner_radius,6.055,900)),
                                            facecolor=color,edgecolor="none",antialiased=False))
    ax.set(xlim=(inner_radius,6.055),ylim=(-.16,1.04),aspect="equal")
    ax.set_title(f"{study.parent.name}    对接面间隙 {seat:.3f} mm",loc="left",fontsize=12)
    ax.set_xlabel("距足端轴线的半径  (mm)")
    ax.tick_params(length=3,labelsize=9)
    ax.spines[["top","right"]].set_visible(False)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("before",type=Path);p.add_argument("after",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--azimuth",type=float,default=0.,help="Section angle relative to deployed hook centerline")
    args=p.parse_args()
    plt.rcParams.update({"font.family":"Microsoft YaHei","axes.unicode_minus":False})
    fig,axes=plt.subplots(1,2,figsize=(10.4,4.5),sharey=True)
    for ax,study in zip(axes,(args.before,args.after)):
        draw(ax,study,args.azimuth)
    axes[0].set_ylabel("相对主动端对接面的轴向位置  (mm)")
    fig.suptitle("同型足端锁紧后的径向剖面",x=.075,ha="left",fontsize=17)
    labels=[("主动锁钩","#d9803d"),("对侧承力盖","#287d76"),("本侧承力盖","#bbc7d0")]
    fig.legend(handles=[Patch(facecolor=color,label=name) for name,color in labels],
               loc="lower center",ncol=3,frameon=False,bbox_to_anchor=(.5,.02))
    fig.subplots_adjust(left=.075,right=.985,top=.80,bottom=.20,wspace=.13)
    fig.savefig(args.output,dpi=190,bbox_inches="tight",pad_inches=.15)
    plt.close(fig)
