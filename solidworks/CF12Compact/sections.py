"""Draw centerline sections directly from the native assembly tessellation (millimetres)."""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
import numpy as np
from layout import FRAMES, HERE, OPTIONS, PHASES, rz
from native_study import Scene


def cut(tri):
    # Offset by a few microns to avoid the seam of a cylindrical surface.
    x=tri[:,:,0]-.007
    result=[]
    for i,j,k in [(0,1,2),(1,0,2),(2,0,1)]:
        keep=(x[:,i]*x[:,j]<0)&(x[:,i]*x[:,k]<0)
        t=tri[keep];a=x[keep,i]
        if len(t):
            ends=[t[:,i,1:]+(t[:,n,1:]-t[:,i,1:])*(a/(a-x[keep,n]))[:,None] for n in (j,k)]
            result.extend(np.stack(ends,axis=1))
    return result


def main(folder):
    fig,axes=plt.subplots(1,2,figsize=(11,6),sharey=True,layout="constrained")
    colors={"Servo":"#197a76","Slip ring":"#b45526","Bearing / spindle":"#6b4392","Frame / leg":"#445461","Harness allowance":"#dc961c"}
    for ax,v in zip(axes,"AB"):
        scene=Scene(folder,v);F=FRAMES[0]@rz(PHASES[v][0]);origin=F[:,2]*OPTIONS[v][0]
        for n,k,xyz,*_ in scene.leaves:
            if not n.startswith((f"CC_{v}_fixed-1/",f"CC_{v}_carrier-1/","CC_Distal-1/")):continue
            group="Frame / leg"
            if k=="CC_CF12_6":group="Servo"
            elif "LPC06A" in k or "Through_ring" in k:group="Slip ring"
            elif any(w in k for w in ("Spindle","bearing","Bearing","6800")):group="Bearing / spindle"
            elif any(w in k for w in ("wire_exit","bend_reserve")):group="Harness allowance"
            lines=cut(((xyz-origin)@F).reshape(-1,3,3))
            if lines:ax.add_collection(LineCollection(lines,colors=colors[group],linewidths=.85))
        ax.autoscale();ax.set_aspect("equal");ax.grid(alpha=.18);ax.axvline(0,color="#999",lw=.6,ls="--")
        ax.set_title("A   Coaxial drive" if v=="A" else "B   Single-stage timing belt")
        ax.set_xlabel("Tangential position (mm)")
    axes[0].set_ylabel("Outward distance from Yaw output datum (mm)")
    fig.legend([Line2D([0],[0],color=c,lw=2) for c in colors.values()],list(colors),
               loc="outside lower center",ncol=5,frameon=False,fontsize=9)
    fig.savefig(HERE/"shoulder_sections.png",dpi=170);plt.close(fig)


if __name__=="__main__":main(Path(sys.argv[1]))
