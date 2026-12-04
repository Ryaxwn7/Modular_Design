"""Plot the actual section through the original thrust-shelf hotspot, before and after reinforcement."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Patch
import numpy as np

from build_heads import placed,read_servo,rz
from plot_seated_section import bands


def draw(before,after,stress,output):
    x,y,z=json.loads(stress.read_bytes())["receiver"]["point_mm"]
    # Cut 0.20 degrees inside the shelf end to show its finite thickness.
    azimuth=math.degrees(math.atan2(y,x))-.20;radius=math.hypot(x,y)
    radii=np.linspace(5.745,6.045,481)
    def polygons(path):
        local=placed(read_servo(path)[0],rz(-azimuth),np.array([0.,0.,-53.]))
        return np.asarray(bands(local,radii))+[0.,53.]
    a,b=polygons(before),polygons(after)
    plt.rcParams.update({"font.family":"Microsoft YaHei","axes.unicode_minus":False})
    fig,axes=plt.subplots(1,2,figsize=(8.0,4.5),sharex=True,sharey=True)
    for ax,name in zip(axes,[before.parent.name,after.parent.name],strict=True):
        if ax==axes[1]:
            ax.add_collection(PolyCollection(b,facecolor="#e68b3f",edgecolor="none",antialiased=False))
        ax.add_collection(PolyCollection(a,facecolor="#27786e",edgecolor="none",antialiased=False))
        ax.scatter(radius,z,s=64,marker="+",linewidth=1.6,color="#742f29",zorder=4)
        ax.set(xlim=(radii[0],radii[-1]),ylim=(52.935,53.225),aspect="equal",xlabel="距足端轴线的半径 (mm)")
        ax.set_title(name,loc="left",fontsize=12)
        ax.spines[["right","top"]].set_visible(False)
        ax.ticklabel_format(axis="y",useOffset=False)
    axes[0].set_ylabel("轴向坐标 (mm)")
    fig.suptitle(f"止推台根部剖面   ·   周向角 {azimuth:.1f}°",x=.08,ha="left",fontsize=15)
    handles=[Patch(color="#27786e",label="原接收盘材料"),Patch(color="#e68b3f",label="新增加劲材料"),
             plt.Line2D([],[],color="#742f29",marker="+",linestyle="none",label="RT28AN 根部峰值位置投影")]
    fig.legend(handles=handles,loc="lower center",ncol=3,frameon=False)
    fig.subplots_adjust(left=.10,right=.98,top=.86,bottom=.20,wspace=.14)
    fig.savefig(output,dpi=180,bbox_inches="tight",pad_inches=.15)
    plt.close(fig)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ("before","after","stress","output"):
        parser.add_argument(name,type=Path)
    args=parser.parse_args();draw(args.before,args.after,args.stress,args.output)
