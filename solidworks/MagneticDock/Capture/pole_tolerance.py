"""Static registration of two independently manufactured six-pole patterns."""
import csv
from itertools import product
from pathlib import Path
import numpy as np
from scipy.optimize import root
from magnets import wrench

ROOT=Path(__file__).resolve().parent


def analyze():
    rng=np.random.default_rng(27241);angles=np.arange(6)*np.pi/3
    tangents=np.c_[-np.sin(angles),np.cos(angles)]
    high,low=1.42/1.395,1.37/1.395
    results=[]
    for tolerance in (.005,.010,.025,.130):
        for index in range(23):
            def errors():
                a=rng.uniform(0,2*np.pi,6)
                return tolerance*np.c_[np.cos(a),np.sin(a)]
            a,b=errors(),errors();br1=rng.uniform(low,high,6);br2=rng.uniform(low,high,6)
            title="independent_directions"
            if index==0:
                # Reflection plus 60° index maps this B offset to -X on the fixed foot.
                a=tolerance*np.tile([1.,0.],(6,1));b=tolerance*np.tile([-.5,-np.sqrt(3)/2],(6,1));title="opposed_translations"
            if index==1: a=b=tolerance*tangents;title="opposed_clocks"
            if index==2:
                a=b=tolerance*(np.tile([1.,0.],(6,1))*.5+tangents*.5);title="combined_clock_offset"
            for gap,clock in product((.55,.01),(0,120,240)):
                # Changing the clock of the partner rotates the placement errors and
                # reassigns the physical magnets relative to each nominal pole.
                rad=np.deg2rad(-clock);r=np.array([[np.cos(rad),-np.sin(rad)],[np.sin(rad),np.cos(rad)]])
                moving=np.roll(b@r.T,-(clock//60),axis=0)
                def forces(q):
                    w=wrench(q[0],q[1],gap,twist=np.rad2deg(q[2]),order=4,remanence=1.395,
                             fixed_xy_error=a,moving_xy_error=moving,
                             fixed_br_scale=br1,moving_br_scale=np.roll(br2,-(clock//60)))
                    return np.array([w[0],w[1],w[5]/2.55])
                out=root(forces,np.zeros(3))
                if np.linalg.norm(out.fun)>1e-7:raise ValueError(out.message)
                x,y,ang=out.x;offset=np.hypot(x,y)
                results.append([tolerance,index,title,clock+60,gap,x,y,np.rad2deg(ang),offset,
                                offset+10*np.sin(abs(ang)/2)])
    with (ROOT/"pole_tolerance.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow("single_pattern_radial_error_mm trial placement clock_deg gap_mm equilibrium_x_mm equilibrium_y_mm equilibrium_roll_deg offset_mm conservative_pin_error_mm".split());w.writerows(results)
    for tol in (.005,.010,.025,.130):
        rows=[r for r in results if r[0]==tol]
        print(tol,max(r[-1] for r in rows),max(abs(r[-3]) for r in rows))


if __name__=="__main__":analyze()
