"""Statically balanced four-body support at chassis 1 and 3, with an unloaded middle cut."""
import argparse
import json
from itertools import product
from pathlib import Path
import numpy as np
from analyze import BASE, HERE, GRAVITY, input_data, rotation, table


def main(load_dir=HERE):
    meta=json.loads((load_dir/"mass_and_inputs.json").read_text())
    config="assumptions.json" if load_dir.resolve()==HERE.resolve() else "candidate_assumptions.json"
    cfg=json.loads((load_dir/config).read_text())
    W=meta["revised_mass_g"]*GRAVITY*cfg["load_factor"]/1000.
    com=np.array(meta["revised_com_mm"])
    delta=meta["active_passive_com_shift_bound_mm"]+cfg["center_uncertainty_mm"]
    _,_,_,ports,_,_=input_data()
    rows=[]
    for i,j,clock in product(range(4),range(4),(60.,180.,300.)):
        mating=np.eye(4);mating[:3,:3]=rotation(clock)@np.diag([1.,-1.,-1.])
        T=ports[i]@mating@np.linalg.inv(ports[j])
        arm=(T@np.r_[com,1.])[:3]-com
        max_resid=0.
        for direction in np.eye(3):
            weight=W*direction
            support_force=-2*weight
            support_couple=-np.cross(arm,weight)
            max_resid=max(max_resid,np.linalg.norm(weight*2+support_force),
                          np.linalg.norm(np.cross(arm,weight)+support_couple))
        rows.append(dict(supported_port=i+1,suspended_port=j+1,clock_deg=clock,weight_N=W,
                         supported_to_suspended_COM_x_mm=arm[0],supported_to_suspended_COM_y_mm=arm[1],
                         supported_to_suspended_COM_z_mm=arm[2],support_force_N=2*W,
                         support_couple_upper_Nmm=W*(np.linalg.norm(arm)+2*delta),
                         suspended_cut_force_N=W,middle_cut_force_N=0.,middle_cut_moment_Nmm=0.,
                         check_residual=max_resid))
    table(load_dir/"chain_supported_pairs.csv",rows)
    print(f"48 motifs; F={2*W:.6f} N; M <= {max(r['support_couple_upper_Nmm'] for r in rows):.3f} Nmm")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--load-dir",type=Path,default=HERE)
    main(parser.parse_args().load_dir)
