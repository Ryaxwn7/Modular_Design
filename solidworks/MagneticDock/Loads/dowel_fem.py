"""Solve each free shear dowel under balanced compressive tractions on its actual shaft."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import gmsh
import numpy as np
from scipy.linalg import qr
from skfem import Basis,ElementTetP2,ElementVector,MeshTet
from skfem.models.elasticity import linear_elasticity

from back_body_fem import factor_spd
from guide_bearing_load import bearing_column
from vertex_stress import peak


def pin_mesh(path,h):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0);gmsh.option.setNumber("General.NumThreads",1)
        volumes=gmsh.model.occ.importShapes(str(path));gmsh.model.occ.synchronize()
        if len(volumes)!=1 or volumes[0][0]!=3:raise ValueError("The dowel CAD must contain one solid")
        gmsh.option.setNumber("Mesh.MeshSizeMax",h);gmsh.option.setNumber("Mesh.MeshSizeMin",h/2.)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature",20)
        gmsh.model.mesh.generate(3)
        tags,coords,_=gmsh.model.mesh.getNodes();_,nodes=gmsh.model.mesh.getElementsByType(4)
        order=np.argsort(tags);used,renumber=np.unique(order[np.searchsorted(tags[order],nodes)],return_inverse=True)
        return MeshTet(coords.reshape(-1,3)[used].T,renumber.reshape(-1,4).T)
    finally:
        gmsh.finalize()


def free_body(basis):
    E,nu=114000.,.34
    K=linear_elasticity(E*nu/((1+nu)*(1-2*nu)),E/(2*(1+nu))).assemble(basis).tocsc()
    xyz=basis.doflocs.T;xyz=xyz-xyz.mean(axis=0)
    direction=np.zeros_like(xyz)
    for i,ids in enumerate(basis.split_indices()):direction[ids,i]=1.
    rigid=np.column_stack((direction,np.cross(xyz,direction)))
    fixed=qr(rigid.T,mode="economic",pivoting=True)[2][:6]
    free=np.setdiff1d(np.arange(basis.N),fixed)
    factor=factor_spd(K[free][:,free]);Kconstraint=K[fixed][:,free]
    def stress(column):
        force=column.toarray().ravel();u=np.zeros(basis.N);u[free]=factor(force[free])
        artificial=max(abs(Kconstraint@u[free]-force[fixed]))
        if artificial>1e-4:raise ValueError(f"Unbalanced force at rigid-mode anchors: {artificial} N")
        return (*peak(basis,u,E,nu),artificial)
    return stress


def solve(study,joint,mapping,output,sizes):
    loads=study/"Loads";guide=loads/"guide_engagement.json";witness=loads/"rim_reactions.json"
    shape=json.loads(guide.read_bytes())["full_diameter_geometry"];cases=json.loads(mapping.read_bytes())
    digest=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
    for p in (joint,guide,witness):
        if cases["inputs"][p.name]!=digest(p):raise ValueError("Mismatched guide transfer source: "+p.name)
    loads_data=json.loads(witness.read_bytes());lift=loads_data["loaded_lift_mm"]
    gap=loads_data["measured_seat_gap_mm"]
    peer={row["active_pin"]:row["engaged_z_mm"] for row in json.loads(joint.read_bytes())["guide_bores"]}
    paths=[guide,witness,joint,mapping,Path(__file__),Path(__file__).with_name("guide_bearing_load.py"),Path(__file__).with_name("vertex_stress.py")]
    rows=[];output.parent.mkdir(exist_ok=True,parents=True)
    for pin,phi in enumerate(shape["pin_angles_deg"]):
        part=Path(__file__).resolve().parents[1]/"Geometry/Parts"/f"shear_dowel_{pin+1}.step";paths.append(part)
        t=np.deg2rad(phi);center=shape["pitch_radius_mm"]*np.array([np.cos(t),np.sin(t)])
        shaft=shape["pin_z_mm"][pin];rad=shape["pin_radius_mm"]
        away=2*shape["face_z_mm"]+gap-lift-np.array(peer[pin][::-1])
        for h in sizes:
            mesh=pin_mesh(part,h);basis=Basis(mesh,ElementVector(ElementTetP2()),intorder=2);stress=free_body(basis)
            def pressing(band,force):
                # A solid pin receives inward pressure opposite the bore wall normal.
                col,r=bearing_column(basis,center,rad,shaft,band,-force)
                return -col,-np.array(r["moment_about_mesh_origin_Nmm"])
            for case in cases["cases"]:
                data=next(r for r in case["pins"] if r["active_pin"]==pin)
                tip_force=np.array(data["target_wrench_mesh_origin"][:2]);tip_col,tip_m=pressing(away,tip_force)
                bands=np.asarray(data["bands_mm"])-lift
                lever=np.diff(bands.mean(axis=1)).item()
                high=-np.array(data["bearing"][1]["force_N"][:2]);original=high.copy()
                for _ in range(12):
                    lower,lower_m=pressing(bands[0],-tip_force-high)
                    upper,upper_m=pressing(bands[1],high)
                    residual=lower_m+upper_m+tip_m
                    if max(abs(residual))<1e-6:break
                    high-=residual[[1,0]]*[1.,-1.]/lever
                else:raise ValueError("The pin surface tractions did not balance")
                change=np.linalg.norm(high-original)
                if change>max(.02,.02*np.linalg.norm(original)):
                    raise ValueError(f"Dowel remapping changed bearing force by {change} N")
                val,_,pt,anchor=stress(tip_col+lower+upper)
                rows.append(dict(pin=pin+1,mesh_mm=h,tetrahedra=mesh.nelements,share=case["share"],band_fraction=case["band_fraction"],
                    tip_force_N=np.linalg.norm(tip_force),max_support_N=max(np.linalg.norm(high),np.linalg.norm(high+tip_force)),
                    force_correction_N=change,anchor_reaction_N=anchor,vertex_MPa=val,x_mm=pt[0],y_mm=pt[1],z_mm=pt[2]))
            with output.open("w",newline="") as stream:
                writer=csv.DictWriter(stream,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
    output.with_suffix(".json").write_text(json.dumps(dict(sources={p.name:digest(p) for p in paths},
        E_MPa=114000.,nu=.34,Ti64_reference_yield_MPa=828.,cases=len(rows),scope="Free dowel, unilateral inward bearing on measured shaft; concentric transfer model with prescribed pin sharing and bearing-band lengths."),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("study","joint","mapping","output"):p.add_argument(name,type=Path)
    p.add_argument("--sizes",nargs="+",type=float,default=[.10,.075]);a=p.parse_args()
    solve(a.study,a.joint,a.mapping,a.output,a.sizes)
