"""Outer-weld-only finite element screen of the actual Ti back body and square key."""
from __future__ import annotations

import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.sparse import tril
from scipy.sparse.linalg import splu
from skfem import Basis, ElementTetP2, ElementVector, FacetBasis
from skfem.models.elasticity import linear_elasticity

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1]/"FourLeg/ConnectorLoads/Elasticity"))
import solve as ref


def factor_spd(stiffness):
    """Factor a constrained elastic system once. CHOLMOD stores one triangle on Windows."""
    try:
        from cvxopt import cholmod, matrix, spmatrix
    except ImportError:
        return splu(stiffness.tocsc(),permc_spec="MMD_AT_PLUS_A",options={"SymmetricMode":True}).solve
    lower=tril(stiffness,format="coo")
    a=spmatrix(lower.data,lower.row,lower.col,lower.shape)
    factor=cholmod.symbolic(a);cholmod.numeric(a,factor)
    def solve_rhs(right):
        out=matrix(np.asarray(right,dtype=float))
        cholmod.solve(factor,out)
        return np.asarray(out).reshape(np.shape(right)).copy()
    return solve_rhs


def weld_facets(mesh):
    band=HERE.parent/"Geometry/Parts/rim_laser_weld.step"
    if band.exists():
        return mesh.facets_satisfying(lambda x: np.isclose(x[2],53.56-.86,atol=1e-6)&
                    (np.hypot(x[0],x[1])>6.24)&(np.hypot(x[0],x[1])<6.50),boundaries_only=True),(8.,9.2)
    return mesh.facets_satisfying(lambda x: np.isclose(x[2],53.56-.71,atol=1e-6)&
                                (np.hypot(x[0],x[1])>6.36),boundaries_only=True),(14.,19.)


def level(h: float, wrench_cases: list[dict]) -> list[dict]:
    from bonded_joint import mesh_joint
    complete,groups=mesh_joint(h,(0.,0.))
    mesh=complete.restrict(np.flatnonzero(groups==0))
    with (HERE.parent/"Geometry/geometry.csv").open() as f:
        cad_volume=float(next(r for r in csv.DictReader(f) if r["part"]=="back_body")["volume_mm3"])
    e = ElementVector(ElementTetP2())
    basis = Basis(mesh, e, intorder=2)
    E, nu = 114000., .34
    mu, lam = E/(2*(1+nu)), E*nu/((1+nu)*(1-2*nu))
    K = linear_elasticity(lam,mu).assemble(basis).tocsc()
    facets,area_limits=weld_facets(mesh)
    face = FacetBasis(mesh,e,facets=facets,intorder=3)
    if not area_limits[0]<face.dx.sum()<area_limits[1] or abs(basis.dx.sum()/cad_volume-1)>.04:
        raise ValueError(f"Ring area/volume: {face.dx.sum()}/{basis.dx.sum()}/{cad_volume}")
    def grip(x):
        half=np.maximum(abs(x[0]+2),abs(x[1]+3.25))
        return ((x[2]>44.501)&(x[2]<51.15)&np.isclose(half,1.10)) | (
                (x[2]>44.001)&(x[2]<51.35)&np.isclose(half,2.10))
    fixedfaces=mesh.facets_satisfying(grip,boundaries_only=True)
    fixed=basis.get_dofs(facets=fixedfaces).all()
    free=np.setdiff1d(np.arange(basis.N),fixed)
    solver=factor_spd(K[free][:,free])
    dofs=np.stack(basis.split_indices())
    support=np.isin(dofs[0],fixed)
    xyz=basis.doflocs[:,dofs[0]].T
    G, U = [], []
    residual=0.
    for wrench in np.eye(6):
        rhs=ref.surface_load(face,wrench)
        disp=np.zeros(basis.N)
        disp[free]=solver(rhs[free])
        U.append(disp[dofs])
        reaction=(K@disp-rhs)[dofs[:,support]].T
        residual=max(residual,np.linalg.norm(reaction.sum(axis=0)+wrench[:3]),
                     np.linalg.norm(np.cross(xyz[support]-[0,0,53.56],reaction).sum(axis=0)+wrench[3:]))
        grad=basis.interpolate(disp).grad.reshape(3,3,-1)
        stress=mu*(grad+grad.swapaxes(0,1))+lam*np.eye(3)[:,:,None]*np.trace(grad)
        dev=stress-np.eye(3)[:,:,None]*np.trace(stress)/3
        G.append(dev.reshape(9,-1))
    if residual>1e-6: raise ValueError(f"Equilibrium residual {residual}")
    G=np.asarray(G); U=np.asarray(U)
    quadrature_xyz=basis.global_coordinates().reshape(3,-1)
    volumes=basis.dx.ravel()
    rows=[]
    for row in wrench_cases:
        f=np.array([float(row[k]) for k in ("Fx_N","Fy_N","Fz_N","Mx_Nmm","My_Nmm","Mz_Nmm")])
        sigma=np.sqrt(1.5)*np.linalg.norm(np.einsum("i,ijk->jk",f,G),axis=0)
        displacement=np.linalg.norm(np.einsum("i,ijk->jk",f,U),axis=0).max()
        hot=quadrature_xyz[:,np.argmax(sigma)]
        rows.append(dict(h_mm=h,tets=mesh.nelements,port=row["port"],orientation_selected_by=row["metric"],
                         support="rigid_inner_and_outer_bond_flanks",loaded_area_mm2=face.dx.sum(),
                         cad_volume_mm3=cad_volume,mesh_volume_mm3=basis.dx.sum(),residual_max=residual,
                         max_displacement_mm=displacement,p95_vm_mpa=ref.weighted_quantile(sigma,basis.dx.ravel(),.95),
                         p999_vm_mpa=ref.weighted_quantile(sigma,volumes,.999),max_vm_mpa=sigma.max(),
                         above_828_volume_fraction=volumes[sigma>828.].sum()/volumes.sum(),
                         peak_x_mm=hot[0],peak_y_mm=hot[1],peak_z_pitch_mm=hot[2]))
    return rows


def main() -> None:
    from bonded_joint import plug_inputs
    ref.STEP=HERE.parent/"Geometry/Parts/back_body.step"
    paths=(ref.STEP,HERE/"port_strength.csv",*plug_inputs())
    meta={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    with (HERE/"port_strength.csv").open() as f:
        signed=[r for r in csv.DictReader(f) if r["case"]=="two_module" and r["metric"] in
                ("face_bend_Nmm","key_vm_upper_MPa","one_stud_tension_N","one_stud_tangential_N")]
    if len(signed)!=16: raise ValueError("Incomplete design wrench set")
    rows=[]
    for h in (.92,.72,.58):
        rows.extend(level(h,signed))
        print(h,rows[-1]["tets"],max(r["p999_vm_mpa"] for r in rows if r["h_mm"]==h),flush=True)
    if any(meta[p.name]!=hashlib.sha256(p.read_bytes()).hexdigest() for p in paths):
        raise ValueError("Input changed during calculation")
    with (HERE/"back_body_mesh.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    (HERE/"mesh_inputs.json").write_text(json.dumps(meta,indent=2)+"\n")


if __name__=="__main__":
    main()
