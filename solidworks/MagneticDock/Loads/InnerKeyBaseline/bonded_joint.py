"""Compliant three-material joint. Uniformly perfect flank bonding, open tube rim."""
from __future__ import annotations
import csv
import hashlib
import json
from pathlib import Path
import tempfile
import numpy as np
import gmsh
from scipy.sparse.linalg import splu
from skfem import Basis, BilinearForm, ElementTetP2, ElementVector, FacetBasis, MeshTet
from back_body_fem import HERE, ref

TI = HERE.parent/"Geometry/Parts/back_body.step"
TUBE = HERE.parent/"Geometry/ModifiedTube/lower_tube.step"


def mesh_joint(h: float) -> tuple:
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0)
        gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ
        ti=occ.importShapes(str(TI))
        tube=occ.importShapes(str(TUBE))
        # Leave a small separation at the shoulder so the clamp and carbon cannot transfer
        # tensile load directly through a coincident tube end. Bond ends before the mouth chamfer.
        keep=occ.addBox(-5,-6,40.,7,7,11.35)
        tube,_=occ.intersect(tube,[(3,keep)])
        adhesive=occ.addBox(-3.2,-4.45,44.50,2.4,2.4,6.65)
        _, associations=occ.fragment(ti+tube,[(3,adhesive)])
        tags=[{i for dim,i in row if dim==3} for row in associations]
        if len(tags)!=3 or tags[0]&tags[1]: raise ValueError(f"Ti/CFRP volume overlap {tags}")
        tags[2] -= tags[0]|tags[1]
        if len(tags[2])!=1: raise ValueError(f"Adhesive set {tags}")
        occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMin",h*.32)
        gmsh.option.setNumber("Mesh.MeshSizeMax",h)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary",0)
        box=gmsh.model.mesh.field.add("Box")
        for k,v in dict(XMin=-3.5,XMax=-.5,YMin=-4.7,YMax=-1.8,ZMin=50.8,ZMax=51.85,
                        VIn=h*.32,VOut=h,Thickness=.55).items(): gmsh.model.mesh.field.setNumber(box,k,v)
        gmsh.model.mesh.field.setAsBackgroundMesh(box)
        gmsh.model.mesh.generate(3)
        ids,xyz,_=gmsh.model.mesh.getNodes()
        ordering=np.argsort(ids)
        cells=[]; groups=[]
        for g,group in enumerate(tags):
            for idx in sorted(group):
                _,nodes=gmsh.model.mesh.getElementsByType(4,idx)
                elem=ordering[np.searchsorted(ids[ordering],nodes)].reshape(-1,4)
                cells.extend(elem);groups.extend([g]*len(elem))
        mesh=MeshTet(xyz.reshape(-1,3).T,np.array(cells).T)
        return mesh,np.array(groups)
    finally:
        gmsh.finalize()


def elastic(e1: float,e3: float,nu12: float,nu31: float,g13: float) -> np.ndarray:
    # Normal compliance is symmetric; Voigt shear entries use engineering strains 2*eps_ij.
    S=np.diag([1/e1,1/e1,1/e3,1/g13,1/g13,2*(1+nu12)/e1])
    S[0,1]=S[1,0]=-nu12/e1
    S[0,2]=S[2,0]=S[1,2]=S[2,1]=-nu31/e3
    return np.linalg.inv(S)


def strain(grad: np.ndarray) -> np.ndarray:
    return np.array([grad[0,0],grad[1,1],grad[2,2],grad[1,2]+grad[2,1],
                     grad[0,2]+grad[2,0],grad[0,1]+grad[1,0]])


def solve(h: float,mesh: MeshTet,groups: np.ndarray,adh_mod: float,axial_mod: float,loads: list,
          extremes: list, cuts: list, uncertainty: float) -> list:
    element=ElementVector(ElementTetP2())
    basis=Basis(mesh,element,intorder=2)
    D=[elastic(114000.,114000.,.34,.34,114000./2.68),elastic(10000.,axial_mod,.30,.27,4200.),
       elastic(adh_mod,adh_mod,.35,.35,adh_mod/2.70)]
    cells=[np.flatnonzero(groups==i) for i in range(3)]
    cache_dir = Path(tempfile.gettempdir()) / "magdock-fem-cache"
    cache_dir.mkdir(exist_ok=True)
    stamp = hashlib.sha256(b"fem-v4"+groups.tobytes()+mesh.p.tobytes()+mesh.t.tobytes()).hexdigest()[:20]
    cache = cache_dir / f"{stamp}-{adh_mod}-{axial_mod}.npz"
    if cache.exists():
        with np.load(cache) as z:
            stresses, residual = z["stresses"], float(z["residual"])
    else:
        K=None
        for ids,tensor in zip(cells,D):
            @BilinearForm
            def form(u,v,w):
                return np.einsum("i...,ij,j...->...",strain(v.grad),tensor,strain(u.grad),optimize=True)
            sub=form.assemble(basis.with_elements(ids))
            K=sub if K is None else K+sub
        fixed=mesh.facets_satisfying(lambda x: np.isclose(x[2],40),boundaries_only=True)
        fixed=basis.get_dofs(facets=fixed).all()
        free=np.setdiff1d(np.arange(basis.N),fixed)
        factor=splu(K.tocsc()[free][:,free],permc_spec="MMD_AT_PLUS_A",options={"SymmetricMode":True})
        facets=mesh.facets_satisfying(lambda x: np.isclose(x[2],53.56-.71)
                                      &(np.hypot(x[0],x[1])>6.36),boundaries_only=True)
        face=FacetBasis(mesh,element,facets=facets,intorder=3)
        if not 14<face.dx.sum()<19:raise ValueError("Weld patch area")
        dofs=np.stack(basis.split_indices()); support=np.isin(dofs[0],fixed)
        support_xyz=basis.doflocs[:,dofs[0,support]].T
        stresses=[]; residual=0.
        for wrench in np.eye(6):
            rhs=ref.surface_load(face,wrench)
            disp=np.zeros(basis.N);disp[free]=factor.solve(rhs[free])
            reaction=(K@disp-rhs)[dofs[:,support]].T
            residual=max(residual,np.linalg.norm(reaction.sum(axis=0)+wrench[:3]),
                         np.linalg.norm(np.cross(support_xyz-[0,0,53.56],reaction).sum(axis=0)+wrench[3:]))
            eps=strain(basis.interpolate(disp).grad)
            sig=np.empty_like(eps)
            for ids,di in zip(cells,D): sig[:,ids,:]=np.einsum("ij,jkl->ikl",di,eps[:,ids,:])
            stresses.append(sig)
        if residual>2e-6:raise ValueError(f"reaction balance {residual}")
        stresses=np.asarray(stresses)
        del factor,K
        np.savez(cache, stresses=stresses, residual=residual)
    result=[]
    for row in loads:
        wrench=[float(row[k]) for k in ("Fx_N","Fy_N","Fz_N","Mx_Nmm","My_Nmm","Mz_Nmm")]
        sig=np.einsum("i,ijkl->jkl",wrench,stresses)
        sx,sy,sz,yz,xz,xy=sig
        vm=np.sqrt(.5*((sx-sy)**2+(sy-sz)**2+(sx-sz)**2)+3*(xy**2+yz**2+xz**2))
        for group,label,field in [(0,"Ti_vm",vm),(1,"tube_axial_abs",abs(sz)),(1,"tube_shear",np.hypot(yz,xz)),
                                 (2,"bond_zz_abs",abs(sz)),(2,"bond_cartesian_shear_norm",np.sqrt(yz**2+xz**2+xy**2)),
                                 (2,"bond_transverse_tension",np.maximum(0,np.maximum(sx,sy)))]:
            idx=cells[group]; w=basis.dx[idx].ravel();value=field[idx].ravel()
            result.append(dict(h=h,elems=mesh.nelements,adhesive_E_MPa=adh_mod,tube_Ez_MPa=axial_mod,
                          port=row["port"],wrench_selected_by=row["metric"],metric=label,
                          vm_or_component_peak_MPa=value.max(),p99_MPa=ref.weighted_quantile(value,w,.99),
                          p999_MPa=ref.weighted_quantile(value,w,.999),volume_mm3=w.sum(),equilibrium_residual=residual))
    # For every Gauss point, apply its stress operator to F and M=r cross F.
    # Its largest singular value is the exact maximum over a continuous gravity sphere.
    normal=np.eye(3)-np.ones((3,3))/3
    vm_map=np.zeros((6,6));vm_map[:3,:3]=normal*np.sqrt(1.5);vm_map[3:,3:]=np.eye(3)*np.sqrt(3.)
    maps=[(0,"Ti_vm",vm_map),(1,"CFRP_axial",np.eye(6)[2:3]),(1,"CFRP_interlaminar_shear",np.eye(6)[3:5]),
          (2,"adhesive_flank_shear_xface",np.eye(6)[[4,5]]),(2,"adhesive_flank_shear_yface",np.eye(6)[[3,5]]),
          (2,"adhesive_peel_xface",np.eye(6)[0:1]),(2,"adhesive_peel_yface",np.eye(6)[1:2])]
    for group,label,op in maps:
        indices=cells[group];w=basis.dx[indices].ravel()
        H=np.einsum("ks,isnq->nqki",op,stresses[:,:,indices,:]).reshape(-1,len(op),6)
        coords=basis.global_coordinates()[:,indices,:].reshape(3,-1)
        def norm(A: np.ndarray) -> np.ndarray:
            if A.shape[1]==1: return np.linalg.norm(A[:,0,:],axis=1)
            B=np.einsum("nki,nkj->nij",A,A)
            return np.sqrt(np.maximum(0.,np.linalg.eigvalsh(B)[:,-1]))
        slope=norm(H[:,:,3:])
        for row in cuts:
            x,y,z=[float(row[k]) for k in ("cx_mm","cy_mm","cz_mm")]
            skew=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
            q=float(row["weight_factored_N"])*(norm(H[:,:,:3]+H[:,:,3:]@skew)+uncertainty*slope)
            pt=coords[:,q.argmax()]
            extremes.append(dict(h_mm=h,tets=mesh.nelements,E_adh_MPa=adh_mod,E_tube_z_MPa=axial_mod,
                            port=row["port"],side=row["side"],metric=label,peak_upper_MPa=q.max(),
                            p99_upper_MPa=ref.weighted_quantile(q,w,.99),p999_upper_MPa=ref.weighted_quantile(q,w,.999),
                            above_828_volume_fraction=w[q>828.].sum()/w.sum() if group==0 else "",
                            peak_x_mm=pt[0],peak_y_mm=pt[1],peak_z_pitch_mm=pt[2]))
    return result


def main() -> None:
    with (HERE/"port_strength.csv").open() as f:
        cases=[r for r in csv.DictReader(f) if r["case"]=="two_module" and r["metric"] in
               ("face_bend_Nmm","key_vm_upper_MPa","one_stud_tension_N","one_stud_tangential_N")]
    rows=[];extremes=[]
    with (HERE/"cut_frames.csv").open() as f:
        cuts=[r for r in csv.DictReader(f) if r["case"]=="two_module"]
    uncertainty=json.loads((HERE/"assumptions.json").read_text())["center_uncertainty_mm"]+json.loads(
        (HERE/"mass_and_inputs.json").read_text())["active_passive_com_shift_bound_mm"]
    for h in (.92,.72,.58):
        mesh,groups=mesh_joint(h)
        variants=[(2700.,34000.)]
        if h==.72:variants.extend([(1600.,28000.),(3400.,40000.)])
        for ea,ec in variants:
            rows.extend(solve(h,mesh,groups,ea,ec,cases,extremes,cuts,uncertainty))
            print(h,mesh.nelements,ea,ec,flush=True)
    with (HERE/"bonded_joint.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    with (HERE/"bonded_all_attitudes.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=extremes[0]);w.writeheader();w.writerows(extremes)
    paths=[TI,TUBE,HERE/"port_strength.csv",HERE/"cut_frames.csv",HERE/"mass_and_inputs.json",HERE/"assumptions.json"]
    (HERE/"bonded_inputs.json").write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},indent=2)+"\n")


if __name__=="__main__":
    main()
