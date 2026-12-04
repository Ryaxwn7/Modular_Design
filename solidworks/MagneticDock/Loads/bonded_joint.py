"""Compliant three-material joint. Uniformly perfect flank bonding, open tube rim."""
from __future__ import annotations
import argparse
import csv
import hashlib
import json
from pathlib import Path
import tempfile
import numpy as np
import gmsh
from skfem import Basis, BilinearForm, ElementTetP2, ElementVector, FacetBasis, MeshTet
from back_body_fem import HERE, ref, weld_facets, factor_spd

TI = HERE.parent/"Geometry/Parts/back_body.step"
TUBE = HERE.parent/"Geometry/ModifiedTube/lower_tube.step"

def plug_inputs():
    return sorted(TI.parent.glob("hub_plug_weld_*.step")) if (TI.parent/"rim_laser_weld.step").exists() else []


def mesh_joint(h: float, offset: tuple[float,float], clamp_z: float=36.10,
               back_part=TI,weld_plugs=None) -> tuple:
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0)
        gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ
        ti=occ.importShapes(str(back_part))
        plugs_to_use=plug_inputs() if weld_plugs is None else weld_plugs
        if plugs_to_use:
            plugs=[s for path in plugs_to_use for s in occ.importShapes(str(path))]
            lower=occ.addBox(-7.,-7.,40.,14.,14.,12.85)
            plugs,_=occ.intersect(plugs,[(3,lower)])
            ti,_=occ.fuse(ti,plugs)
            if len(ti)!=1: raise ValueError("Plug roots are disconnected from the body")
        tube=occ.importShapes(str(TUBE))
        dx,dy=offset
        occ.translate(tube,dx,dy,0.)
        # Leave a small separation at the shoulder so the clamp and carbon cannot transfer
        # tensile load directly through a coincident tube end. Bond ends before the mouth chamfer.
        keep=occ.addBox(-5,-6,clamp_z,7,7,51.35-clamp_z)
        tube,_=occ.intersect(tube,[(3,keep)])
        inner=occ.addBox(-3.2+dx,-4.45+dy,44.50,2.4,2.4,6.65)
        outer_blank=occ.addBox(-4.1,-5.35,44.,4.20,4.20,7.35)
        tube_envelope=occ.addBox(-4.+dx,-5.25+dy,43.99,4.,4.,7.37)
        outer,_=occ.cut([(3,outer_blank)],[(3,tube_envelope)])
        # Project the actual Ti socket walls into the bond gap; a gear-clearance window
        # must leave an opening in both the socket and its adhesive film.
        envelope=occ.addBox(-4.75,-6.,44.,5.50,5.50,7.35)
        socket_copy,_=occ.intersect(occ.copy(ti),[(3,envelope)])
        occ.dilate(socket_copy,-2.,-3.25,0.,.935,.935,1.)
        outer,_=occ.intersect(outer,socket_copy)
        _, associations=occ.fragment(ti+tube,[(3,inner)]+outer)
        tags=[{i for dim,i in row if dim==3} for row in associations]
        if len(tags)<4 or tags[0]&tags[1]: raise ValueError(f"Ti/CFRP volume overlap {tags}")
        inner_glue=tags[2]-tags[0]-tags[1]
        outer_glue=set.union(*tags[3:])-tags[0]-tags[1]
        if not inner_glue or not outer_glue or inner_glue&outer_glue: raise ValueError(f"Adhesive set {tags}")
        if not 10.<sum(occ.getMass(3,i) for i in outer_glue)<12.10:
            raise ValueError("Outer bond volume")
        occ.synchronize()
        def boundary(group):
            return {i for i_dim,i in gmsh.model.getBoundary([(3,i) for i in group],combined=True,oriented=False) if i_dim==2}
        ti_faces,tube_faces=map(boundary,tags[:2])
        for film,minimum in ((inner_glue,54.),(outer_glue,110.)):
            skin=boundary(film)
            for substrate in (ti_faces,tube_faces):
                area=sum(occ.getMass(2,i) for i in skin&substrate)
                if area<minimum: raise ValueError(f"Unbonded face, area {area} < {minimum} mm²")
        tags=tags[:2]+[inner_glue|outer_glue]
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
          extremes: list, cuts: list, uncertainty: float,offset: tuple,clamp_z: float=36.10,rim=None) -> list:
    element=ElementVector(ElementTetP2())
    basis=Basis(mesh,element,intorder=2)
    D=[elastic(114000.,114000.,.34,.34,114000./2.68),elastic(10000.,axial_mod,.30,.27,4200.),
       elastic(adh_mod,adh_mod,.35,.35,adh_mod/2.70)]
    cells=[np.flatnonzero(groups==i) for i in range(3)]
    cache_dir = Path(tempfile.gettempdir()) / "magdock-fem-cache"
    cache_dir.mkdir(exist_ok=True)
    stamp = hashlib.sha256(b"fem-v5"+(str(rim).encode() if rim else b"")+groups.tobytes()+mesh.p.tobytes()+mesh.t.tobytes()).hexdigest()[:20]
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
        fixed=mesh.facets_satisfying(lambda x: np.isclose(x[2],clamp_z),boundaries_only=True)
        fixed=basis.get_dofs(facets=fixed).all()
        if len(fixed)<9:raise ValueError(f"No physical tube clamp section at {clamp_z} mm")
        free=np.setdiff1d(np.arange(basis.N),fixed)
        factor=factor_spd(K.tocsc()[free][:,free])
        if rim:
            z,inner,outer,area=rim
            facets=mesh.facets_satisfying(lambda x: np.isclose(x[2],z,atol=1e-6) &
                          (np.hypot(x[0],x[1])>inner-.06)&(np.hypot(x[0],x[1])<outer+.01),boundaries_only=True)
            area_limits=(.975*area,1.025*area)
        else:
            facets,area_limits=weld_facets(mesh)
        face=FacetBasis(mesh,element,facets=facets,intorder=3)
        if not area_limits[0]<face.dx.sum()<area_limits[1]:raise ValueError(f"Weld patch area {face.dx.sum()}")
        dofs=np.stack(basis.split_indices()); support=np.isin(dofs[0],fixed)
        support_xyz=basis.doflocs[:,dofs[0,support]].T
        stresses=[]; residual=0.
        for wrench in np.eye(6):
            rhs=ref.surface_load(face,wrench)
            disp=np.zeros(basis.N);disp[free]=factor(rhs[free])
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
                          tube_dx_mm=offset[0],tube_dy_mm=offset[1],
                          port=row["port"],wrench_selected_by=row["metric"],metric=label,
                          vm_or_component_peak_MPa=value.max(),p99_MPa=ref.weighted_quantile(value,w,.99),
                          p999_MPa=ref.weighted_quantile(value,w,.999),volume_mm3=w.sum(),equilibrium_residual=residual))
    # For every Gauss point, apply its stress operator to F and M=r cross F.
    # Its largest singular value is the exact maximum over a continuous gravity sphere.
    normal=np.eye(3)-np.ones((3,3))/3
    vm_map=np.zeros((6,6));vm_map[:3,:3]=normal*np.sqrt(1.5);vm_map[3:,3:]=np.eye(3)*np.sqrt(3.)
    maps=[(0,"Ti_vm",vm_map),(1,"CFRP_axial",np.eye(6)[2:3]),(1,"CFRP_interlaminar_shear",np.eye(6)[3:5]),
          (1,"CFRP_transverse_stress_norm",np.eye(6)[[0,1,5]]*np.array([[1.],[1.],[np.sqrt(2.)]])),
          (2,"adhesive_flank_shear_xface",np.eye(6)[[4,5]]),(2,"adhesive_flank_shear_yface",np.eye(6)[[3,5]]),
          (2,"adhesive_peel_xface",np.eye(6)[0:1]),(2,"adhesive_peel_yface",np.eye(6)[1:2]),
          (1,"CFRP_quadratic_index",np.diag([1/18,1/18,1/200,1/30,1/30,np.sqrt(2.)/18])),
          (2,"adhesive_xface_index",np.eye(6)[[0,4,5]]/np.array([[37.],[32.],[32.]])),
          (2,"adhesive_yface_index",np.eye(6)[[1,3,5]]/np.array([[37.],[32.],[32.]]))]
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
            extremes.append(dict(h_mm=h,tets=mesh.nelements,clamp_z_mm=clamp_z,E_adh_MPa=adh_mod,E_tube_z_MPa=axial_mod,
                            tube_dx_mm=offset[0],tube_dy_mm=offset[1],
                            port=row["port"],side=row["side"],metric=label,peak_upper_MPa=q.max(),
                            p99_upper_MPa=ref.weighted_quantile(q,w,.99),p999_upper_MPa=ref.weighted_quantile(q,w,.999),
                            above_828_volume_fraction=w[q>828.].sum()/w.sum() if group==0 else "",
                            peak_x_mm=pt[0],peak_y_mm=pt[1],peak_z_pitch_mm=pt[2]))
    return result


def main(candidate=None) -> None:
    folder=candidate or HERE
    settings=folder/("candidate_assumptions.json" if candidate else "assumptions.json")
    back,plugs,rim=TI,plug_inputs(),None
    extra=[]
    if candidate:
        inputs=folder/"cad_inputs.json"
        cad=json.loads(inputs.read_bytes())
        def source(name):
            path=HERE.parent/cad[name]["path"]
            if hashlib.sha256(path.read_bytes()).hexdigest()!=cad[name]["sha256"]:
                raise ValueError("Changed candidate part: "+name)
            return path
        back=source("back_body")
        plugs=[source("hub_plug_weld_"+str(i)) for i in range(1,7)]
        band=source("rim_laser_weld")
        gmsh.initialize()
        try:
            gmsh.option.setNumber("General.Terminal",0)
            occ=gmsh.model.occ
            solid=occ.importShapes(str(band))[0];occ.synchronize()
            flat=[]
            for dim,tag in gmsh.model.getBoundary([solid],oriented=False):
                box=gmsh.model.getBoundingBox(dim,tag)
                if box[5]-box[2]<1e-5:
                    flat.append(((box[2]+box[5])/2,max(box[3],box[4]),occ.getMass(dim,tag)))
            ends={}
            for z,edge,area in flat:
                # STEP can retain the circle between the original band and an
                # inboard fusion extension as a partition on each plane end.
                key=round(z,6)
                prior_outer,prior_area=ends.get(key,(0.,0.))
                ends[key]=max(edge,prior_outer),prior_area+area
            if len(ends)!=2:raise ValueError("Expected two plane ends on the annular weld")
            z,other=sorted(ends)
            outer,area=ends[z]
            if not np.allclose(ends[z],ends[other],rtol=1e-6) or not np.isclose(
                    occ.getMass(*solid),area*(other-z),rtol=1e-5):
                raise ValueError("Weld solid is not a constant-section band")
            inner=np.sqrt(outer**2-area/np.pi)
            rim=tuple(map(float,(z,inner,outer,area)))
        finally:gmsh.finalize()
        extra=[inputs,band,Path(__file__)]
    paths=[back,TUBE,folder/"port_strength.csv",folder/"cut_frames.csv",folder/"mass_and_inputs.json",settings,HERE/"tube_material.json",*plugs,*extra]
    hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    with (folder/"port_strength.csv").open() as f:
        cases=[r for r in csv.DictReader(f) if r["case"]=="two_module" and r["metric"] in
               ("face_bend_Nmm","key_vm_upper_MPa","one_stud_tension_N","one_stud_tangential_N")]
    rows=[];extremes=[]
    with (folder/"cut_frames.csv").open() as f:
        cuts=[r for r in csv.DictReader(f) if r["case"]=="two_module"]
    uncertainty=json.loads(settings.read_text())["center_uncertainty_mm"]+json.loads(
        (folder/"mass_and_inputs.json").read_text())["active_passive_com_shift_bound_mm"]
    tube=json.loads((HERE/"tube_material.json").read_text())
    e_lo=tube["room_dry_axial_compressive_modulus_MPa"];e_hi=tube["room_dry_axial_tensile_modulus_MPa"]
    levels=[(.92,(0.,0.),36.10),(.72,(0.,0.),36.10),(.58,(0.,0.),36.10),(.72,(0.,0.),40.)]
    levels.extend((.92,(dx,dy),36.10) for dx in (-.025,.025) for dy in (-.025,.025))
    for h,offset,clamp_z in levels:
        mesh,groups=mesh_joint(h,offset,clamp_z,back,plugs)
        variants=[(2700.,e_lo)]
        if h==.72 and clamp_z==36.10:
            variants.extend([(1600.,e_lo),(3400.,e_lo),(1600.,e_hi),(3400.,e_hi),(2700.,e_hi)])
        for ea,ec in variants:
            rows.extend(solve(h,mesh,groups,ea,ec,cases,extremes,cuts,uncertainty,offset,clamp_z,rim))
            print(h,mesh.nelements,ea,ec,offset,flush=True)
    if any(hashes[p.name]!=hashlib.sha256(p.read_bytes()).hexdigest() for p in paths):
        raise ValueError("Input changed during calculation")
    with (folder/"bonded_joint.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    with (folder/"bonded_all_attitudes.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=extremes[0]);w.writeheader()
        w.writerows(r for r in extremes if not r["metric"].endswith("_index"))
    interactions=[]
    for r in extremes:
        if r["metric"].endswith("_index"):
            interactions.append({k.removesuffix("_MPa") if k in ("peak_upper_MPa","p99_upper_MPa","p999_upper_MPa") else k:v
                                 for k,v in r.items() if k!="above_828_volume_fraction"})
    with (folder/"joint_interaction.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=interactions[0]);w.writeheader();w.writerows(interactions)
    (folder/"bonded_inputs.json").write_text(json.dumps(hashes,indent=2)+"\n")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--candidate-load-dir",type=Path)
    main(parser.parse_args().candidate_load_dir)
