"""Directional bench-load screening of the R29 fork above its two original side arms, N and mm."""
import csv
import hashlib
import itertools
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/"strength"))
from backbone_fem import (np, gmsh, MeshTet, Basis, ElementVector, ElementTetP2,
                          FacetBasis, linear_elasticity, factor_spd, ref)

SOURCE = HERE/"r29_oe_fork.step"
CUT = 18.
PIN_X = -2.
PIN_Z = (43.65, 51.65)
PORT = np.array([0., 0., 83.21])


def mesh_fork(h):
    gmsh.initialize()
    try:
        for key, val in {"General.Terminal":0, "General.NumThreads":1,
                         "Mesh.MeshSizeMax":h, "Mesh.MeshSizeMin":.2,
                         "Mesh.MeshSizeFromCurvature":16}.items():
            gmsh.option.setNumber(key,val)
        occ = gmsh.model.occ
        src = occ.importShapes(str(SOURCE))
        clip = occ.addBox(-45,-45,CUT,90,90,70)
        solids,_ = occ.intersect(src,[(3,clip)])
        occ.synchronize()
        assert len(solids)==1
        vol = occ.getMass(*solids[0])
        gmsh.model.mesh.generate(3)
        tags,xyz,_ = gmsh.model.mesh.getNodes()
        order = np.argsort(tags)
        types,_,conn = gmsh.model.mesh.getElements(3)
        assert list(types)==[4]
        mesh = MeshTet(xyz.reshape(-1,3).T,order[np.searchsorted(tags[order],conn[0])].reshape(-1,4).T)
        ext = mesh.boundary_facets()
        walls = {}
        for _,face in gmsh.model.getEntities(2):
            if gmsh.model.getType(2,face)!="Cylinder":
                continue
            nodes,pts,_ = gmsh.model.mesh.getNodes(2,face,includeBoundary=True)
            pts = pts.reshape(-1,3)
            for z in PIN_Z:
                if len(pts) and np.max(abs(np.hypot(pts[:,0]-PIN_X,pts[:,2]-z)-1.375))<1e-4:
                    used=np.zeros(len(tags),bool)
                    used[order[np.searchsorted(tags[order],nodes)]]=True
                    key=(z, "thin" if pts[:,1].mean() < -3 else "thick")
                    walls.setdefault(key,[]).extend(ext[np.all(used[mesh.facets[:,ext]],axis=0)])
        assert len(walls)==4 and min(map(len,walls.values()))>=12
        clamp=mesh.facets_satisfying(lambda q:np.isclose(q[2],CUT,atol=1e-5),boundaries_only=True)
        assert len(clamp)>8
        return mesh,clamp,walls,vol
    finally:
        gmsh.finalize()


def solve(h):
    mesh,clamp,walls,vol = mesh_fork(h)
    elem = ElementVector(ElementTetP2())
    basis = Basis(mesh,elem,intorder=2)
    locked = basis.get_dofs(facets=clamp).all()
    free = np.setdiff1d(np.arange(basis.N),locked)
    dof = np.stack(basis.split_indices())
    nodes = basis.doflocs[:,dof[0]].T
    weights = basis.dx.ravel()
    assert abs(weights.sum()/vol-1)<.015
    q = basis.global_coordinates().reshape(3,-1).T
    geom = json.loads((HERE/"geometry.json").read_bytes())["mass_estimate"]
    with (HERE/"moving_parts_mass.csv").open(encoding="utf-8-sig",newline="") as f:
        fork_rec=next(r for r in csv.DictReader(f) if r["part"]=="R29_OE_PA12_fork")
    fork_center=np.array([float(fork_rec["com_"+d+"_pitch_mm"]) for d in "xyz"])
    records=[]
    for material,E,nu in [("PA12_assumed",1650.,.39),("7075T6_assumed",71700.,.33)]:
        volume=json.loads((HERE/"geometry.json").read_bytes())["adapter_volume_mm3"]
        delta_m = 0. if material=="PA12_assumed" else volume*(.00281-.00103)
        mass=geom["total_mass_g"]+delta_m
        center=(geom["total_mass_g"]*np.array(geom["com_pitch_mm"])+delta_m*fork_center)/mass
        cases=[("moving_group_gravity_x",mass*.00980665,0.,0.,center)]
        cases.extend(("fixture_plane",fx,fz,my,PORT) for fx,fz,my in itertools.product([-2.,2.],[-8.,8.],[-20.,20.]))
        mu=E/(2*(1+nu))
        lam=E*nu/((1+nu)*(1-2*nu))
        K=linear_elasticity(lam,mu).assemble(basis).tocsc()
        inverse=factor_spd(K[free][:,free])
        for name,fx,fz,my,origin in cases:
            zmid=sum(PIN_Z)/2
            couple=(my+(origin[2]-zmid)*fx-(origin[0]-PIN_X)*fz)/(PIN_Z[1]-PIN_Z[0])
            for load_share in ("shared","thin_ear_only"):
                rhs=np.zeros(basis.N)
                applied_moment=np.zeros(3)
                for i,z in enumerate(PIN_Z):
                    pin_force=np.array([fx/2+(-1 if i==0 else 1)*couple,0.,fz/2])
                    for ear,y in (("thin",(-6.90-5.43)/2),("thick",(-1.07+.60)/2)):
                        if ear=="thick" and load_share=="thin_ear_only":
                            continue
                        f=pin_force/(2 if load_share=="shared" else 1)
                        pin=np.array([PIN_X,y,z])
                        ids=np.array(walls[z,ear])
                        centers=mesh.p[:,mesh.facets[:,ids]].mean(1).T
                        half=ids[(centers-pin)@f>0.]
                        face=FacetBasis(mesh,elem,facets=half,intorder=3)
                        # Distributed resultant on the loaded half bore. No pin-axis force.
                        rhs+=ref.surface_load(face,np.r_[f,np.cross(pin-[0,0,53.56],f)])
                        applied_moment+=np.cross(pin-origin,f)
                assert abs(applied_moment[1]-my)<1e-7
                u=np.zeros(basis.N)
                u[free]=inverse(rhs[free])
                reaction=(K@u-rhs)[dof].T
                resid_f=np.linalg.norm(reaction.sum(0)+[fx,0,fz])
                resid_m=np.linalg.norm(np.cross(nodes-origin,reaction).sum(0)+applied_moment)
                assert max(resid_f,resid_m)<1e-5
                g=basis.interpolate(u).grad.reshape(3,3,-1)
                dev=mu*(g+g.swapaxes(0,1))-2*mu*np.eye(3)[:,:,None]*np.trace(g)/3
                vm=np.sqrt(1.5*(dev**2).sum(axis=(0,1)))
                peak=int(vm.argmax())
                records.append(dict(material=material,E_MPa=E,nu=nu,case=name,load_share=load_share,Fx_N=fx,Fz_N=fz,My_Nmm=my,
                                    mesh_mm=h,tets=mesh.nelements,dofs=basis.N,clipped_volume_mm3=vol,
                                    peak_vm_MPa=vm[peak],p99_vm_MPa=ref.weighted_quantile(vm,weights,.99),
                                    peak_xyz_mm=q[peak].tolist(),max_u_mm=np.linalg.norm(u[dof],axis=0).max(),
                                    port_moment_xyz_Nmm=applied_moment.tolist(),force_residual_N=resid_f,moment_residual_Nmm=resid_m))
    return records


if __name__=="__main__":
    rows=[]
    digest=hashlib.sha256(SOURCE.read_bytes()).hexdigest()
    for size in (1.25,.80):
        rows.extend(solve(size))
        for row in rows:
            row["source_sha256"]=digest
        with (HERE/"fork_strength.csv").open("w",encoding="utf-8",newline="") as stream:
            writer=csv.DictWriter(stream,fieldnames=rows[0])
            writer.writeheader()
            writer.writerows(rows)
        print("Mesh",size,"cases",len(rows),flush=True)
