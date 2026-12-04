"""Independent cut model of the distal housing. Apply the port wrench on the actual outer weld land."""
import csv,hashlib,json,sys
from pathlib import Path
from backbone_fem import (np,gmsh,Basis,FacetBasis,MeshTet,ElementTetP2,ElementVector,
                         linear_elasticity,factor_spd,ref,operator_norm,HERE,FACE_Z,W,COM_RADIUS_MM)
def run(step,h,face_radius_mm=FACE_Z,check_distal_cog=False):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0);gmsh.option.setNumber("General.NumThreads",1)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature",12)
        gmsh.option.setNumber("Mesh.MeshSizeMax",h);gmsh.option.setNumber("Mesh.MeshSizeMin",.09)
        o=gmsh.model.occ;full=o.importShapes(str(step));cutz=38.5
        bodies,_=o.intersect(full,[(3,o.addBox(-40,-40,cutz,80,80,50))]);o.synchronize()
        assert len(bodies)==1
        vol=o.getMass(*bodies[0]);gmsh.model.mesh.generate(3)
        ids,coords,_=gmsh.model.mesh.getNodes();order=np.argsort(ids)
        types,_,connect=gmsh.model.mesh.getElements(3);assert list(types)==[4]
        mesh=MeshTet(coords.reshape(-1,3).T,order[np.searchsorted(ids[order],connect[0])].reshape(-1,4).T)
    finally:gmsh.finalize()
    element=ElementVector(ElementTetP2());basis=Basis(mesh,element,intorder=2)
    xyz=basis.global_coordinates().reshape(3,-1).T;weight=basis.dx.ravel()
    free_boundary=mesh.boundary_facets()
    def face(cond):
        ids=free_boundary[np.all(cond(mesh.p[:,mesh.facets[:,free_boundary]]),axis=0)]
        if not len(ids):raise ValueError("Empty boundary facet set")
        return ids
    clamp=face(lambda p:np.isclose(p[2],cutz,atol=.00001))
    band=face(lambda p:np.isclose(p[2],52.7,atol=.00001)&(np.hypot(p[0],p[1])>6.299))
    facebasis=FacetBasis(mesh,element,facets=band,intorder=3)
    area=facebasis.dx.sum();assert 17<area<22,area
    assert abs(weight.sum()/vol-1)<.03
    E,nu=114000.,.34;mu=E/(2*(1+nu));lam=E*nu/((1+nu)*(1-2*nu))
    K=linear_elasticity(lam,mu).assemble(basis).tocsc()
    fixed=basis.get_dofs(facets=clamp).all();free=np.setdiff1d(np.arange(basis.N),fixed)
    solve=factor_spd(K[free][:,free])
    dof=np.stack(basis.split_indices());points=basis.doflocs[:,dof[0]].T
    def evaluate(fb,w):
        rhs=ref.surface_load(fb,w);u=np.zeros(basis.N);u[free]=solve(rhs[free])
        reac=(K@u-rhs)[dof].T;F=reac.sum(0);M=np.cross(points-[0,0,53.56],reac).sum(0)
        assert np.linalg.norm(F+w[:3])<1e-4 and np.linalg.norm(M+w[3:])<1e-4
        g=basis.interpolate(u).grad.reshape(3,3,-1);dev=mu*(g+g.swapaxes(0,1))-2*mu*np.eye(3)[:,:,None]*np.trace(g)/3
        return (np.sqrt(1.5)*dev).reshape(9,-1)
    rows=[]
    def record(name,stress):
        # Report values including all quadrature points; p99 is diagnostic only.
        q=int(np.argmax(stress));rows.append(dict(case=name,mesh_max_mm=h,tets=mesh.nelements,dofs=basis.N,
                    solid_volume_mm3=vol,mesh_volume_mm3=weight.sum(),rim_band_mm2=area,
                    vm_upper_MPa=stress[q],p99_vm_MPa=ref.weighted_quantile(stress,weight,.99),
                    max_xyz_mm=xyz[q].tolist(),simultaneous_wrench_N_Nmm="",away_from_clamp_vm_MPa=stress[xyz[:,2]>cutz+1].max()))
    G=np.array([evaluate(facebasis,w) for w in np.eye(6)])
    unit=np.column_stack([np.eye(3),np.cross([0,0,-face_radius_mm],np.eye(3))])
    T=np.einsum("ij,jkn->ikn",unit,G)
    cog=(COM_RADIUS_MM+.15)*operator_norm(G[3:])
    # One realizable direction at zero COM offset for the nominal machine envelope.
    nominal = W*operator_norm(T)
    ix = int(nominal.argmax()); _,sv,directions = np.linalg.svd(T[:,:,ix],full_matrices=False)
    # Rows of T are force components; left singular vector selects local gravity direction.
    g = np.linalg.svd(T[:,:,ix],full_matrices=False)[0][:,0]
    applied = (W*g)@unit
    check = np.linalg.norm(np.einsum("i,ijk->jk",applied,G),axis=0)
    record("realizable_gravity_600g_zero_cog",check)
    rows[-1]["simultaneous_wrench_N_Nmm"] = applied.tolist()
    if check_distal_cog:
        # Feasible COM offset of 5 mm away from the interface, rather than independent wrench bounds.
        span=np.column_stack([np.eye(3),np.cross([0,0,-face_radius_mm-COM_RADIUS_MM],np.eye(3))])
        trial=np.einsum("ij,jkn->ikn",span,G)
        idx=int(operator_norm(trial).argmax())
        d=np.linalg.svd(trial[:,:,idx],full_matrices=False)[0][:,0]
        wrench=(W*d)@span
        record("realizable_gravity_COM_5mm_away",np.linalg.norm(np.einsum("i,ijk->jk",wrench,G),axis=0))
        rows[-1]["simultaneous_wrench_N_Nmm"]=wrench.tolist()
    record("all_gravity_rim",W*(operator_norm(T)+cog))
    record("5deg_gravity_rim",W*(np.linalg.norm(T[2],axis=0)+np.sin(np.radians(5))*operator_norm(T[:2])+cog))
    record("supported_rim",8*np.linalg.norm(G[2],axis=0)+2*operator_norm(G[:2])+20*operator_norm(G[3:5])+10*np.linalg.norm(G[5],axis=0))
    del G,T
    top_z=mesh.p[2].max()
    for angle in [0,120,240]:
        radial=np.array([np.cos(np.radians(angle)),np.sin(np.radians(angle))])
        inds=face(lambda p:np.isclose(p[2],top_z,atol=.00001)&((p[:2]*radial[:,None,None]).sum(0)>6))
        fb=FacetBasis(mesh,element,facets=inds,intorder=3);A=fb.dx.sum()
        assert 4.8<A<5.5,A
        pc=fb.global_coordinates().reshape(3,-1)@fb.dx.ravel()/A
        # Uniform normal plus shear on one complete pad face. A separate strip check addresses edge loading.
        G=np.array([evaluate(fb,np.r_[f,np.cross(pc-[0,0,53.56],f)]) for f in np.eye(3)])
        record(f"full_one_pad_{angle}",W*(np.linalg.norm(G[2],axis=0)+.5*operator_norm(G[:2])))
    return rows

if __name__=="__main__":
    f=Path(sys.argv[1]);records=[]
    for h in map(float,sys.argv[2:]):
        records.extend(run(f,h))
        with (HERE/"housing_fem.csv").open("w",newline="",encoding="utf-8-sig") as stream:
            w=csv.DictWriter(stream,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
        print([(r["case"],round(r["vm_upper_MPa"],2)) for r in records[-6:]],flush=True)
    (HERE/"housing_geometry.json").write_text(json.dumps(dict(file=f.name,sha256=hashlib.sha256(f.read_bytes()).hexdigest()),indent=2))
