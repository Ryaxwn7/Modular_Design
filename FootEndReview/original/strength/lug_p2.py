"""P2 tetrahedral screen of the OE twin-pin lug and shank, N and mm."""
from pathlib import Path
import csv,hashlib,json,math,sys
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(OUT.parents[1]/"strength"))
from backbone_fem import (np,gmsh,Basis,FacetBasis,MeshTet,ElementTetP2,ElementVector,
    linear_elasticity,operator_norm,factor_spd,ref)
from scipy.sparse import coo_matrix, bmat
STEP=OUT.parent/"oe_head_spine.step"
PIN_X=-2.
PIN_Z=[14.,22.]
R_PIN=1.35
CUT=43.5

def mesh_lug(h):
    gmsh.initialize()
    try:
        for name,v in {"General.Terminal":0,"General.NumThreads":1,"Mesh.MeshSizeMax":h,
                       "Mesh.MeshSizeMin":.18,"Mesh.MeshSizeFromCurvature":20}.items():
            gmsh.option.setNumber(name,v)
        occ=gmsh.model.occ;sh=occ.importShapes(str(STEP))
        clip=occ.addBox(-50,-50,-5,100,100,CUT+5)
        cut,_=occ.intersect(sh,[(3,clip)]);occ.synchronize()
        assert len(cut)==1
        volume=occ.getMass(*cut[0])
        gmsh.model.mesh.generate(3)
        ids,coords,_=gmsh.model.mesh.getNodes();order=np.argsort(ids)
        def idx(keys):return order[np.searchsorted(ids[order],keys)]
        types,_,c=gmsh.model.mesh.getElements(3);assert list(types)==[4]
        mesh=MeshTet(coords.reshape(-1,3).T,idx(c[0]).reshape(-1,4).T)
        ext=mesh.boundary_facets();pins=[[],[]]
        for _,tag in gmsh.model.getEntities(2):
            if gmsh.model.getType(2,tag)!="Cylinder":continue
            keys,p,_=gmsh.model.mesh.getNodes(2,tag,includeBoundary=True);p=p.reshape(-1,3)
            for i,z in enumerate(PIN_Z):
                if len(p) and np.max(np.abs(np.hypot(p[:,0]-PIN_X,p[:,2]-z)-R_PIN))<1e-4:
                    mask=np.zeros(len(ids),bool);mask[idx(keys)]=True
                    pins[i].extend(ext[np.all(mask[mesh.facets[:,ext]],axis=0)])
        assert min(map(len,pins))>8
        cap=mesh.facets_satisfying(lambda x:np.isclose(x[2],CUT,atol=2e-6),boundaries_only=True)
        assert len(cap)>4
        return mesh,cap,pins,volume
    finally:gmsh.finalize()

def solve(h):
    mesh,cap,pins,vol=mesh_lug(h)
    e=ElementVector(ElementTetP2());basis=Basis(mesh,e,intorder=2);face=FacetBasis(mesh,e,facets=cap,intorder=3)
    E,nu=114000.,.34;mu=E/(2*(1+nu));lam=E*nu/((1+nu)*(1-2*nu))
    K=linear_elasticity(lam,mu).assemble(basis).tocsc();weight=basis.dx.ravel()
    assert abs(face.dx.sum()-16)<.001 and abs(weight.sum()/vol-1)<.015
    xyz=basis.global_coordinates().reshape(3,-1).T;dof=np.stack(basis.split_indices())
    pinned=[basis.get_dofs(facets=np.asarray(f)).all() for f in pins]
    fixed=np.concatenate(pinned);free=np.setdiff1d(np.arange(basis.N),fixed)
    # Pin centres retained at both lug cheeks. Each tied bore can spin about its own pin axis,
    # x/z/u edges follow a rigid bore without prescribing the wall's circumferential torque.
    spin=np.zeros((basis.N,2))
    for i,z in enumerate(PIN_Z):
        for direction in (0,2):
            j=np.intersect1d(dof[direction],pinned[i])
            spin[j,i]=basis.doflocs[2,j]-z if direction==0 else -(basis.doflocs[0,j]-PIN_X)
    coupling=coo_matrix(spin).tocsc();Ks=K@coupling
    S=bmat([[K[free][:,free],Ks[free]],[Ks[free].T,coupling.T@Ks]],format="csc");solver=factor_spd(S)
    G=[];U=[];err=0.;torq=0
    for w in np.eye(6):
        rhs=ref.surface_load(face,w);d=solver(np.r_[rhs[free],coupling.T@rhs]);u=spin@d[-2:];u[free]=d[:-2]
        reac=K@u-rhs;nodal=reac[dof].T
        mom=np.cross(basis.doflocs[:,dof[0]].T-[0,0,53.56],nodal).sum(0)
        err=max(err,np.linalg.norm(nodal.sum(0)+w[:3]),np.linalg.norm(mom+w[3:]))
        torq=max(torq,np.abs(coupling.T@reac).max())
        grad=basis.interpolate(u).grad.reshape(3,3,-1)
        dev=mu*(grad+grad.swapaxes(0,1))-2*mu*np.eye(3)[:,:,None]*np.trace(grad)/3
        G.append(np.sqrt(1.5)*dev.reshape(9,-1));U.append(u[dof])
    assert err<1e-5 and torq<1e-5
    G=np.asarray(G);U=np.asarray(U)
    unit=np.column_stack([np.eye(3),np.cross([0,0,-99.91],np.eye(3))]);rows=[]
    for mass in [.3,.6]:
        W=mass*9.80665*1.5
        for name in ["all_neutralCOM","all_COM5","cone5_COM5","one_flat_land"]:
            def bound(a):
                response=np.einsum("ij,jkn->ikn",unit,a)
                if name=="one_flat_land":return W*(np.linalg.norm(a[2],axis=0)+.5*operator_norm(a[:2])+9.88*math.hypot(1,.5)*operator_norm(a[3:]))
                if name=="cone5_COM5":
                    val=np.linalg.norm(response[2],axis=0)+math.sin(math.radians(5))*operator_norm(response[:2])
                else:val=operator_norm(response)
                err=0. if name=="all_neutralCOM" else 5.15*operator_norm(a[3:])
                return W*(val+err)
            stress=bound(G);u=bound(U);i=int(np.argmax(stress))
            away=(xyz[:,2]<CUT-1)
            for z in PIN_Z:away&=np.hypot(xyz[:,0]-PIN_X,xyz[:,2]-z)>R_PIN+1
            rows.append(dict(mass_kg=mass,case=name,h_mm=h,elements=mesh.nelements,dofs=basis.N,
                cut_area_mm2=face.dx.sum(),cad_volume_mm3=vol,mesh_volume_mm3=weight.sum(),max_vm_MPa=stress[i],
                peak_xyz_mm=xyz[i].tolist(),p99_vm_MPa=ref.weighted_quantile(stress,weight,.99),
                excluding_pin_and_cut_vm_MPa=stress[away].max(),displacement_mm=u.max(),max_six_unit_residual=err,
                max_six_unit_pin_spin_reaction_Nmm=torq))
    return rows

if __name__=="__main__":
    rows=[];digest=hashlib.sha256(STEP.read_bytes()).hexdigest()
    for h in [1.,.65,.42]:
        rows+=solve(h)
        for row in rows:row["source_sha256"]=digest
        with (OUT/"lug_p2.csv").open("w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
        print(h,round(rows[-3]["max_vm_MPa"],2),flush=True)
    assert hashlib.sha256(STEP.read_bytes()).hexdigest()==digest
