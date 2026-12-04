"""Local P2 land and root on the actual STEP; resultant on outer pad sector, free sides."""

import csv
import hashlib
import math
import os
import sys
from pathlib import Path
os.environ.setdefault("OPENBLAS_NUM_THREADS","1")
import gmsh
import numpy as np
from skfem import Basis, FacetBasis, MeshTet, ElementTetP2, ElementVector, LinearForm, asm
from skfem.models.elasticity import linear_elasticity

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0,str(ROOT/"solidworks/MagneticDock/Loads"))
from back_body_fem import factor_spd, ref

def land_mesh(step, deg, size):
    gmsh.initialize()
    try:
        for k,v in {"General.Terminal":0,"General.NumThreads":1,"Mesh.MeshSizeMin":size*.5,
                    "Mesh.MeshSizeMax":size,"Mesh.MeshSizeFromCurvature":20}.items():
            gmsh.option.setNumber(k,v)
        occ=gmsh.model.occ
        parts=occ.importShapes(str(step))
        occ.rotate(parts,0,0,0,0,0,1,-math.radians(deg))
        box=occ.addBox(6.20,-2.75,50.5,4.4,5.5,3.8)
        cropped,_=occ.intersect(parts,[(3,box)])
        land=[obj for obj in cropped if obj[0]==3 and occ.getBoundingBox(*obj)[3]>10.29]
        assert len(land)==1
        occ.remove([obj for obj in cropped if obj not in land],recursive=True)
        cropped=land
        volume=occ.getMass(*cropped[0])
        occ.synchronize()
        gmsh.model.mesh.generate(3)
        tags,xyz,_=gmsh.model.mesh.getNodes()
        order=np.argsort(tags)
        types,_,cells=gmsh.model.mesh.getElements(3)
        assert list(types)==[4]
        ix=order[np.searchsorted(tags[order],cells[0])].reshape(-1,4)
        mesh=MeshTet(xyz.reshape(-1,3).T,ix.T)
        return mesh,volume
    finally:
        gmsh.finalize()

def level(step, deg, size):
    mesh,vol=land_mesh(step,deg,size)
    fixed=mesh.facets_satisfying(lambda x:abs(x[0]-6.2)<1e-6,boundaries_only=True)
    loaded=mesh.facets_satisfying(lambda x:(abs(x[2]-53.96)<1e-6)&(x[0]>=9.8),boundaries_only=True)
    assert min(len(fixed),len(loaded))>=3
    elem=ElementVector(ElementTetP2());bas=Basis(mesh,elem,intorder=2);fb=FacetBasis(mesh,elem,facets=loaded,intorder=3)
    area=fb.dx.sum(); E=110000.;nu=.34;mu=E/(2*(1+nu));lam=E*nu/((1+nu)*(1-2*nu))
    K=linear_elasticity(lam,mu).assemble(bas).tocsc()
    nodes=np.stack(bas.split_indices());xyz=bas.doflocs[:,nodes[0]].T
    free=np.setdiff1d(np.arange(bas.N),bas.get_dofs(facets=fixed).all())
    factor=factor_spd(K[free][:,free])
    rows=[]
    for tangent in (0.,.5,-.5):
        F=.600*9.80665*1.5
        force=np.array([0.,tangent,-1.])*F
        @LinearForm
        def traction(v,w):
            return (v[1]*force[1]+v[2]*force[2])/area
        rhs=asm(traction,fb);u=np.zeros(bas.N);u[free]=factor(rhs[free])
        reaction=(K@u-rhs)[nodes].T
        err=np.linalg.norm(reaction.sum(0)+force)
        merr=np.linalg.norm(np.cross(xyz-[6.2,0,53.96],reaction+rhs[nodes].T).sum(0))
        assert err<1e-5 and merr<1e-5
        grad=bas.interpolate(u).grad.reshape(3,3,-1)
        dev=mu*(grad+grad.swapaxes(0,1))-2/3*mu*np.eye(3)[:,:,None]*np.trace(grad)
        vm=np.sqrt(1.5*(dev**2).sum(axis=(0,1)));weights=bas.dx.ravel()
        q=bas.global_coordinates().reshape(3,-1).T
        index=vm.argmax()
        assert abs(weights.sum()/vol-1)<.025
        rows.append(dict(land_deg=deg,h_mm=size,tets=mesh.nelements,p2_dofs=bas.N,local_tangent_fraction=tangent,
                         normal_N=F,sector_area_mm2=area,fix_x_mm=6.20,max_vm_MPa=vm[index],
                         hotspot_local_xyz_mm=q[index].tolist(),p99_volume_vm_MPa=ref.weighted_quantile(vm,weights,.99),
                         cut_excluded_vm_MPa=vm[q[:,0]>6.4].max(),max_axial_deflection_mm=np.max(-u[nodes[2]]),
                         force_residual_N=err,moment_residual_Nmm=merr,source_sha256=hashlib.sha256(step.read_bytes()).hexdigest()))
    return rows

if __name__=="__main__":
    step=HERE.parent/"cad/parts/spine.step"
    rows=[]
    for size in (.32,.22,.15):
        for deg in (0,120,240):
            rows.extend(level(step,deg,size))
            print(deg,size,rows[-1]["cut_excluded_vm_MPa"],rows[-1]["max_axial_deflection_mm"],flush=True)
            with (HERE/"land_fem.csv").open("w",newline="") as stream:
                w=csv.DictWriter(stream,rows[0]);w.writeheader();w.writerows(rows)

