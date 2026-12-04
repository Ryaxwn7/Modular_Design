"""Integrate the stowed steel and rotor volumes inside an independent air/magnet mesh."""
import hashlib
import tempfile
from pathlib import Path

import gmsh
import numpy as np
import trimesh
from scipy.stats import qmc
from skfem import BilinearForm, asm
from skfem.helpers import dot,grad


def surface(src):
    key=hashlib.sha256(b"isolated-surface-v1"+src.read_bytes()).hexdigest()
    cache=Path(tempfile.gettempdir())/("magdock-surface-"+key+".npz")
    if cache.exists():
        with np.load(cache) as stored:
            return trimesh.Trimesh(stored["points"],stored["faces"],process=False),float(stored["volume"])
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0)
        gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ
        [(dim,tag)]=occ.importShapes(str(src))
        volume=occ.getMass(dim,tag)
        occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature",38)
        gmsh.option.setNumber("Mesh.MeshSizeMin",.012)
        gmsh.option.setNumber("Mesh.MeshSizeMax",.035 if src.stem=="return_spring_rest" else .13)
        gmsh.model.mesh.generate(2)
        ids,xyz,_=gmsh.model.mesh.getNodes()
        order=np.argsort(ids)
        _,tri=gmsh.model.mesh.getElementsByType(2)
        faces=order[np.searchsorted(ids[order],tri)].reshape(-1,3)
        obj=trimesh.Trimesh(xyz.reshape(-1,3),faces)
        obj.fix_normals(multibody=True)
        if not obj.is_watertight or abs(obj.volume/volume-1)>.025:
            raise ValueError(f"{src.name}: CAD volume {volume}, surface volume {obj.volume}, watertight {obj.is_watertight}")
        np.savez_compressed(cache,points=obj.vertices,faces=obj.faces,volume=volume)
        return obj,volume
    finally:gmsh.finalize()


@BilinearForm
def variable_laplace(u,v,w):
    return w.delta*dot(grad(u),grad(v))


def permeability_increment(basis,fractions,mu,mu_rotor,mixing):
    steel,rotor=fractions
    if mixing=="arithmetic":
        delta=steel*(mu-1)+rotor*(mu_rotor-1)
    else:
        delta=1/(1-steel*(1-1/mu)-rotor*(1-1/mu_rotor))-1
    return asm(variable_laplace,basis,delta=np.broadcast_to(delta[:,None],basis.dx.shape))


def integrate(mesh,basis,groups,sources,moving,center):
    shapes=[(p,m,*surface(p)) for p,m in sources]
    # Sorted uniform triples partition the unit interval into four uniform
    # barycentric weights. Reuse the same scrambled Sobol rule on every tet.
    triples=np.sort(qmc.Sobol(3,scramble=True,seed=2189).random_base2(5),axis=1)
    bary=np.diff(np.column_stack((np.zeros(len(triples)),triples,np.ones(len(triples)))),axis=1)
    measure=np.sum(basis.dx,axis=1)
    fractions=np.zeros((2,mesh.nelements))
    volumes=np.zeros((2,len(shapes)))
    shared=np.zeros((2,len(shapes)))
    for start in range(0,mesh.nelements,2048):
        cells=np.arange(start,min(start+2048,mesh.nelements))
        cells=cells[groups[cells]==0]
        if not cells.size:continue
        world=np.einsum("dvc,sv->csd",mesh.p[:,mesh.t[:,cells]],bary).reshape(-1,3)
        occupied=np.zeros(len(world),dtype=np.int8)
        weights=np.repeat(measure[cells]/len(bary),len(bary))
        for side in (0,1):
            local=(world-center)@moving if side else world.copy()
            local[:,2]+=53.56
            for i,(path,material,obj,_) in enumerate(shapes):
                lo,hi=obj.bounds
                mask=np.flatnonzero(((local>=lo)&(local<=hi)).all(axis=1))
                if not mask.size:continue
                hits=mask[obj.contains(local[mask])]
                ambiguous=hits[(occupied[hits]!=0)&(occupied[hits]!=material)]
                if len(ambiguous):
                    raise ValueError(f"Unlike embedded materials intersect near {path.name}, pitch mm {local[ambiguous[0]]}")
                # Adjacent shaft/bore triangulations can straddle the same CAD
                # interface. Count same-permeability material once in the solve.
                shared[side,i]+=weights[hits[occupied[hits]==material]].sum()
                occupied[hits]=material
                volumes[side,i]+=weights[hits].sum()
        for i,material in enumerate((2,3)):
            fractions[i,cells]=(occupied.reshape(-1,len(bary))==material).mean(axis=1)
    report={p.name:dict(CAD_mm3=v,surface_mm3=float(obj.volume),integrated_two_sides_mm3=volumes[:,i].tolist(),
                        same_material_surface_overlap_mm3=shared[:,i].tolist())
            for i,(p,_,obj,v) in enumerate(shapes)}
    return fractions,report
