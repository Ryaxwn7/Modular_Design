"""Quadratic tetrahedra on the bridge and stalk cut from the delivered monolithic STEP, N and mm."""
import argparse
import csv
import hashlib
import json
import math
import os
import sys
from pathlib import Path
os.environ.setdefault("OPENBLAS_NUM_THREADS","2")
import gmsh
import numpy as np
from skfem import Basis, FacetBasis, MeshTet, ElementTetP2, ElementVector
from skfem.models.elasticity import linear_elasticity
from port_screen import ROOT, HERE, FACE_Z, W, COM_RADIUS_MM
sys.path.insert(0,str(ROOT/"solidworks/MagneticDock/Loads"))
from back_body_fem import ref, factor_spd

def mesh_part(step,h,cut,hole_x,hole_z,hole_radius,local_size):
    gmsh.initialize()
    try:
        for k,v in {"General.Terminal":0,"General.NumThreads":1,"Mesh.MeshSizeMin":min(h*.45,local_size),"Mesh.MeshSizeMax":h,
                    "Mesh.MeshSizeFromCurvature":15}.items():gmsh.option.setNumber(k,v)
        occ=gmsh.model.occ
        parts=occ.importShapes(str(step))
        clip=occ.addBox(-70,-70,-30,140,140,cut+30)
        clipped,_=occ.intersect(parts,[(3,clip)])
        occ.synchronize()
        assert len(clipped)==1,"Expected one connected retained bridge"
        volume=occ.getMass(*clipped[0])
        if local_size<h:
            field=gmsh.model.mesh.field.add("Box")
            for key,val in dict(XMin=-5.1,XMax=1.1,YMin=-6.35,YMax=-.15,ZMin=32.7,ZMax=34.2,
                                Thickness=.6,VIn=local_size,VOut=h).items():
                gmsh.model.mesh.field.setNumber(field,key,val)
            gmsh.model.mesh.field.setAsBackgroundMesh(field)
        gmsh.model.mesh.generate(3)
        tags,xyz,_=gmsh.model.mesh.getNodes()
        sorter=np.argsort(tags)
        def indices(values):
            return sorter[np.searchsorted(tags[sorter],values)]
        xyz=xyz.reshape(-1,3)
        types,_,conn=gmsh.model.mesh.getElements(3)
        assert list(types)==[4],types
        mesh=MeshTet(xyz.T,indices(conn[0]).reshape(-1,4).T)
        def grip(q):
            return (np.abs(np.hypot(np.abs(q[0])-hole_x,q[2]-hole_z)-hole_radius)<.05)&(np.abs(q[1])>8)
        # Select on geometric surface identity, independent of triangle centroid sagitta.
        wall_nodes=[]
        for _,tag in gmsh.model.getEntities(2):
            if gmsh.model.getType(2,tag)!="Cylinder":continue
            node_tags,coords,_=gmsh.model.mesh.getNodes(2,tag,includeBoundary=True)
            if len(coords) and np.all(grip(coords.reshape(-1,3).T)):wall_nodes.append(indices(node_tags))
        if not wall_nodes:raise ValueError("Could not identify screw bores in delivered geometry")
        node_mask=np.zeros(len(tags),dtype=bool);node_mask[np.unique(np.concatenate(wall_nodes))]=True
        exterior=mesh.boundary_facets()
        hole_faces=exterior[np.all(node_mask[mesh.facets[:,exterior]],axis=0)]
        cap=mesh.facets_satisfying(lambda x:np.isclose(x[2],cut,atol=.0001),boundaries_only=True)
        assert len(hole_faces)>10 and len(cap)>4
        return mesh,cap,hole_faces,volume
    finally:gmsh.finalize()

def operator_norm(field):
    # Largest singular value at each quadrature point, batching to bound memory.
    res=np.empty(field.shape[-1])
    for j in range(0,len(res),12000):
        cols=field[:,:,j:j+12000].transpose(2,0,1)
        gram=cols@cols.swapaxes(1,2)
        res[j:j+len(cols)]=np.sqrt(np.maximum(0,np.linalg.eigvalsh(gram)[:,-1]))
    return res

def test(args,h):
    mesh,cap,holes,volume=mesh_part(args.step,h,args.cut,args.hole_x,args.hole_z,args.hole_radius,args.local_size or h)
    e=ElementVector(ElementTetP2());basis=Basis(mesh,e,intorder=2)
    face=FacetBasis(mesh,e,facets=cap,intorder=3)
    E,nu=114000.,.34
    mu=E/(2*(1+nu));lam=E*nu/((1+nu)*(1-2*nu))
    K=linear_elasticity(lam,mu).assemble(basis).tocsc()
    nodes=np.stack(basis.split_indices());coords=basis.doflocs[:,nodes[0]].T
    quad=basis.global_coordinates().reshape(3,-1).T
    weights=basis.dx.ravel()
    assert abs(weights.sum()/volume-1)<.025
    fixed=basis.get_dofs(facets=holes).all();free=np.setdiff1d(np.arange(basis.N),fixed)
    solve=factor_spd(K[free][:,free])
    G=[];U=[];residual=0.
    for w in np.eye(6):
        rhs=ref.surface_load(face,w);u=np.zeros(basis.N);u[free]=solve(rhs[free])
        reaction=(K@u-rhs)[nodes].T
        residual=max(residual,np.linalg.norm(reaction.sum(axis=0)+w[:3]),
                     np.linalg.norm(np.cross(coords-[0,0,53.56],reaction).sum(axis=0)+w[3:]))
        grad=basis.interpolate(u).grad.reshape(3,3,-1)
        # von Mises = norm of the sqrt(3/2)-weighted deviatoric stress tensor
        dev=mu*(grad+grad.swapaxes(0,1))-2*mu*np.eye(3)[:,:,None]*np.trace(grad)/3
        G.append((np.sqrt(1.5)*dev).reshape(9,-1));U.append(u[nodes])
    if residual>1e-5:raise ValueError(f"Unbalanced unit solutions {residual}")
    G=np.array(G);U=np.array(U); rows=[]
    arm=np.array([0,0,-FACE_Z]);transform=np.column_stack([np.eye(3),np.cross(arm,np.eye(3))])
    for name,cone,ground in [("gravity_all",90.,False),("gravity_cone5",5.,False),("standing_one_pad",0.,True)]:
        def bound(field):
            if ground:
                # Entire W normal on one fixed pad, at radius up to 10mm, transverse bounded by 0.5 W.
                return W*(np.linalg.norm(field[2],axis=0)+.5*operator_norm(field[:2])
                        +11*math.hypot(1,.5)*operator_norm(field[3:]))
            response=np.einsum("ik,kjn->ijn",transform,field)
            if cone==90:base=operator_norm(response)
            else:base=np.linalg.norm(response[2],axis=0)+math.sin(math.radians(cone))*operator_norm(response[:2])
            return W*(base+(COM_RADIUS_MM+.15)*operator_norm(field[3:]))
        stress=bound(G);displ=bound(U);worst=int(np.argmax(stress))
        # A separate result for the body of the bridge filters immediate imposed-constraint and load-edge hotspots.
        away=(quad[:,2]<args.cut-1)&(np.hypot(np.abs(quad[:,0])-args.hole_x,quad[:,2]-args.hole_z)>args.hole_radius+1)
        rows.append(dict(case=name,h_mm=h,tetrahedra=int(mesh.nelements),dofs=int(basis.N),root_mesh_target_mm=args.local_size or h,cut_z_mm=args.cut,
                         cut_area_mm2=face.dx.sum(),cad_volume_mm3=volume,mesh_volume_mm3=weights.sum(),equilibrium_residual=residual,
                         all_vm_upper_MPa=stress[worst],p99_volume_MPa=ref.weighted_quantile(stress,weights,.99),
                         interior_vm_upper_MPa=stress[away].max(),peak_xyz_mm=quad[worst].tolist(),
                         displacement_upper_mm=displ.max()))
    return rows

if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("step",type=Path)
    p.add_argument("--cut",type=float,default=38.5);p.add_argument("--hole-x",type=float,default=3.)
    p.add_argument("--hole-z",type=float,default=31.);p.add_argument("--hole-radius",type=float,default=.8)
    p.add_argument("--local-size",type=float);p.add_argument("--mesh",type=float,nargs="+",default=[1.2,.85])
    a=p.parse_args();rows=[]
    for h in a.mesh:
        rows.extend(test(a,h));print(rows[-3:],flush=True)
        with (HERE/("backbone_local_fem.csv" if a.local_size else "backbone_fem.csv")).open("w",newline="",encoding="utf-8-sig") as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
    (HERE/"fem_geometry.json").write_text(json.dumps(dict(step=a.step.name,sha256=hashlib.sha256(a.step.read_bytes()).hexdigest(),
        local_size_mm=a.local_size,hole_x_mm=a.hole_x,hole_z_mm=a.hole_z,hole_radius_mm=a.hole_radius,cut_z_mm=a.cut),indent=2))



