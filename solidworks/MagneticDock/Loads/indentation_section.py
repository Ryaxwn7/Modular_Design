"""Plane-strain load/unload sensitivity through a measured peak-pressure cell."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve
from shapely.geometry import LineString,shape
from skfem import MeshTri


def strip(folder,profile):
    with (folder/"contact_cells.csv").open() as f:cells=list(csv.DictReader(f))
    cells=[r for r in cells if r["profile"]==profile] if profile else cells
    peak=max(cells,key=lambda r:float(r["mean_MPa"]))
    angle=math.atan2(float(peak["y"]),float(peak["x"]))
    unit=np.array([math.cos(angle),math.sin(angle)])
    ray=LineString([unit*5.2,unit*6.2])
    polygons={(r["radial_cell"],r["tangential_cell"]):shape(r["polygon"])
              for r in json.loads((folder/"projected_contact_cells.json").read_bytes())}
    patches=[]
    for row in cells:
        p=float(row["mean_MPa"])
        if row["profile"]!=peak["profile"] or p<=1e-7:continue
        geom=polygons[int(row["radial_cell"]),int(row["tangential_cell"])].intersection(ray)
        for part in getattr(geom,"geoms",[geom]):
            if part.length<=1e-9:continue
            r=np.asarray(part.coords)@unit
            patches.append((r.min(),r.max(),p))
    with (folder/"mating_contact.csv").open() as f:state=next(r for r in csv.DictReader(f) if r["profile"]==peak["profile"])
    shear=(float(state["shear_x_N"])*unit[0]+float(state["shear_y_N"])*unit[1])/float(state["force_N"])
    return patches,peak,angle,shear,state


def constitutive(strain,previous,alpha,E,nu,yield_mpa,H,need_tangent):
    # Four Mandel components xx, yy, zz and sqrt(2)*xy retain the
    # out-of-plane stress in a plane-strain J2 radial return.
    ident=np.array([1.,1.,1.,0.])
    dev=np.eye(4)-np.outer(ident,ident)/3
    bulk=E/(3*(1-2*nu));mu=E/(2*(1+nu))
    trial=2*mu*((strain-previous)@dev)
    q=np.maximum(np.sqrt(1.5*np.sum(trial**2,axis=1)),1e-20)
    gamma=np.maximum(q-yield_mpa-H*alpha,0)/(3*mu+H)
    beta=1-3*mu*gamma/q
    stress=beta[:,None]*trial+bulk*(strain@ident)[:,None]*ident
    tangent=None
    if need_tangent:
        tangent=bulk*np.outer(ident,ident)+2*mu*beta[:,None,None]*dev
        scale=np.where(gamma>0,9*mu**2*(1/(3*mu+H)-gamma/q)/q**2,0)
        tangent-=scale[:,None,None]*trial[:,:,None]*trial[:,None,:]
    return stress,previous+(1.5*gamma/q)[:,None]*trial,alpha+gamma,tangent


def simulate(patches,shear,E,nu,Y,H,h,depth):
    lo=min(p[0] for p in patches);hi=max(p[1] for p in patches)
    width=hi-lo
    edge=np.geomspace(h,depth*1.7,18)
    xs=np.r_[lo-edge[::-1],np.linspace(lo,hi,math.ceil(width/h)+1),hi+edge]
    near=np.arange(0,min(.06,depth/3),h)
    ys=np.r_[near,np.geomspace(near[-1]+h,depth,23)]
    mesh=MeshTri.init_tensor(xs,ys)
    pts=mesh.p.T;tri=mesh.t.T
    n=len(tri);vertices=pts[tri];dx=vertices[:,1]-vertices[:,0];dy=vertices[:,2]-vertices[:,0]
    det=dx[:,0]*dy[:,1]-dx[:,1]*dy[:,0]
    area=.5*abs(det)
    grad=np.stack((vertices[:,[1,2,0],1]-vertices[:,[2,0,1],1],
                   vertices[:,[2,0,1],0]-vertices[:,[1,2,0],0]),axis=1)/det[:,None,None]
    B=np.zeros((n,4,6))
    B[:,0,::2]=grad[:,0];B[:,1,1::2]=grad[:,1]
    B[:,3,::2]=grad[:,1]/np.sqrt(2);B[:,3,1::2]=grad[:,0]/np.sqrt(2)
    dofs=(2*tri[:,:,None]+np.arange(2)).reshape(n,6)
    ii=np.repeat(dofs,6,axis=1).ravel();jj=np.tile(dofs,(1,6)).ravel()
    nd=2*len(pts);free=np.ones(nd,bool)
    free[2*np.flatnonzero(np.isclose(pts[:,0],xs[0])|np.isclose(pts[:,0],xs[-1]))]=False
    free[2*np.flatnonzero(np.isclose(pts[:,1],depth))+1]=False
    top=np.flatnonzero(pts[:,1]==0);top=top[np.argsort(pts[top,0])]
    traction=np.zeros(nd)
    for l,r,p in patches:
        for a,b,na,nb in zip(xs,xs[1:],top,top[1:]):
            v,w=max(l,a),min(r,b)
            if v>=w:continue
            share=((v+w)*.5-a)/(b-a)
            for node,fraction in ((na,1-share),(nb,share)):
                traction[2*node:2*node+2]+=p*(w-v)*fraction*np.array([shear,1.])
    resultant=sum((r-l)*p for l,r,p in patches)
    if not np.isclose(traction[1::2].sum(),resultant):raise ValueError("Line load failed to balance")
    u=np.zeros(nd);plastic=np.zeros((n,4));alpha=np.zeros(n)
    history=[];load=0.
    def residual(pos,target,jac):
        strain=np.einsum("eij,ej->ei",B,pos[dofs])
        sig,ep,eq,tangent=constitutive(strain,plastic,alpha,E,nu,Y,H,jac)
        fi=np.einsum("eai,ea,e->ei",B,sig,area)
        residual=traction*target-np.bincount(dofs.ravel(),fi.ravel(),minlength=nd)
        residual[~free]=0
        return residual,ep,eq,tangent
    for end in (1.,0.):
        direction=np.sign(end-load);step=.125
        while abs(end-load)>1e-10:
            target=load+direction*min(step,abs(end-load));trial=u.copy()
            for _ in range(28):
                res,ep,eq,C=residual(trial,target,True)
                err=np.linalg.norm(res)
                if err<3e-7*np.linalg.norm(traction):break
                ke=np.einsum("eai,eab,ebj,e->eij",B,C,B,area,optimize=True)
                K=coo_matrix((ke.ravel(),(ii,jj)),shape=(nd,nd)).tocsr()
                du=np.zeros(nd);du[free]=spsolve(K[free][:,free],res[free])
                for half in range(11):
                    guess=trial+du*2.**-half
                    if np.linalg.norm(residual(guess,target,False)[0])<err:
                        trial=guess;break
                else:break
            if err>=3e-7*np.linalg.norm(traction):
                step*=.5
                if step<.001:raise ValueError(f"Load increment failed at {load:.4f}, target {target:.4f}")
                continue
            load=target;u=trial;plastic=ep;alpha=eq
            surface=u[2*top+1]
            history.append(dict(load_fraction=load,peak_depth_mm=surface.max(),
                depression_relative_to_edges_mm=surface.max()-(surface[0]+surface[-1])*.5,
                max_equivalent_plastic_strain=alpha.max(),yielded_section_mm2=area[alpha>1e-6].sum(),
                residual_norm_N_per_mm=err))
            step=min(.125,1.5*step)
    return dict(elements=n,section_line_load_N_per_mm=resultant,load_unload=history)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("study",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--profile");p.add_argument("--mesh",type=float,default=.004)
    p.add_argument("--depth",type=float,default=.384)
    p.add_argument("--hardening",type=float,default=2000.,help="Assumed linear isotropic hardening modulus in MPa")
    args=p.parse_args()
    patches,pk,angle,shear,state=strip(args.study,args.profile)
    if state["cap_material"]!="Ti1023":raise ValueError("Expected the Ti1023 receiver")
    result=simulate(patches,shear,109600.,.32,1103.,args.hardening,args.mesh,args.depth)
    result.update(profile=pk["profile"],slice_angle_deg=math.degrees(angle),peak_cell_pressure_MPa=float(pk["mean_MPa"]),
                  projected_radial_shear_fraction=shear,hardening_MPa=args.hardening,mesh_mm=args.mesh,depth_mm=args.depth,
                  patches_rmin_rmax_pressure=patches,
                  scope="Receiver local plane-strain strip on a rigid backing, prescribed elastic contact pressure, circumferential variation and pressure redistribution omitted",
                  sha256={f.name:hashlib.sha256(f.read_bytes()).hexdigest() for f in
                          [Path(__file__),*(args.study/k for k in ("mating_contact.csv","contact_cells.csv","projected_contact_cells.json"))]})
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(result,indent=2))
    print(result["profile"],result["load_unload"][-1],flush=True)
