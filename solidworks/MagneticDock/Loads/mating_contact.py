"""Normal contact of a measured rotor flat with the opposing lip, N and mm.

Work-conjugate pressure cells span the common polygon of both actual meshed
surfaces. The active rotor retains its unilateral front and rear axial stops.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import tempfile

import numpy as np
from scipy.linalg import cho_factor,cho_solve
from scipy.optimize import minimize
from scipy.sparse import csc_matrix
from shapely import Polygon, STRtree, union_all
from skfem import Basis, ElementTetP2, ElementVector
from skfem.models.elasticity import linear_elasticity
import receiver_lip_fem as passive
from rotor_contact import FACE,rotor_mesh,stops
from back_body_fem import HERE,factor_spd


def rotation(deg):
    th=np.deg2rad(deg);c,s=np.cos(th),np.sin(th)
    return np.array([[c,-s],[s,c]])


def pressure_facets(mesh,basis,z,matrix,translation):
    """Common x/y coordinates are the active stud's local frame."""
    facets=mesh.boundary_facets();ids=mesh.facets[:,facets]
    xyz=mesh.p[:,ids].transpose(2,1,0)
    centers=xyz.mean(axis=1)
    interior=mesh.p[:,mesh.t[:,mesh.f2t[0,facets]]].mean(axis=1).T
    xy=(xyz[:,:,:2]-translation)@matrix
    keep=(np.max(abs(xyz[:,:,2]-z),axis=1)<.000025)&(centers[:,2]<interior[:,2])&(
           xy[:,:,0].max(axis=1)>5.23)&(xy[:,:,0].min(axis=1)<5.97)&(
           xy[:,:,1].min(axis=1)<1.68)&(xy[:,:,1].max(axis=1)>-1.68)
    local=[]
    for k in np.flatnonzero(keep):
        corners=xy[k];poly=Polygon(corners)
        if poly.area<1e-10:continue
        face_dofs=basis.get_dofs(facets=facets[k:k+1]).all(["u^3"])
        pos=(basis.doflocs[:2,face_dofs].T-translation)@matrix
        inv=np.linalg.inv(np.column_stack((corners,np.ones(3))))
        bary=np.column_stack((pos,np.ones(6)))@inv
        nodes=[]
        for row in bary:
            order=np.argsort(row)[::-1]
            nodes.append((int(order[0]),int(order[0] if row[order[0]]>.8 else order[1])))
        local.append((poly,face_dofs,inv,nodes))
    if not local:raise ValueError("No physical underside pressure faces")
    return local


def cell_weights(local,patches,ndof):
    polygons=[r[0] for r in local];tree=STRtree(polygons)
    rows=[];cols=[];vals=[]
    quad=np.eye(3)*.5+np.ones((3,3))/6
    for j,patch in enumerate(patches):
        integrated=0.
        for idx in tree.query(patch):
            poly,dofs,inv,nodes=local[idx];common=poly.intersection(patch)
            if common.area<1.e-12:continue
            pieces=[common] if common.geom_type=="Polygon" else [g for g in common.geoms if g.geom_type=="Polygon"]
            weights=np.zeros(6)
            for piece in pieces:
                # Clip a quadratic tetrahedron boundary shape function exactly.
                for ring,factor in [(piece.exterior,1)]+[(r,-1) for r in piece.interiors]:
                    vertices=np.array(ring.coords)[:-1]
                    signed=np.cross(np.c_[vertices[1:-1]-vertices[0],np.zeros(len(vertices)-2)],
                                    np.c_[vertices[2:]-vertices[0],np.zeros(len(vertices)-2)])[:,2]/2
                    signed*=factor*np.sign(signed.sum())
                    for i,area in enumerate(signed):
                        q=quad@np.stack((vertices[0],vertices[i+1],vertices[i+2]))
                        b=np.column_stack((q,np.ones(3)))@inv
                        for m,(a,c) in enumerate(nodes):
                            y=b[:,a]*(2*b[:,a]-1) if a==c else 4*b[:,a]*b[:,c]
                            weights[m]+=area*y.mean()
            integrated+=weights.sum()
            rows.extend(dofs);cols.extend([j]*6);vals.extend(weights/patch.area)
        if abs(integrated/patch.area-1)>.0002:raise ValueError(f"Nonconservative pressure cell {integrated}, {patch.area}")
    return csc_matrix((vals,(rows,cols)),shape=(ndof,len(patches)))


def pressure_grid(face_a,face_p,nr,nt):
    common=union_all([r[0] for r in face_a]).intersection(union_all([r[0] for r in face_p]))
    # Work only on the outer shoulder, avoiding any unrelated disconnected planes.
    def sector(r0,r1,a,b):
        th=np.linspace(a,b,12);u=np.stack((np.cos(th),np.sin(th)),axis=1)
        return Polygon(np.vstack((r0*u,r1*u[::-1])))
    common=common.intersection(sector(5.46,5.90,-.255,.255))
    if common.area<.06:raise ValueError(f"Insufficient geometric common area {common.area}")
    boundary=common.boundary
    from shapely import get_coordinates
    pts=get_coordinates(boundary);r=np.linalg.norm(pts,axis=1);theta=np.arctan2(pts[:,1],pts[:,0])
    radii=np.linspace(r.min()-.0002,r.max()+.0002,nr+1);angles=np.linspace(theta.min()-.0002,theta.max()+.0002,nt+1)
    patches=[];indices=[]
    for j in range(nt):
        for i in range(nr):
            cut=common.intersection(sector(radii[i],radii[i+1],angles[j],angles[j+1]))
            if cut.area>.0001:
                patches.append(cut);indices.append((i,j))
    if sum(p.area for p in patches)<.985*common.area:raise ValueError("Pressure grid lost the land")
    return patches,np.array(indices),common.area


def support_condensation(mesh,basis,path_cap,path_back,angle,K,P,foundation,front_bias,rear_bias):
    entries=stops(mesh,basis,path_cap,path_back,26.,angle)
    keys=list(entries);nodes=np.array([k[0] for k in keys]);sign=np.array([k[1] for k in keys])
    gaps=np.array([entries[k][0] for k in keys])+np.where(sign>0,front_bias,rear_bias)
    area=np.array([entries[k][1] for k in keys]);kstop=foundation*area
    master,inv=np.unique(nodes,return_inverse=True)
    comp=np.stack(basis.split_indices());xyz=basis.doflocs[:,comp[0]].T
    a=np.argmin(np.linalg.norm(xyz-[0,4.5,52.],axis=1));b=np.argmin(np.linalg.norm(xyz-[0,-4.5,52.],axis=1))
    rigid=[comp[0,a],comp[1,a],comp[0,b]];internal=np.setdiff1d(np.arange(basis.N),np.r_[master,rigid])
    Kfm=K[internal][:,master].tocsc();factor=factor_spd(K[internal][:,internal])
    stamp=hashlib.sha256(b"coupled-stop-v2"+mesh.p.tobytes()+mesh.t.tobytes()+master.tobytes()+K.data[:200].tobytes()).hexdigest()[:20]
    cache=Path(tempfile.gettempdir())/"magdock-fem-cache"/f"{stamp}.npy"
    if cache.exists():S=np.load(cache)
    else:
        S=K[master][:,master].toarray()
        for i in range(0,len(master),16):
            sl=slice(i,i+16);S[:,sl]-=Kfm.T@factor(Kfm[:,sl].toarray())
        S=(S+S.T)/2;np.save(cache,S)
    Pi=P[internal];solved=np.empty((len(internal),P.shape[1]))
    for i in range(0,P.shape[1],8):solved[:,i:i+8]=factor(Pi[:,i:i+8].toarray())
    B=P[master].toarray()-Kfm.T@solved
    C=Pi.T@solved;C=(C+C.T)/2
    state=np.full(len(master),.14)
    def equilibrium(alpha,with_tangent=False):
        nonlocal state
        f=B@alpha
        def energy(q):
            u=np.maximum(0,sign*q[inv]-gaps)
            return .5*q@(S@q)-q@f+.5*u@(kstop*u)
        for _ in range(120):
            pen=sign*state[inv]-gaps;R=kstop*np.maximum(pen,0)
            grad=S@state-f+np.bincount(inv,weights=sign*R,minlength=len(state))
            H=S.copy();H.flat[::len(state)+1]+=np.bincount(inv,weights=kstop*(pen>0),minlength=len(state))+1e-7
            if np.linalg.norm(grad,np.inf)<3e-6:break
            fac=cho_factor(H,lower=True,check_finite=False)
            delta=cho_solve(fac,-grad,check_finite=False);step=1.;base=energy(state)
            while step>1e-10 and energy(state+delta*step)>base+1e-4*step*(grad@delta)+3e-12:step*=.5
            state+=step*delta
        else:raise ValueError("Axial rotor seat failed to equilibrate")
        if abs((sign*R).sum()-sum(alpha))>.001:raise ValueError("Axial support force balance")
        if with_tangent:
            compliance=B.T@cho_solve(cho_factor(H,lower=True,check_finite=False),B,check_finite=False)
            return B.T@state,C+compliance
        u=np.zeros(basis.N);u[master]=state;u[internal]=solved@alpha-factor(Kfm@state)
        return u,R
    return C,equilibrium


def passive_compliance(mesh,basis,K,P,angle):
    c,s=np.cos(np.radians(-angle)),np.sin(np.radians(-angle))
    def grip(x):
        r=np.maximum(abs(c*x[0]+s*x[1]+2),abs(-s*x[0]+c*x[1]+3.25))
        return ((x[2]>44.501)&(x[2]<51.15)&np.isclose(r,1.10))|((x[2]>44.001)&(x[2]<51.35)&np.isclose(r,2.10))
    fixed=basis.get_dofs(facets=mesh.facets_satisfying(grip,boundaries_only=True)).all()
    free=np.setdiff1d(np.arange(basis.N),fixed)
    f=factor_spd(K[free][:,free]);U=np.zeros((basis.N,P.shape[1]))
    for i in range(0,P.shape[1],6):U[free,i:i+6]=f(P[free,i:i+6].toarray())
    C=P.T@U
    if np.max(abs(C-C.T))>1.e-7:raise ValueError("Passive Maxwell reciprocity")
    return (C+C.T)/2,U


def patch_equilibrium(area,Cp,C0,rotor,gaps,load):
    alpha=load*area/area.sum()
    for _ in range(40):
        deflection,tangent=rotor(alpha,True)
        gradient=deflection+(Cp+C0)@alpha+gaps
        curvature=Cp+tangent
        linear=gradient-curvature@alpha
        # Remove the arbitrary uniform approach; it does no work at fixed total force.
        linear-=linear.mean()
        objective=lambda x:1000*(.5*x@(curvature@x)+linear@x)
        solution=minimize(objective,alpha,jac=lambda x:1000*(curvature@x+linear),
                          constraints=[dict(type="eq",fun=lambda x:x.sum()-load,jac=lambda x:np.ones_like(x))],
                          bounds=[(0.,load)]*len(alpha),method="SLSQP",options=dict(ftol=5e-12,maxiter=220))
        delta=solution.x-alpha
        engaged=alpha>1e-4
        gap_error=max(np.ptp(gradient[engaged]),max(0,np.max(gradient[engaged])-np.min(gradient)))
        if np.max(abs(delta))<.002 and gap_error<2e-5:return alpha,gap_error
        if not solution.success and np.max(abs(delta))<1e-8:raise ValueError(solution.message)
        alpha+=delta
    raise ValueError("Coupled contact did not satisfy nonpenetration and equal approach")


def von_mises(basis,u,E,nu):
    eps=basis.interpolate(u).grad.reshape(3,3,-1);sig=E/(2*(1+nu))*(eps+eps.swapaxes(0,1))
    dev=sig-np.eye(3)[:,:,None]*np.trace(sig)/3
    return np.sqrt(1.5)*np.linalg.norm(dev,axis=(0,1))


def write(path,rows):
    with path.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


def main(args):
    cfg=json.loads(args.model.read_text());ap,pp,bp=(HERE/cfg[key] for key in ("rotor","cap","back"))
    passive.STEP=pp;passive.BACK=bp;passive.OUTER_ONLY=True;passive.NEAR_RIM_BAND=True
    passive.WELD_FILES=[next(bp.parent.glob("*rim_laser_weld.step")),*sorted(bp.parent.glob("*hub_plug_weld_*.step"))]
    passive.RIM_IN,passive.RIM_OUT=cfg["weld_radii_mm"];passive.RIM_MESH=.10
    passive.LIP_THICKNESS=.334;passive.OUTER_EDGE=cfg["receiver_edge_max_mm"];passive.LIP_MESH=args.face_mesh
    passive.START_DEG=20.5;passive.BEARING_LENGTH=2.2;passive.BEARING_WIDTH=.085
    elem=ElementVector(ElementTetP2());pr_mesh,pos=passive.grid(args.mesh,args.passive_site)
    abmesh=rotor_mesh(ap,args.mesh,args.active_site,5.67,.06,2.05,3.5,.085,args.face_mesh)
    ab=Basis(abmesh,elem,intorder=2);pb=Basis(pr_mesh,elem,intorder=2)
    # The opposing x axis is rotated 60 degrees; the active carrier has turned 26.
    M=rotation(34+args.roll)@np.diag([1.,-1.])
    shift=rotation(34.)@np.array([args.radial_offset,args.tangential_offset])
    fa=pressure_facets(abmesh,ab,FACE-.335,np.eye(2),np.zeros(2))
    fp=pressure_facets(pr_mesh,pb,FACE-.334,M,shift)
    patches,idx,common_area=pressure_grid(fa,fp,args.radial_cells,args.arc_cells)
    aa=np.array([p.area for p in patches]);centers=np.array([p.centroid.coords[0] for p in patches])
    angle=np.arctan2(centers[:,1],centers[:,0]);arc=angle*5.66;rad=np.linalg.norm(centers,axis=1)
    Pa=cell_weights(fa,patches,ab.N);Pp=cell_weights(fp,patches,pb.N)
    print(f"{len(patches)} common pressure cells, {common_area:.5f} mm2, {abmesh.nelements}/{pr_mesh.nelements} tetrahedra",flush=True)
    mu=114000/2.68;Kp=linear_elasticity(114000*.34/(1.34*.32),mu).assemble(pb).tocsc()
    Cp,Up=passive_compliance(pr_mesh,pb,Kp,Pp,args.passive_site);del Kp
    E,nu=109600.,.32;Ka=linear_elasticity(E*nu/((1+nu)*(1-2*nu)),E/(2*(1+nu))).assemble(ab).tocsc()
    C0,rotor=support_condensation(abmesh,ab,pp,bp,args.active_site,Ka,Pa,40000.,.010,.005);del Ka
    nominal_gap=np.zeros_like(rad)
    if args.design_face or args.face_profile:
        # A smooth surface in the hook's coordinates is transferable to other
        # offsets. A positive value is stock removed from the contact surface.
        x=rad-5.72
        modes=np.column_stack([np.ones_like(x),x,arc,x*x,x*arc,arc*arc])
        if args.design_face:
            target=args.load*aa/aa.sum()
            stop_deflection,_=rotor(target,True)
            gap=-(stop_deflection+(Cp+C0)@target)
            weights=np.sqrt(aa)
            coef=np.linalg.lstsq(modes*weights[:,None],gap*weights,rcond=None)[0]
            coef[0]-=np.min(modes@coef)
            args.output.mkdir(parents=True,exist_ok=True)
            (args.output/"face_profile.json").write_text(json.dumps({
                "terms":["1","r-5.72","theta*5.66","(r-5.72)^2","(r-5.72)*theta*5.66","(theta*5.66)^2"],
                "coefficients":coef.tolist(),"target_load_N":args.load,"design_offset_mm":args.radial_offset,
                "peak_to_valley_mm":float(np.ptp(modes@coef))},indent=2))
        else:
            coef=json.loads(args.face_profile.read_text())["coefficients"]
        nominal_gap=modes@coef
    rows=[];forces=[]
    # Flatness defects can favor either end of the shared land. Crown and local
    # high points are separate shape sensitivities, not a statistical tolerance.
    shape=np.cos(np.pi*(arc-arc.mean())/max(.01,np.ptp(arc)))
    profiles=[("flat",0.,0.,0.),("tangent_plus",.20,0.,0.),("tangent_minus",-.20,0.,0.),
              ("radial_plus",0.,.20,0.),("radial_minus",0.,-.20,0.),
              ("crown_plus",.20,0.,.009),("crown_minus",-.20,0.,.009),
              ("hollow_plus",.20,0.,-.009),("hollow_minus",-.20,0.,-.009)]
    for label,tilt_t,tilt_r,bow in profiles:
        gap=nominal_gap+arc*math.tan(math.radians(tilt_t))+rad*math.tan(math.radians(tilt_r))-bow*shape
        alpha,res=patch_equilibrium(aa,Cp,C0,rotor,gap,args.load)
        ua,reaction=rotor(alpha);up=Up@alpha
        va=von_mises(ab,ua,E,nu);vp=von_mises(pb,up,114000,.34);n=pos*pb.dx.shape[1]
        pressure=alpha/aa;eng=pressure>pressure.max()*.02
        cap_index=int(np.argmax(vp[:n]))
        cap_location=pb.global_coordinates().reshape(3,-1)[:,cap_index]
        row=dict(profile=label,active_site=args.active_site,passive_site=args.passive_site,
                 radial_offset_mm=args.radial_offset,tangential_offset_mm=args.tangential_offset,roll_deg=args.roll,
                 cells=len(aa),geometric_overlap_mm2=common_area,area_over_2pct_peak_mm2=aa[eng].sum(),
                 effective_uniform_area_mm2=args.load**2/np.sum(alpha**2/aa),
                 force_N=alpha.sum(),peak_cell_pressure_MPa=pressure.max(),rotor_MPa=va.max(),
                 cap_MPa=vp[:n].max(),cap_hot_x_mm=cap_location[0],cap_hot_y_mm=cap_location[1],
                 cap_hot_z_mm=cap_location[2],cap_p999_MPa=np.quantile(vp[:n],.999),
                 cap_over_yield_mm3=pb.dx.ravel()[:n][vp[:n]>828].sum(),
                 back_and_weld_MPa=vp[n:].max(),complementarity_mm=res)
        print(f"{label} contact {row['effective_uniform_area_mm2']:.4f} mm2, peaks {va.max():.1f}/{vp[:n].max():.1f}",flush=True)
        rows.append(row)
        for i,(r,t) in enumerate(idx):
            forces.append(dict(profile=label,radial_cell=r,tangential_cell=t,x=centers[i,0],y=centers[i,1],
                               area_mm2=aa[i],axial_N=alpha[i],mean_MPa=pressure[i]))
        args.output.mkdir(parents=True,exist_ok=True);write(args.output/"mating_contact.csv",rows);write(args.output/"contact_cells.csv",forces)
    paths=[args.model,ap,pp,bp,*passive.WELD_FILES,Path(__file__)]
    if args.face_profile:paths.append(args.face_profile)
    (args.output/"inputs.json").write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--model",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    for k,v in (("mesh",.19),("face-mesh",.085),("radial-offset",-.060),("tangential-offset",.020),("roll",.16),
                ("active-site",0.),("passive-site",0.),("load",64.)):p.add_argument("--"+k,type=float,default=v)
    p.add_argument("--radial-cells",type=int,default=5);p.add_argument("--arc-cells",type=int,default=12)
    choice=p.add_mutually_exclusive_group()
    choice.add_argument("--design-face",action="store_true")
    choice.add_argument("--face-profile",type=Path)
    main(p.parse_args())
