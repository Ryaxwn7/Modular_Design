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
from distributed_stops import integrated_stops
from contact_traction import ContactIterationLimit,traction_columns,supported_dofs,solve_profile
from coupled_contact import equilibrate
from vertex_stress import peak as vertex_peak


def rotation(deg):
    th=np.deg2rad(deg);c,s=np.cos(th),np.sin(th)
    return np.array([[c,-s],[s,c]])


def visible_undersides(local,planes):
    # Two downward-facing facets can overlap in projection at a relief edge.
    # At each XY position only the lower sheet is exposed to the other part.
    triangles=[row[0] for row in local]
    footprints=triangles.copy()
    tree=STRtree(triangles)
    for i,tri in enumerate(triangles):
        for j in tree.query(tri):
            if j<=i:continue
            common=tri.intersection(triangles[j])
            if common.area<1e-12:continue
            xy=np.array(common.exterior.coords)[:-1]
            delta=planes[i]-planes[j]
            height=xy@delta[:2]+delta[2]
            if height.max()<=1e-11:
                footprints[j]=footprints[j].difference(common)
            elif height.min()>=-1e-11:
                footprints[i]=footprints[i].difference(common)
            else:
                below=[]
                for a in range(len(xy)):
                    b=(a+1)%len(xy)
                    if height[a]<=0:below.append(xy[a])
                    if height[a]*height[b]<0:
                        below.append(xy[a]+(xy[b]-xy[a])*height[a]/(height[a]-height[b]))
                lower=Polygon(below)
                footprints[j]=footprints[j].difference(lower)
                footprints[i]=footprints[i].difference(common.difference(lower))
    return [(poly,*row[1:]) for poly,row in zip(footprints,local) if poly.area>1e-12]


def pressure_facets(mesh,basis,z,matrix,translation,*,formed=False,min_x=5.23,inner_floor=None,upward=False,whole_face=False):
    """Common x/y coordinates are the active stud's local frame."""
    facets=mesh.boundary_facets();ids=mesh.facets[:,facets]
    xyz=mesh.p[:,ids].transpose(2,1,0)
    centers=xyz.mean(axis=1)
    interior=mesh.p[:,mesh.t[:,mesh.f2t[0,facets]]].mean(axis=1).T
    xy=(xyz[:,:,:2]-translation)@matrix
    normal=np.cross(xyz[:,1]-xyz[:,0],xyz[:,2]-xyz[:,0])
    normal*=np.sign(np.sum(normal*(centers-interior),axis=1))[:,None]
    height=xyz[:,:,2]-z
    if formed:
        # Include the machined land and its shallow radius transitions. The
        # vertical shank and upper tip cannot engage this opposing shoulder.
        lower=np.full(len(xyz),-.002)
        upper=np.full(len(xyz),.04)
        if inner_floor is not None:
            near_inner=np.linalg.norm(centers[:,:2],axis=1)<4.50
            lower[near_inner]=min(-.002,inner_floor-z-.005)
            upper[near_inner]=max(.04,inner_floor-z+.035)
        window=-height if upward else height
        land=(window.min(axis=1)>lower)&(window.max(axis=1)<upper)&(
              np.linalg.norm(normal[:,:2],axis=1)<.35*abs(normal[:,2]))
    else:
        land=np.max(abs(height),axis=1)<.000025
    exposed=normal[:,2]>0 if upward else normal[:,2]<0
    keep=land&exposed
    if not whole_face:
        keep&=(xy[:,:,0].max(axis=1)>min_x)&(xy[:,:,0].min(axis=1)<5.97)&(
               xy[:,:,1].min(axis=1)<1.68)&(xy[:,:,1].max(axis=1)>-1.68)
    local=[];planes=[]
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
        plane=inv@height[k]
        local.append((poly,face_dofs,inv,nodes,plane[:2]))
        planes.append(-plane if upward else plane)
    if not local:raise ValueError("No physical pressure faces in the requested band")
    return visible_undersides(local,planes) if formed else local


def cell_weights(local,patches,ndof):
    polygons=[r[0] for r in local];tree=STRtree(polygons)
    rows=[];cols=[];vals=[]
    quad=np.eye(3)*.5+np.ones((3,3))/6
    for j,patch in enumerate(patches):
        integrated=0.
        for idx in tree.query(patch):
            poly,dofs,inv,nodes,_=local[idx];common=poly.intersection(patch)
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


def pressure_grid(face_a,face_p,nr,nt,band=(5.46,5.90)):
    common=union_all([r[0] for r in face_a]).intersection(union_all([r[0] for r in face_p]))
    # Clip to one bearing shoulder at a time so both lands have resolved cells.
    def sector(r0,r1,a,b):
        th=np.linspace(a,b,12);u=np.stack((np.cos(th),np.sin(th)),axis=1)
        return Polygon(np.vstack((r0*u,r1*u[::-1])))
    common=common.intersection(sector(*band,-.255,.255))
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


def support_condensation(mesh,basis,path_cap,path_back,angle,K,P,foundation,front_bias,rear_bias,distributed=False,hub_gap=None,key_depths=(.08,.08)):
    if distributed:
        master,T,sign,gaps,area=integrated_stops(mesh,basis,path_cap,path_back,26.+angle)
    else:
        entries=stops(mesh,basis,path_cap,path_back,26.,angle)
        keys=list(entries);nodes=np.array([k[0] for k in keys]);sign=np.array([k[1] for k in keys])
        gaps=np.array([entries[k][0] for k in keys]);area=np.array([entries[k][1] for k in keys])
        master,inv=np.unique(nodes,return_inverse=True)
        T=csc_matrix((sign,(np.arange(len(nodes)),inv)),shape=(len(nodes),len(master))).tocsr()
    gaps=gaps+np.where(sign>0,front_bias,rear_bias)
    if hub_gap is not None:
        master,T,gaps,area=supported_dofs(mesh,basis,master,T,gaps,area,angle,hub_gap,key_depths)
    kstop=foundation*area
    comp=np.stack(basis.split_indices());xyz=basis.doflocs[:,comp[0]].T
    a=np.argmin(np.linalg.norm(xyz-[0,4.5,52.],axis=1));b=np.argmin(np.linalg.norm(xyz-[0,-4.5,52.],axis=1))
    rigid=np.array([comp[0,a],comp[1,a],comp[0,b]] if hub_gap is None else [],dtype=int)
    internal=np.setdiff1d(np.arange(basis.N),np.r_[master,rigid])
    Kfm=K[internal][:,master].tocsc();factor=factor_spd(K[internal][:,internal])
    stamp=hashlib.sha256(b"coupled-stop-v2"+mesh.p.tobytes()+mesh.t.tobytes()+master.tobytes()+K.data[:200].tobytes()).hexdigest()[:20]
    cache=Path(tempfile.gettempdir())/"magdock-fem-cache"/f"{stamp}.npy"
    cache.parent.mkdir(exist_ok=True)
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
    state=np.where(master%3==2,.14,0.)
    seat_motion=np.zeros_like(gaps)
    axial_columns=np.asarray(P[comp[2]].sum(axis=0)).ravel()
    def equilibrium(alpha,with_tangent=False):
        nonlocal state
        f=B@alpha
        for _ in range(120):
            pen=T@state-gaps-seat_motion;R=kstop*np.maximum(pen,0)
            grad=S@state-f+T.T@R
            H=S.copy()
            update=(T.T@T.multiply((kstop*(pen>0))[:,None])).tocoo()
            H[update.row,update.col]+=update.data
            H.flat[::len(state)+1]+=1e-7
            if np.linalg.norm(grad,np.inf)<3e-6:break
            fac=cho_factor(H,lower=True,check_finite=False)
            delta=cho_solve(fac,-grad,check_finite=False);step=1.
            # Subtract the directional tangent analytically. Re-evaluating
            # two full energies loses the last Newton step by cancellation
            # near the free axial motion of a stiff rotor.
            elastic=delta@(S@delta)
            along=float(grad@delta)
            contact_step=T@delta
            old=np.maximum(pen,0.)
            while step>1e-10:
                new=np.maximum(pen+step*contact_step,0.)
                curved=(new-old)**2+2*old*(new-old-step*contact_step)
                diff=step*along+.5*(step*step*elastic+kstop@curved)
                if diff<=1e-4*step*along+1e-14:break
                step*=.5
            state+=step*delta
        else:raise ValueError(f"Rotor seat failed to equilibrate: {np.linalg.norm(grad,np.inf):.3g} N")
        if abs(sign@R[:len(sign)]-axial_columns@alpha)>.001:raise ValueError("Axial support force balance")
        if with_tangent:
            compliance=B.T@cho_solve(cho_factor(H,lower=True,check_finite=False),B,check_finite=False)
            return B.T@state,C+compliance
        u=np.zeros(basis.N);u[master]=state;u[internal]=solved@alpha-factor(Kfm@state)
        if hub_gap is not None:
            forces=P@alpha
            forces[master]-=T.T@R
            nodal=forces[comp].T
            ferr=np.linalg.norm(nodal.sum(axis=0))
            merr=np.linalg.norm(np.cross(xyz-[0.,0.,FACE],nodal).sum(axis=0))
            if ferr>.01 or merr>.04:
                raise ValueError(f"Unbalanced three-dimensional support: {ferr} N, {merr} N mm")
        return u,R
    if hub_gap is not None:
        def simultaneous(a,compliance,face_gap,load):
            nonlocal state
            state,force,error=equilibrate(S,B,T,gaps,kstop,state,a,compliance,face_gap,load)
            return force,np.r_[force,force],error
        equilibrium.simultaneous=simultaneous
    def joint(compliance,face_gap,wrench_map,load,housing=None,seat_offset=0.):
        from joint_equilibrium import solve_joint
        nonlocal state,seat_motion
        # Additional contact columns act directly between the two stationary
        # faces. They have zero virtual work on the moving rotor DOFs.
        transfer=np.pad(B,((0,0),(0,len(face_gap)-B.shape[1])))
        state,force,pose,slack,seat_motion=solve_joint(S,transfer,T,gaps+seat_offset,kstop,state,compliance,face_gap,wrench_map,load,housing)
        seat_motion+=seat_offset
        return force,pose,slack
    equilibrium.joint=joint
    return C,equilibrium


def passive_compliance(mesh,basis,K,P,angle,return_solver=False):
    c,s=np.cos(np.radians(-angle)),np.sin(np.radians(-angle))
    def grip(x):
        r=np.maximum(abs(c*x[0]+s*x[1]+2),abs(-s*x[0]+c*x[1]+3.25))
        return ((x[2]>44.501)&(x[2]<51.15)&np.isclose(r,1.10))|((x[2]>44.001)&(x[2]<51.35)&np.isclose(r,2.10))
    fixed=basis.get_dofs(facets=mesh.facets_satisfying(grip,boundaries_only=True)).all()
    free=np.setdiff1d(np.arange(basis.N),fixed)
    f=factor_spd(K[free][:,free])
    def solve(columns):
        displacement=np.zeros((basis.N,columns.shape[1]))
        for i in range(0,columns.shape[1],6):
            displacement[free,i:i+6]=f(columns[free,i:i+6].toarray())
        return displacement
    U=solve(P)
    C=P.T@U
    if np.max(abs(C-C.T))>1.e-7:raise ValueError("Passive Maxwell reciprocity")
    result=((C+C.T)/2,U)
    return (*result,solve) if return_solver else result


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
    raise ContactIterationLimit("Coupled contact did not satisfy nonpenetration and equal approach")


def von_mises(basis,u,E,nu):
    eps=basis.interpolate(u).grad.reshape(3,3,-1);sig=E/(2*(1+nu))*(eps+eps.swapaxes(0,1))
    dev=sig-np.eye(3)[:,:,None]*np.trace(sig)/3
    return np.sqrt(1.5)*np.linalg.norm(dev,axis=(0,1))


def design_pressure(basis, response, area, load, n_cap, E, nu):
    """Redistribute a fixed hook force over the available land to unload cap hotspots."""
    uniform=load*area/area.sum()
    force=uniform.copy()
    points={}
    for _ in range(12):
        stress=von_mises(basis,response@force,E,nu)[:n_cap]
        peak=int(np.argmax(stress))
        if peak in points:
            break
        element,local_q=divmod(peak,basis.dx.shape[1])
        local=basis.with_elements([element])
        fields=[]
        for column in response.T:
            gradient=local.interpolate(column).grad[:,:,0,local_q]
            sigma=E/(2*(1+nu))*(gradient+gradient.T)
            fields.append((sigma-np.eye(3)*np.trace(sigma)/3).ravel()*np.sqrt(1.5))
        points[peak]=np.asarray(fields).T*uniform[None,:]/1000
        def objective(x):
            return x[-1]+.001*np.mean((x[:-1]-1)**2)
        def constraints(x):
            return np.array([x[-1]-np.linalg.norm(S@x[:-1]) for S in points.values()])
        def gradients(x):
            rows=[]
            for S in points.values():
                vector=S@x[:-1]
                rows.append(np.r_[-vector@S/max(1e-15,np.linalg.norm(vector)),1.])
            return np.asarray(rows)
        result=minimize(objective,np.r_[force/uniform,stress[peak]/1000+.001],method="SLSQP",
                        jac=lambda x:np.r_[.002*(x[:-1]-1)/len(force),1.],
                        bounds=[(0.,2.5)]*len(force)+[(0.,None)],
                        constraints=[dict(type="eq",fun=lambda x:uniform@x[:-1]/load-1,
                                          jac=lambda x:np.r_[uniform/load,0.]),
                                     dict(type="ineq",fun=constraints,jac=gradients)],options=dict(ftol=1e-7,maxiter=700))
        if not result.success:
            raise ValueError("Could not establish a balanced pressure target: "+result.message)
        force=result.x[:-1]*uniform
    return force


def write(path,rows):
    with path.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)


def main(args):
    cfg=json.loads(args.model.read_text());ap,pp,bp=(HERE/cfg[key] for key in ("rotor","cap","back"))
    if args.formed_rotor:
        if args.crown:
            raise ValueError("The supplied rotor already includes its design crown")
        ap=args.formed_rotor
    formed_cap=cfg.get("formed_receiver",False)
    advance=cfg.get("hook_advance_mm",0.)
    hook_face=FACE-.335+advance
    if formed_cap and (args.crown or args.design_face or args.design_stress_face or args.face_profile):
        raise ValueError("The supplied receiver already includes the physical bearing profile")
    passive.STEP=pp;passive.BACK=bp;passive.OUTER_ONLY=True;passive.NEAR_RIM_BAND=True
    passive.WELD_FILES=[next(bp.parent.glob("*rim_laser_weld.step")),*sorted(bp.parent.glob("*hub_plug_weld_*.step"))]
    paths=[args.model,ap,pp,bp,*passive.WELD_FILES,Path(__file__),HERE/"rotor_contact.py",
           Path(passive.__file__),HERE/"back_body_fem.py",HERE/"distributed_stops.py",HERE/"contact_traction.py",
           HERE/"coupled_contact.py"]
    if args.face_profile:paths.append(args.face_profile)
    if args.rotor_alloy:paths.append(args.rotor_alloy)
    if args.vertex_stress:paths.append(HERE/"vertex_stress.py")
    input_hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    passive.RIM_IN,passive.RIM_OUT=cfg["weld_radii_mm"];passive.RIM_MESH=.10
    dual="inner_bearing" in cfg
    if args.land_step and not dual:
        raise ValueError("Differential land height needs a two-shoulder model")
    passive.INNER_LAND=dual
    bearing=cfg.get("inner_bearing",{})
    extension=bearing.get("inward_extension_mm",0.)
    passive.INNER_EXTENSION=extension
    passive.REFINE_PEER_LANDS=bool(extension or bearing.get("radial_relief"))
    passive.LIP_THICKNESS=cfg.get("lip_thickness_mm",.334);passive.OUTER_EDGE=cfg["receiver_edge_max_mm"];passive.LIP_MESH=args.face_mesh
    passive.START_DEG=20.5;passive.BEARING_LENGTH=2.2;passive.BEARING_WIDTH=.085
    elem=ElementVector(ElementTetP2())
    mesh_options=[args.mesh,args.face_mesh,args.active_site,args.passive_site,bool(args.formed_rotor),formed_cap,
                  args.receiver_local_mesh,args.receiver_surface_algorithm,passive.os.environ.get("MAGDOCK_GMSH_ALGORITHM")]
    mesh_inputs={k:v for k,v in input_hashes.items() if k.endswith(".step") or k in
                 (args.model.name,"rotor_contact.py","receiver_lip_fem.py")}
    signature=hashlib.sha256(json.dumps([mesh_options,mesh_inputs],sort_keys=True).encode()).hexdigest()
    mesh_file=getattr(args,"reuse_mesh",None)
    if mesh_file:
        from skfem import MeshTet
        with np.load(mesh_file) as stored:
            if stored["signature"].item()!=signature:
                raise ValueError("Saved mesh does not match the CAD solids, mesh generator or settings")
            abmesh=MeshTet(stored["rotor_xyz"],stored["rotor_tets"],sort_t=False)
            pr_mesh=MeshTet(stored["peer_xyz"],stored["peer_tets"],sort_t=False)
            pos=int(stored["cap_elements"].item())
    else:
        pr_mesh,pos=passive.grid(args.mesh,args.passive_site,split_flat=not formed_cap,
                                local_mesh=args.receiver_local_mesh,surface_algorithm=args.receiver_surface_algorithm)
        abmesh=rotor_mesh(ap,args.mesh,args.active_site,5.67,.06,2.05,3.5,.085,args.face_mesh,
                          split_flat=not args.formed_rotor,advance=advance,inner_land=dual,inner_extension=extension)
    args.output.mkdir(parents=True,exist_ok=True)
    saved=args.output/"pressure_mesh.npz"
    if mesh_file is None or mesh_file.resolve()!=saved.resolve():
        np.savez_compressed(saved,signature=signature,rotor_xyz=abmesh.p,rotor_tets=abmesh.t,
                            peer_xyz=pr_mesh.p,peer_tets=pr_mesh.t,cap_elements=pos)
    if args.mesh_only:
        (args.output/"mesh_inputs.json").write_text(json.dumps(dict(inputs=input_hashes,mesh_options=mesh_options,
            mesh_signature=signature,receiver_elements=pr_mesh.nelements,rotor_elements=abmesh.nelements),indent=2))
        return
    ab=Basis(abmesh,elem,intorder=2);pb=Basis(pr_mesh,elem,intorder=2)
    # The opposing x axis is rotated 60 degrees; the active carrier has turned 26.
    M=rotation(34+args.roll)@np.diag([1.,-1.])
    shift=rotation(34.)@np.array([args.radial_offset,args.tangential_offset])
    min_x=3.93-extension if dual else 5.23
    fa=pressure_facets(abmesh,ab,hook_face,np.eye(2),np.zeros(2),formed=bool(args.formed_rotor),min_x=min_x)
    fp=pressure_facets(pr_mesh,pb,FACE-passive.LIP_THICKNESS,M,shift,formed=formed_cap,min_x=min_x,
                       inner_floor=bearing.get("receiver_floor_mm"))
    patches,idx,common_area=pressure_grid(fa,fp,args.radial_cells,args.arc_cells)
    if dual:
        extra,inner_idx,inner_area=pressure_grid(fa,fp,args.radial_cells,args.arc_cells,(4.12-extension,4.47))
        inner_idx[:,0]+=args.radial_cells
        patches+=extra
        idx=np.vstack((idx,inner_idx))
        common_area+=inner_area
    if args.vertex_stress:
        from shapely.geometry import mapping
        args.output.mkdir(parents=True,exist_ok=True)
        (args.output/"projected_contact_cells.json").write_text(json.dumps([
            dict(radial_cell=int(i),tangential_cell=int(j),polygon=mapping(poly))
            for (i,j),poly in zip(idx,patches,strict=True)]))
    aa=np.array([p.area for p in patches]);centers=np.array([p.centroid.coords[0] for p in patches])
    angle=np.arctan2(centers[:,1],centers[:,0]);arc=angle*5.66;rad=np.linalg.norm(centers,axis=1)
    Pa=cell_weights(fa,patches,ab.N);Pp=cell_weights(fp,patches,pb.N)
    nominal_gap=np.zeros_like(rad)
    if args.formed_rotor:
        nominal_gap+=np.asarray(Pa.T@(ab.doflocs[2]-hook_face)).ravel()
    if formed_cap:
        nominal_gap+=np.asarray(Pp.T@(pb.doflocs[2]-(FACE-passive.LIP_THICKNESS))).ravel()
    if (args.formed_rotor or formed_cap) and np.ptp(nominal_gap)<.0001:
        raise ValueError("The measured contact cells do not resolve a curved face")
    shear=np.asarray(args.shear_xy)/args.load
    combined=args.master_side is not None or np.any(shear)
    if combined:
        if args.design_face or args.design_stress_face:
            raise ValueError("Use the manufactured surface for the combined proof")
        Pa,Pp=traction_columns(Pa,Pp,fa,fp,patches,M,args.master_side,shear)
    print(f"{len(patches)} common pressure cells, {common_area:.5f} mm2, {abmesh.nelements}/{pr_mesh.nelements} tetrahedra",flush=True)
    cap_E,cap_nu=(109600.,.32) if args.beta_cap else (114000.,.34)
    mu=114000/2.68;Kp=linear_elasticity(114000*.34/(1.34*.32),mu).assemble(pb).tocsc()
    lid_basis=pb.with_elements(np.arange(pos))
    if args.beta_cap:
        Kp+=linear_elasticity(cap_E*cap_nu/((1+cap_nu)*(1-2*cap_nu))-114000*.34/(1.34*.32),
                              cap_E/(2*(1+cap_nu))-mu).assemble(lid_basis).tocsc()
    Cp,Up=passive_compliance(pr_mesh,pb,Kp,Pp,args.passive_site);del Kp
    E,nu,hook_yield=109600.,.32,1103.
    if args.rotor_alloy:
        alloy=json.loads(args.rotor_alloy.read_bytes())
        E=alloy["E_MPa"]
        nu=E/(2*alloy["G_MPa"])-1 if args.rotor_nu is None else args.rotor_nu
        hook_yield=alloy["minimum_yield_MPa"]
    elif args.rotor_nu is not None:
        raise ValueError("The Poisson ratio sensitivity requires a comparison alloy")
    Ka=linear_elasticity(E*nu/((1+nu)*(1-2*nu)),E/(2*(1+nu))).assemble(ab).tocsc()
    C0,rotor=support_condensation(abmesh,ab,pp,bp,args.active_site,Ka,Pa,40000.,.010,.005,args.distributed_stops,
                                  cfg["hub_gap_mm"] if combined else None,args.key_depths);del Ka
    if args.design_face or args.design_stress_face or args.face_profile:
        # A smooth surface in the hook's coordinates is transferable to other
        # offsets. A positive value is stock removed from the contact surface.
        x=rad-5.72
        modes=np.column_stack([np.ones_like(x),x,arc,x*x,x*arc,arc*arc])
        if args.design_face or args.design_stress_face:
            target=args.load*aa/aa.sum()
            if args.design_stress_face:
                target=design_pressure(pb,Up,aa,args.load,pos*pb.dx.shape[1],cap_E,cap_nu)
            stop_deflection,_=rotor(target,True)
            gap=-(stop_deflection+(Cp+C0)@target)
            weights=np.sqrt(aa)
            coef=np.linalg.lstsq(modes*weights[:,None],gap*weights,rcond=None)[0]
            coef[0]-=np.min(modes@coef)
            args.output.mkdir(parents=True,exist_ok=True)
            (args.output/"face_profile.json").write_text(json.dumps({
                "terms":["1","r-5.72","theta*5.66","(r-5.72)^2","(r-5.72)*theta*5.66","(theta*5.66)^2"],
                "coefficients":coef.tolist(),"target_load_N":args.load,"design_offset_mm":args.radial_offset,
                "target_distribution":"cap_stress" if args.design_stress_face else "uniform",
                "peak_to_valley_mm":float(np.ptp(modes@coef))},indent=2))
        else:
            coef=json.loads(args.face_profile.read_text())["coefficients"]
        nominal_gap=modes@coef
    # A specified design crown is tied to the hook centerline. Its shape
    # stays fixed as the mating face shifts across it.
    nominal_gap=nominal_gap-args.crown*np.cos(np.pi*arc/2.15)
    if dual:
        nominal_gap+=args.land_step*(rad<4.47)
    rows=[];forces=[]
    # Flatness defects can favor either end of the shared land. Crown and local
    # high points are separate shape sensitivities, not a statistical tolerance.
    shape=np.cos(np.pi*(arc-arc.mean())/max(.01,np.ptp(arc)))
    profiles=[("flat",0.,0.,0.),("tangent_plus",.20,0.,0.),("tangent_minus",-.20,0.,0.),
              ("radial_plus",0.,.20,0.),("radial_minus",0.,-.20,0.),
              ("crown_plus",.20,0.,.009),("crown_minus",-.20,0.,.009),
              ("hollow_plus",.20,0.,-.009),("hollow_minus",-.20,0.,-.009)]
    for amplitude in args.extra_bow:
        for sign in (-1,1):
            profiles.append((f"bow_{amplitude:+g}_tilt_{sign:+d}",.20*sign,0.,amplitude))
    lateral=centers[:,1] if dual else arc
    gaps=[nominal_gap+lateral*math.tan(math.radians(t))+rad*math.tan(math.radians(r))-bow*shape
          for _,t,r,bow in profiles]
    if getattr(args,"response_from",None):
        from face_response import export
        if not dual or not np.any(shear) or args.output.resolve()==args.response_from.resolve():
            raise ValueError("Use a separate sizing folder for the completed two-land combined-load study")
        export(args.output,args.response_from,input_hashes,[row[0] for row in profiles],centers,centers@M.T+shift,aa,
               gaps,Cp,C0,rotor,Up,pb,pos,cap_E,cap_nu)
        return
    sizing_output=getattr(args,"sizing_response",None)
    response_states=[]
    for (label,_,_,_),gap in zip(profiles,gaps,strict=True):
        alpha,forces3d,res=solve_profile(patch_equilibrium,aa,Cp,C0,rotor,gap,args.load,np.any(shear))
        if sizing_output:
            response_states.append(forces3d.copy())
        ua,reaction=rotor(forces3d);up=Up@forces3d
        va=von_mises(ab,ua,E,nu);vp=von_mises(pb,up,114000,.34);n=pos*pb.dx.shape[1]
        if args.beta_cap:
            vp[:n]=von_mises(lid_basis,up,cap_E,cap_nu)
        xyz=lid_basis.global_coordinates().reshape(3,-1)
        radius=np.hypot(xyz[0],xyz[1])
        # Bounding bands deliberately include all angular stations of the
        # plugs and the full possible axial extent of the peripheral weld.
        inner_distance=np.maximum(0.,radius-4.35)
        rim_distance=np.hypot(np.maximum.reduce([cfg["weld_radii_mm"][0]-radius,
                         radius-cfg["weld_radii_mm"][1],np.zeros_like(radius)]),
                         np.maximum.reduce([52.69-xyz[2],xyz[2]-52.87,np.zeros_like(radius)]))
        near_weld=np.minimum(inner_distance,rim_distance)
        pressure=alpha/aa;eng=pressure>pressure.max()*.02
        cap_index=int(np.argmax(vp[:n]))
        cap_location=pb.global_coordinates().reshape(3,-1)[:,cap_index]
        hook_location=ab.global_coordinates().reshape(3,-1)[:,np.argmax(va)]
        row=dict(profile=label,nominal_crown_mm=args.crown,active_site=args.active_site,passive_site=args.passive_site,
                 radial_offset_mm=args.radial_offset,tangential_offset_mm=args.tangential_offset,roll_deg=args.roll,
                 cells=len(aa),geometric_overlap_mm2=common_area,area_over_2pct_peak_mm2=aa[eng].sum(),
                 effective_uniform_area_mm2=args.load**2/np.sum(alpha**2/aa),
                 force_N=alpha.sum(),peak_cell_pressure_MPa=pressure.max(),rotor_MPa=va.max(),
                 hook_hot_x_mm=hook_location[0],hook_hot_y_mm=hook_location[1],hook_hot_z_mm=hook_location[2],
                 hook_over_yield_mm3=ab.dx.ravel()[va>hook_yield].sum(),
                 hook_material=alloy["name"] if args.rotor_alloy else "Ti1023",
                 hook_E_MPa=E,hook_nu=nu,hook_yield_MPa=hook_yield,
                 cap_material="Ti1023" if args.beta_cap else "Ti64",cap_MPa=vp[:n].max(),
                 cap_within_0p30_mm_of_weld_MPa=vp[:n][near_weld<=.30].max(),
                 cap_within_0p50_mm_of_weld_MPa=vp[:n][near_weld<=.50].max(),
                 cap_hot_x_mm=cap_location[0],cap_hot_y_mm=cap_location[1],
                 cap_hot_z_mm=cap_location[2],cap_p999_MPa=np.quantile(vp[:n],.999),
                 cap_over_yield_mm3=pb.dx.ravel()[:n][vp[:n]>(1103 if args.beta_cap else 828)].sum(),
                 back_and_weld_MPa=vp[n:].max(),complementarity_mm=res)
        if args.formed_rotor or formed_cap:
            row["nominal_crown_mm"]=""
            row["measured_cell_height_range_mm"]=float(np.ptp(nominal_gap))
        if combined:
            row.update(master_side=args.master_side or "axial",shear_x_N=args.shear_xy[0],shear_y_N=args.shear_xy[1])
        if dual:
            inner=rad<4.47
            row.update(inner_force_N=alpha[inner].sum(),outer_force_N=alpha[~inner].sum(),
                       inner_overlap_mm2=aa[inner].sum(),outer_overlap_mm2=aa[~inner].sum(),
                       inner_step_error_mm=args.land_step)
        if args.vertex_stress:
            for name,body,u,modulus,poisson,cells,gauss_peak in (
                    ("rotor",ab,ua,E,nu,None,va.max()),
                    ("cap",pb,up,cap_E,cap_nu,np.arange(pos),vp[:n].max()),
                    ("back_and_weld",pb,up,114000.,.34,np.arange(pos,pb.mesh.nelements),vp[n:].max())):
                value,element,point=vertex_peak(body,u,modulus,poisson,cells)
                if value<gauss_peak-1e-5:raise ValueError("Element vertex maximum below quadrature peak")
                row[name+"_vertex_MPa"]=value
                row[name+"_vertex_tet"]=element
                for axis,coord in zip("xyz",point):row[name+"_vertex_"+axis+"_mm"]=coord
        print(f"{label} contact {row['effective_uniform_area_mm2']:.4f} mm2, peaks {va.max():.1f}/{vp[:n].max():.1f}",flush=True)
        rows.append(row)
        for i,(r,t) in enumerate(idx):
            forces.append(dict(profile=label,radial_cell=r,tangential_cell=t,x=centers[i,0],y=centers[i,1],
                               initial_gap_mm=nominal_gap[i],area_mm2=aa[i],axial_N=alpha[i],mean_MPa=pressure[i],
                               shear_distribution_weight_N=forces3d[len(alpha)+i] if np.any(shear) else 0.))
        args.output.mkdir(parents=True,exist_ok=True);write(args.output/"mating_contact.csv",rows);write(args.output/"contact_cells.csv",forces)
    if any(hashlib.sha256(p.read_bytes()).hexdigest()!=input_hashes[p.name] for p in paths):
        raise ValueError("The run inputs changed before the profile sweep completed")
    (args.output/"inputs.json").write_text(json.dumps(input_hashes,indent=2))
    (args.output/"parameters.json").write_text(json.dumps(vars(args),default=str,indent=2))
    if sizing_output:
        from face_response import export
        if not dual or not np.any(shear) or not args.vertex_stress:
            raise ValueError("Sizing response requires two formed lands, shear and vertex stresses")
        export(sizing_output,args.output,input_hashes,[row[0] for row in profiles],centers,centers@M.T+shift,aa,
               gaps,Cp,C0,rotor,Up,pb,pos,cap_E,cap_nu,solved=response_states)


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--model",type=Path,required=True);p.add_argument("--output",type=Path,required=True)
    for k,v in (("mesh",.19),("face-mesh",.085),("radial-offset",-.060),("tangential-offset",.020),("roll",.16),
                ("active-site",0.),("passive-site",0.),("load",64.)):p.add_argument("--"+k,type=float,default=v)
    p.add_argument("--radial-cells",type=int,default=5);p.add_argument("--arc-cells",type=int,default=12)
    p.add_argument("--extra-bow",type=float,nargs="+",default=[],help="Additional signed axial form errors in mm")
    p.add_argument("--land-step",type=float,default=0.,help="Additional gap at the inner shoulder relative to the outer shoulder, mm")
    p.add_argument("--key-depths",type=float,nargs=2,default=[.08,.08],metavar=("LOWER","UPPER"),
                   help="Engaged straight torque-key flank depths for the two directions, mm")
    p.add_argument("--crown",type=float,default=0.,help="Nominal central height of a 2.15 mm cosine crown on the hook")
    p.add_argument("--beta-cap",action="store_true",help="Use AMS4984 properties on the receiver cap, retaining Ti64 in welds and backing")
    p.add_argument("--rotor-alloy",type=Path)
    p.add_argument("--rotor-nu",type=float,help="Poisson ratio for sensitivity of the comparison alloy")
    p.add_argument("--receiver-local-mesh",nargs=5,type=float,metavar=("X","Y","Z","R","H"),
                   help="Local receiver mesh core center, radius and target edge size in the clocked mesh frame, mm")
    p.add_argument("--receiver-surface-algorithm",type=int,choices=(5,6),help="Gmsh Delaunay or frontal-Delaunay surface mesh")
    p.add_argument("--mesh-only",action="store_true",help="Write both meshes and input provenance before a full stress run")
    p.add_argument("--vertex-stress",action="store_true",help="Recover unsmoothed element-side P2 vertex stresses and export projected pressure cells")
    p.add_argument("--response-from",type=Path,help="Extract a sizing response from a completed pressure and vertex-stress sweep")
    p.add_argument("--reuse-mesh",type=Path,help="Replay an exact saved finite element discretization")
    p.add_argument("--sizing-response",type=Path,help="Record the response to receiver face changes on this same solved mesh")
    p.add_argument("--distributed-stops",action="store_true",help="Integrate the nonlinear pressure law over the actual projected stop area")
    p.add_argument("--master-side",choices=("axial","hook","receiver"),help="Contact normal and free in-plane motion on the hub and dog flanks")
    p.add_argument("--shear-xy",nargs=2,type=float,default=[0.,0.],help="Additional per-hook in-plane force in N")
    choice=p.add_mutually_exclusive_group()
    choice.add_argument("--design-face",action="store_true")
    choice.add_argument("--design-stress-face",action="store_true")
    choice.add_argument("--face-profile",type=Path)
    choice.add_argument("--formed-rotor",type=Path,help="Read the pressure land and its axial form from this machined STEP solid")
    main(p.parse_args())
