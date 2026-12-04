"""Frictionless axial stops on the actual rotating Ti head, including initial gaps."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import tempfile
import gmsh
import numpy as np
from scipy.linalg import cho_factor,cho_solve
from scipy.sparse import coo_matrix
from skfem import Basis, ElementTetP2, ElementVector, FacetBasis, LinearForm, MeshTet
from skfem.models.elasticity import linear_elasticity
from back_body_fem import HERE,ref,factor_spd
from receiver_lip_fem import node_indices,radial_range

FACE=53.56
MODEL_CACHE={}


def rotor_mesh(path,h,angle,ri,width,length,patch_angle,refinement,bearing_refinement,*,split_flat=True,advance=0.,inner_land=False,inner_extension=0.,joint_lands=False):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0);gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ;part=occ.importShapes(str(path))
        if angle:occ.rotate(part,0,0,0,0,0,1,-math.radians(angle))
        z=FACE-.335+advance;ro=ri+width;t=length/(ri+ro);beta=math.radians(patch_angle)
        if split_flat:
            center=occ.addPoint(0,0,z)
            p=[occ.addPoint(r*math.cos(a+beta),r*math.sin(a+beta),z) for r,a in ((ri,-t),(ro,-t),(ro,t),(ri,t))]
            wire=occ.addCurveLoop([occ.addLine(p[0],p[1]),occ.addCircleArc(p[1],center,p[2]),occ.addLine(p[2],p[3]),occ.addCircleArc(p[3],center,p[0])])
            occ.fragment(part,[(2,occ.addPlaneSurface([wire]))])
        occ.synchronize();gmsh.option.setNumber("Mesh.MeshSizeMin",min(v for v in (h,refinement,bearing_refinement) if v))
        gmsh.option.setNumber("Mesh.MeshSizeMax",.39);gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary",0)
        box=gmsh.model.mesh.field.add("Box")
        for k,v in dict(XMin=4.05,XMax=5.95,YMin=-1.65,YMax=1.65,ZMin=51.7,ZMax=53.6+advance,VIn=h,VOut=.39,Thickness=.3).items():
            gmsh.model.mesh.field.setNumber(box,k,v)
        fields=[box]
        if refinement:
            for y in (-1.17,1.17):
                ball=gmsh.model.mesh.field.add("Ball")
                for k,v in dict(XCenter=5.46,YCenter=y,ZCenter=52.19,Radius=.26,Thickness=.20,
                                VIn=refinement,VOut=.39).items():gmsh.model.mesh.field.setNumber(ball,k,v)
                fields.append(ball)
        if bearing_refinement:
            band=gmsh.model.mesh.field.add("Box")
            for k,v in dict(XMin=5.59,XMax=5.80,YMin=-1.45,YMax=1.47,ZMin=53.185+advance,ZMax=53.32+advance,
                            VIn=bearing_refinement,VOut=.39,Thickness=.14).items():gmsh.model.mesh.field.setNumber(band,k,v)
            fields.append(band)
            if inner_land:
                inner=gmsh.model.mesh.field.add("Box")
                for k,v in dict(XMin=3.97-inner_extension,XMax=4.48,YMin=-1.07,YMax=1.07,ZMin=z-.11,ZMax=z+.23,
                                VIn=bearing_refinement,VOut=.39,Thickness=.14).items():
                    gmsh.model.mesh.field.setNumber(inner,k,v)
                fields.append(inner)
        if len(fields)>1:
            background=gmsh.model.mesh.field.add("Min")
            gmsh.model.mesh.field.setNumbers(background,"FieldsList",fields)
        else:background=box
        gmsh.model.mesh.field.setAsBackgroundMesh(background)
        if joint_lands:
            def size(dim,tag,x,y,z,lc):
                phase=(math.degrees(math.atan2(y,x))+60.)%120.-60.
                r=math.hypot(x,y)
                if abs(phase)<16. and 3.85<r<5.98 and 52.36<z<53.54:
                    near_face=(3.89<r<4.55 or 5.46<r<5.94) and (52.77<z<52.91 or 53.23<z<53.36)
                    lc=min(lc,bearing_refinement if near_face else h)
                return lc
            gmsh.model.mesh.setSizeCallback(size)
        gmsh.model.mesh.generate(3)
        tags,pts,_=gmsh.model.mesh.getNodes();_,t=gmsh.model.mesh.getElementsByType(4)
        order=np.argsort(tags);conn=node_indices(tags,order,t)
        used,inverse=np.unique(conn,return_inverse=True)
        return MeshTet(pts.reshape(-1,3)[used].T,inverse.reshape(-1,4).T)
    finally:gmsh.finalize()


def stops(mesh,basis,cap,back,turn,orientation):
    # Intersect an axial ray with the planar machining seats in the stationary CAD.
    fids=mesh.boundary_facets();ids=mesh.facets[:,fids];v=mesh.p[:,ids].transpose(2,1,0)
    n=np.cross(v[:,1]-v[:,0],v[:,2]-v[:,0])
    area=np.linalg.norm(n,axis=1)/2
    centers=v.mean(axis=1);inside=mesh.p[:,mesh.t[:,mesh.f2t[0,fids]]].mean(axis=1).T
    n*=np.sign(((centers-inside)*n).sum(axis=1))[:,None]
    zflat=np.ptp(v[:,:,2],axis=1)<1e-5
    r=np.hypot(centers[:,0],centers[:,1]);z=centers[:,2]-FACE
    index=np.flatnonzero(zflat&((n[:,2]>0)&(z>=-1.46)&(z<=-1.39)|
                          (n[:,2]<0)&(z>=-1.74)&(z<=-1.68)&(r<3.91)))
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0)
        occ=gmsh.model.occ
        surfaces={}
        for sign,path in ((1,cap),(-1,back)):
            solid=occ.importShapes(str(path))[0];occ.synchronize()
            planes={}
            for _,sid in gmsh.model.getBoundary([solid],oriented=False):
                b=gmsh.model.getBoundingBox(2,sid)
                if b[5]-b[2]<1e-5:planes.setdefault(round((b[5]+b[2])/2,6),[]).append(sid)
            surfaces[sign]=planes
        gmsh.option.setNumber("Mesh.MeshSizeMax",.24);gmsh.option.setNumber("Mesh.MeshSizeMin",.11)
        gmsh.model.mesh.generate(2)
        tags,coords,_=gmsh.model.mesh.getNodes();order=np.argsort(tags);points=coords.reshape(-1,3)[:,:2]
        samples={}
        for sign,planes in surfaces.items():
            prepared={}
            for zlevel,sids in planes.items():
                verts=np.concatenate([gmsh.model.mesh.getElementsByType(2,sid)[1] for sid in sids])
                xy=points[node_indices(tags,order,verts)].reshape(-1,3,2)
                prepared[zlevel]=(xy,xy.min(axis=1),xy.max(axis=1))
            samples[sign]=prepared
        def contains(data,x,y):
            tri,lo,hi=data
            pts=tri[(lo[:,0]<=x)&(hi[:,0]>=x)&(lo[:,1]<=y)&(hi[:,1]>=y)]
            edges=np.roll(pts,-1,axis=1)-pts
            off=np.array([x,y])-pts
            side=edges[:,:,0]*off[:,:,1]-edges[:,:,1]*off[:,:,0]
            return np.any((side>=-1e-10).all(axis=1)|(side<=1e-10).all(axis=1))
        angle=math.radians(turn+orientation);c,s=math.cos(angle),math.sin(angle)
        local={};projection={}
        for j in index:
            sign=int(np.sign(n[j,2]))
            planes=samples[sign]
            face_nodes=basis.get_dofs(facets=np.array([fids[j]])).all(["u^3"])
            for node in face_nodes:
                key=int(node),sign
                if key not in projection:
                    x,y,z0=basis.doflocs[:,node];x,y=c*x-s*y,s*x+c*y;z0+=.70
                    phase=(math.degrees(math.atan2(y,x))+360.)%360.
                    group=f"{'front' if sign>0 else 'rear'}_{round(phase/120)%3}"
                    possible=sorted((sign*(zz-z0),zz) for zz in planes if -.00002<=sign*(zz-z0)<.181)
                    projection[key]=next(((max(0.,gap),group) for gap,zz in possible if contains(planes[zz],x,y)),None)
                if projection[key] is not None:
                    gap,group=projection[key]
                    if key not in local:local[key]=[gap,0.,group]
                    local[key][1]+=area[j]/len(face_nodes)
        return local
    finally:gmsh.finalize()


def dog_sidewalls(mesh,basis,args):
    """Trace six actual angular pocket flanks where the fixed housing teeth engage."""
    facets=mesh.boundary_facets()
    corners=mesh.p[:,mesh.facets[:,facets]].transpose(2,1,0)
    center=corners.mean(axis=1)
    interior=mesh.p[:,mesh.t[:,mesh.f2t[0,facets]]].mean(axis=1).T
    n=np.cross(corners[:,1]-corners[:,0],corners[:,2]-corners[:,0])
    twice_area=np.linalg.norm(n,axis=1)
    n*=np.sign(((center-interior)*n).sum(axis=1))[:,None]/twice_area[:,None]
    r=np.linalg.norm(center[:,:2],axis=1)
    phase=np.degrees(np.arctan2(center[:,1],center[:,0]))
    keys=[]
    for k in range(3):
        for j,edge in enumerate((100.5-.35,105.8+.35)):
            depth=getattr(args,"key_depths",(.08,.08))[j]
            if depth<=0:
                raise ValueError("One torque-key direction has no guaranteed engagement")
            deg=edge-args.turn-args.position+120*k
            dist=(phase-deg+180.)%360.-180.
            use=np.flatnonzero((abs(dist)<.003)&(r>=4.769)&(r<=5.411)&(abs(n[:,2])<.001)&
                              (center[:,2]>FACE-1.566)&(center[:,2]<FACE-1.423))
            weights={}
            for facet in use:
                dofs=basis.get_dofs(facets=facets[facet:facet+1]).all(["u^1"])
                points=basis.doflocs[:,dofs].T
                # Trim to the supported axial flank and guaranteed radial width.
                usable=dofs[(points[:,2]>=FACE-1.4251-depth)&(np.linalg.norm(points[:,:2],axis=1)>=4.799)&
                            (np.linalg.norm(points[:,:2],axis=1)<=5.381)]
                for dof in usable:weights[dof]=weights.get(dof,0.)+twice_area[facet]/(2*len(usable))
            if not weights:raise ValueError(f"No measured tooth flank at {deg} deg")
            total=sum(weights.values())
            normal=n[use,:2].mean(axis=0)
            for dof,weight in weights.items():keys.append((dof,normal,.54*depth*weight/total,2*k+j))
    # A second radial datum is the machined R3.735 hub inside the R3.770 rotor.
    # Remove the three actual J-lane sectors. The straight bore is 0.195 mm high
    # in the loaded seat. A unilateral lower-bound foundation admits local compliance.
    phase_locked=(phase+args.turn+args.position)%120.
    rvertices=np.linalg.norm(corners[:,:,:2],axis=2)
    bore=np.flatnonzero((np.max(abs(rvertices-3.770),axis=1)<.004)&(abs(n[:,2])<.025)&
                        (center[:,2]>=FACE-1.741)&(center[:,2]<=FACE-1.544)&
                        ((phase_locked<70.35)|(phase_locked>107.65)))
    wall={}
    for facet in bore:
        dofs=basis.get_dofs(facets=facets[facet:facet+1]).all(["u^1"])
        accepted=[]
        for dof in dofs:
            xy=basis.doflocs[:2,dof]
            raw=(np.degrees(np.arctan2(xy[1],xy[0]))+args.turn+args.position)%120.
            if raw<70.35 or raw>107.65:accepted.append(dof)
        for dof in accepted:wall[dof]=wall.get(dof,0.)+twice_area[facet]/(2*len(dofs))
    if sum(wall.values())<1.5:raise ValueError(f"Insufficient physical inner hub area: {sum(wall.values())}")
    for dof,area in wall.items():
        xy=basis.doflocs[:2,dof]
        keys.append((dof,-xy/np.linalg.norm(xy),area,6))
    return keys


def calculate(args):
    material=json.loads((HERE/"assumptions.json").read_text())["rotor_material"]
    E,nu=material["E_MPa"],material["nu"];mu=E/(2*(1+nu));lam=E*nu/((1+nu)*(1-2*nu))
    with_dogs=args.dogs or args.shear_x!=0. or args.shear_y!=0.
    signature=(tuple((p,p.stat().st_size,p.stat().st_mtime_ns) for p in (args.step,args.cap,args.back)),args.mesh,
               args.position,args.radial_start,args.bearing_width,args.bearing_length,args.patch_angle,args.refine_root,args.refine_bearing,args.turn,E,nu,with_dogs)
    if MODEL_CACHE.get("signature")==signature:
        mesh,element,basis,K,contacts=MODEL_CACHE["model"]
    else:
        MODEL_CACHE.clear()
        mesh=rotor_mesh(args.step,args.mesh,args.position,args.radial_start,args.bearing_width,args.bearing_length,args.patch_angle,args.refine_root,args.refine_bearing)
        element=ElementVector(ElementTetP2());basis=Basis(mesh,element,intorder=2)
        K=linear_elasticity(lam,mu).assemble(basis).tocsc()
        contacts=stops(mesh,basis,args.cap,args.back,args.turn,args.position)
        MODEL_CACHE.update(signature=signature,model=(mesh,element,basis,K,contacts))
    print(f"{mesh.nelements} rotor tetrahedra, {len(contacts)} unilateral normal nodes",flush=True)
    if not {1,-1}<={s for _,s in contacts}:raise ValueError("Both broad stop directions are required")
    keys=list(contacts);nodes=np.array([k[0] for k in keys]);sign=np.array([k[1] for k in keys])
    groups=np.array([contacts[k][2] for k in keys]); nc=len(keys)
    offsets=np.where(sign>0,args.upper_gap_shift,args.rear_gap_shift)
    if args.differential:
        first=str(int(round(args.position/120))%3)
        offsets*=np.where(np.char.endswith(groups,first),1.,-1.)
    gaps=np.array([contacts[k][0] for k in keys])+offsets
    gaps=np.maximum(gaps,0.);areas=np.array([contacts[k][1] for k in keys])
    if np.any(areas<=0):raise ValueError("Nonpositive contact nodal area")
    faceids=mesh.facets_satisfying(lambda x: np.isclose(x[2],FACE-.335,atol=2e-5)&(x[0]>4.5),boundaries_only=True)
    fb=FacetBasis(mesh,element,facets=faceids,intorder=5)
    def mask(x):
        r=np.hypot(x[0],x[1]);a=np.arctan2(x[1],x[0])
        return (r>=args.radial_start)&(r<=args.radial_start+args.bearing_width)&(abs(a-math.radians(args.patch_angle))<args.bearing_length/(2*(args.radial_start+args.bearing_width/2)))
    area=(mask(fb.global_coordinates())*fb.dx).sum()
    if not .90<area/(args.bearing_length*args.bearing_width)<1.1:raise ValueError(f"Outer head footprint {area}")
    @LinearForm
    def pressure(v,w):return mask(w.x)/area*(args.load*v[2]+args.shear_x*v[0]+args.shear_y*v[1])
    rhs=pressure.assemble(fb)
    integration=fb.global_coordinates()
    loadpoint=(integration*fb.dx*mask(integration)).reshape(3,-1).sum(axis=1)/area
    # Remove only the in-plane rigid body freedoms; all axial motion is governed by contact.
    components=np.stack(basis.split_indices())
    p=basis.doflocs[:,components[0]].T
    a=int(np.argmin(np.linalg.norm(p-[0,4.5,52.],axis=1)))
    b=int(np.argmin(np.linalg.norm(p-[0,-4.5,52.],axis=1)))
    reference=np.array([components[0,a],components[1,a],components[0,b]])
    # Statically condense the elastic continuum onto its axial contact coordinates.
    # A small dense contact problem then resolves all inequalities without repeatedly
    # iterating on the much larger sparse set of internal 3-D degrees of freedom.
    dog_keys=[]
    if with_dogs:
        if "dog_keys" not in MODEL_CACHE:MODEL_CACHE["dog_keys"]=dog_sidewalls(mesh,basis,args)
        dog_keys=MODEL_CACHE["dog_keys"]
        reference=np.array([],dtype=int)
    xnode=np.array([item[0] for item in dog_keys],dtype=int)
    ynode=xnode+1
    normal=np.array([item[1] for item in dog_keys]).reshape(-1,2)
    master=np.unique(np.r_[nodes,xnode,ynode])
    inverse=np.searchsorted(master,nodes)
    nd=len(xnode)
    contact_map=coo_matrix((np.r_[sign,normal[:,0],normal[:,1]],
                 (np.r_[np.arange(nc),np.tile(np.arange(nc,nc+nd),2)],
                  np.r_[inverse,np.searchsorted(master,xnode),np.searchsorted(master,ynode)])),
                 shape=(nc+nd,len(master))).tocsr()
    contact_areas=np.r_[areas,[item[2] for item in dog_keys]]
    contact_gaps=np.r_[gaps,[args.hub_gap if item[3]==6 else args.dog_gap for item in dog_keys]]
    internal=np.setdiff1d(np.arange(basis.N),np.r_[master,reference])
    if "factor" not in MODEL_CACHE:
        MODEL_CACHE["factor"]=(K[internal][:,master].tocsc(),factor_spd(K[internal][:,internal]))
    Kfm,fctr=MODEL_CACHE["factor"]
    cache_dir=Path(tempfile.gettempdir())/"magdock-fem-cache";cache_dir.mkdir(exist_ok=True)
    stamp=hashlib.sha256(b"rotor-condensation-v2"+repr((E,nu)).encode()+mesh.p.tobytes()+mesh.t.tobytes()+master.tobytes()+reference.tobytes()).hexdigest()[:24]
    cache=cache_dir/f"rotor-{stamp}.npy"
    if "schur" in MODEL_CACHE:S=MODEL_CACHE["schur"]
    elif cache.exists():
        S=np.load(cache)
    else:
        S=K[master][:,master].toarray()
        for col in range(0,len(master),30):
            sl=slice(col,min(col+30,len(master)))
            S[:,sl]-=Kfm.T@fctr(Kfm[:,sl].toarray())
        S=(S+S.T)/2
        np.save(cache,S)
    MODEL_CACHE["schur"]=S
    fcond=rhs[master]-Kfm.T@fctr(rhs[internal])
    stiffness=contact_areas*args.foundation
    q=np.zeros(len(master));q[inverse]=.155
    def energy(z):
        gap=np.maximum(0.,contact_map@z-contact_gaps)
        return .5*z@(S@z)-z@fcond+.5*(stiffness*gap)@gap
    for iteration in range(150):
        penetration=contact_map@q-contact_gaps
        pressure=stiffness*np.maximum(penetration,0.)
        grad=S@q-fcond+contact_map.T@pressure
        if np.linalg.norm(grad,np.inf)<2e-5:break
        H=S.copy()
        update=(contact_map.T@contact_map.multiply((stiffness*(penetration>0))[:,None])).tocoo()
        H[update.row,update.col]+=update.data
        H.flat[::len(q)+1]+=1.e-6
        dq=cho_solve(cho_factor(H,lower=True,check_finite=False),-grad,check_finite=False)
        e0=energy(q);step=1.
        while step>1.e-10 and energy(q+step*dq)>e0+1e-4*step*(grad@dq)+3e-12:step*=.5
        q+=step*dq
    else:raise ValueError("Unilateral contact did not converge")
    u=np.zeros(basis.N);u[master]=q;u[internal]=fctr(rhs[internal]-Kfm@q)
    reaction=-sign*pressure[:nc];xyz=basis.doflocs[:,nodes].T
    forces=rhs.copy()
    forces[master]-=contact_map.T@pressure
    nodal=forces[components].T
    force_error=np.linalg.norm(nodal.sum(axis=0))
    moment_error=np.linalg.norm(np.cross(p-[0,0,FACE],nodal).sum(axis=0))
    if force_error>.02 or moment_error>.08:raise ValueError(f"Contact equilibrium {force_error}, {moment_error}")
    strain=basis.interpolate(u).grad.reshape(3,3,-1)
    stress=mu*(strain+strain.swapaxes(0,1))+lam*np.eye(3)[:,:,None]*np.trace(strain)
    dev=stress-np.eye(3)[:,:,None]*np.trace(stress)/3
    vm=np.sqrt(1.5)*np.linalg.norm(dev,axis=(0,1));pt=basis.global_coordinates().reshape(3,-1)[:,vm.argmax()]
    if with_dogs:
        coordinates=basis.global_coordinates().reshape(3,-1)
        root=(coordinates[0]>4.2)&(abs(coordinates[1])<1.7)&(coordinates[2]>52.03)
        base_stamp=hashlib.sha256(repr((stamp,args.load,args.foundation,args.upper_gap_shift,
                     args.rear_gap_shift,args.dog_gap,args.hub_gap,args.differential,args.patch_angle)).encode()
                     +contact_areas.tobytes()+contact_gaps.tobytes()).hexdigest()[:24]
        origin=cache_dir/f"rotor-dev-{base_stamp}.npy"
        if not (args.shear_x or args.shear_y):np.save(origin,dev)
        if not origin.exists():raise ValueError("First solve the same geometry at zero transverse load with --dogs")
        dv=np.sqrt(1.5)*np.linalg.norm(dev-np.load(origin),axis=(0,1))
    reference=np.zeros(len(p),dtype=bool)
    for deg in (98.-args.turn,218.-args.turn,338.-args.turn):
        theta=math.radians(deg-args.position);ctr=4.28*np.array([math.cos(theta),math.sin(theta)])
        reference|=(np.linalg.norm(p[:,:2]-ctr,axis=1)<.52)&(p[:,2]<52.20)
    radius=np.hypot(p[:,0],p[:,1])
    target=(abs(radius-4.425)<.035)&(p[:,2]>53.19)&(p[:,0]>0)&(abs(p[:,1])<1.5)
    radial=radial_range(p,u[components].T,target,reference)
    outer_edge=(abs(radius-5.775)<.035)&(p[:,2]>53.19)&(p[:,0]>0)&(abs(p[:,1])<1.5)
    outer_radial=radial_range(p,u[components].T,outer_edge,reference)
    eid=int(vm.argmax()//basis.dx.shape[1])
    vertices=mesh.p[:,mesh.t[:,eid]].T
    edges=[np.linalg.norm(vertices[j]-vertices[i]) for i in range(4) for j in range(i+1,4)]
    summary=dict(h_mm=args.mesh,root_refinement_mm=args.refine_root,bearing_refinement_mm=args.refine_bearing,
                 peak_tet_mm3=basis.dx[eid].sum(),peak_tet_min_edge_mm=min(edges),peak_tet_max_edge_mm=max(edges),
                 load_N=args.load,tets=mesh.nelements,foundation_N_mm3=args.foundation,
                 material=material["name"],E_MPa=E,nu=nu,yield_MPa=material["yield_MPa"],
                 pressure_start_radius_mm=args.radial_start,pressure_width_mm=args.bearing_width,
                 pressure_length_mm=args.bearing_length,pressure_center_angle_deg=args.patch_angle,
                 upper_gap_shift_mm=args.upper_gap_shift,rear_gap_shift_mm=args.rear_gap_shift,
                 orientation_deg=args.position,load_patch_mm2=area,peak_MPa=vm.max(),
                 p999_MPa=ref.weighted_quantile(vm,basis.dx.ravel(),.999),volume_over_yield_mm3=basis.dx.ravel()[vm>material["yield_MPa"]].sum(),
                 x_mesh_mm=pt[0],y_mesh_mm=pt[1],z_pitch_mm=pt[2],uz_min_mm=u[components[2]].min(),uz_max_mm=u[components[2]].max(),
                 stud_radial_min_mm=radial[0],stud_radial_max_mm=radial[1],
                 outer_stud_radial_min_mm=outer_radial[0],outer_stud_radial_max_mm=outer_radial[1],
                 force_residual_N=force_error,moment_residual_Nmm=moment_error)
    if with_dogs:
        xy=p[outer_edge,:2];in_plane=u[components[:2]].T[outer_edge]
        absolute_radial=(xy*in_plane).sum(axis=1)/np.linalg.norm(xy,axis=1)
        summary.update(shear_x_N=args.shear_x,shear_y_N=args.shear_y,dog_clearance_mm=args.dog_gap,
                       hub_clearance_mm=args.hub_gap,hub_area_mm2=sum(i[2] for i in dog_keys if i[3]==6),
                       hub_normal_force_sum_N=sum(pressure[nc+j] for j,i in enumerate(dog_keys) if i[3]==6),
                       combined_root_MPa=vm[root].max(),root_delta_vm_MPa=dv[root].max(),global_delta_vm_MPa=dv.max(),
                       outer_stud_radial_absolute_min_mm=absolute_radial.min(),
                       outer_stud_radial_absolute_max_mm=absolute_radial.max(),
                       max_dog_side_pressure_MPa=np.max(pressure[nc:]/contact_areas[nc:]),
                       max_resultant_dog_N=max(pressure[nc:][[item[3]==i for item in dog_keys]].sum() for i in range(6)))
    if args.differential:summary["differential_gap"]=True
    radius=np.linalg.norm(xyz[:,:2],axis=1)
    for label,indices in (("front",sign>0),("rear",sign<0)):
        summary[label+"_reaction_magnitude_N"]=np.abs(reaction[indices]).sum()
        summary[label+"_friction_torque_per_mu_Nmm"]=(np.abs(reaction[indices])*radius[indices]).sum()
    for group in sorted(set(groups)):
        i=groups==group;net=reaction[i].sum();summary[group+"_N"]=net
        if abs(net)>1e-5:
            center=(xyz[i]*reaction[i,None]).sum(axis=0)/net
            summary[group+"_center_radius_mm"]=np.linalg.norm(center[:2])
            summary[group+"_center_locked_angle_deg"]=(math.degrees(math.atan2(center[1],center[0]))+args.turn+args.position)%360
        else:
            summary[group+"_center_radius_mm"]="";summary[group+"_center_locked_angle_deg"]=""
    return summary


def main(argv=None):
    parser=argparse.ArgumentParser()
    for name in ("step","cap","back","output"):parser.add_argument("--"+name,type=Path,required=True)
    parser.add_argument("--mesh",type=float,default=.22);parser.add_argument("--position",type=float,default=0.)
    parser.add_argument("--refine-root",type=float,default=0.)
    parser.add_argument("--refine-bearing",type=float,default=0.)
    parser.add_argument("--turn",type=float,default=26.);parser.add_argument("--load",type=float,default=64.)
    parser.add_argument("--dogs",action="store_true");parser.add_argument("--dog-gap",type=float,default=.045)
    parser.add_argument("--hub-gap",type=float,default=.044)
    parser.add_argument("--shear-x",type=float,default=0.);parser.add_argument("--shear-y",type=float,default=0.)
    parser.add_argument("--differential",action="store_true")
    parser.add_argument("--foundation",type=float,default=40000.)
    parser.add_argument("--radial-start",type=float,default=5.625);parser.add_argument("--bearing-width",type=float,default=.08)
    parser.add_argument("--bearing-length",type=float,default=1.76)
    parser.add_argument("--patch-angle",type=float,default=0.)
    parser.add_argument("--upper-gap-shift",type=float,default=0.);parser.add_argument("--rear-gap-shift",type=float,default=0.)
    args=parser.parse_args(argv);data=calculate(args)
    args.output.parent.mkdir(exist_ok=True,parents=True)
    with args.output.open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=data);w.writeheader();w.writerow(data)
    args.output.with_suffix(".json").write_text(json.dumps({p.name:hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (args.step,args.cap,args.back,HERE/"assumptions.json")},indent=2)+"\n")
    print(f"theta {args.position:g}, load {args.load:g} N, peak {data['peak_MPa']:.1f} MPa, "
          f"front/rear {data['front_reaction_magnitude_N']:.4f}/{data['rear_reaction_magnitude_N']:.4f} N",flush=True)


if __name__=="__main__":main()
