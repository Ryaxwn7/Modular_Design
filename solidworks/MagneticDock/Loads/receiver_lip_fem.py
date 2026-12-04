"""One-sided lip tests on the full receiver, with an optional elastically welded backing."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import gmsh
import numpy as np
from skfem import Basis, ElementTetP2, ElementVector, FacetBasis, LinearForm, MeshTet
from skfem.models.elasticity import linear_elasticity
from back_body_fem import HERE, ref, factor_spd

STEP=HERE.parent/"Geometry/Parts/receiver_plate.step"
LIP_THICKNESS=.32
NEAR_RIM_BAND=False
BACK=None
WELD_FILES=[]
BEARING_LENGTH=1.50
START_DEG=25.
OUTER_ONLY=False
INNER_LAND=False
INNER_EXTENSION=0.
REFINE_PEER_LANDS=False
BEARING_WIDTH=.080
SHEAR_BOUND=0.
RIM_MESH=0.
RIM_IN=6.27
RIM_OUT=6.49
OUTER_EDGE=5.625
LIP_MESH=0.


def node_indices(tags,order,connectivity):
    ordered=tags[order]
    index=np.searchsorted(ordered,connectivity)
    if not len(ordered) or np.any(index==len(ordered)) or np.any(ordered[index]!=connectivity):
        missing=np.setdiff1d(connectivity,ordered)
        raise ValueError(f"Gmsh connectivity refers to undefined nodes {missing[:12]}")
    return order[index]


def radial_range(points,disp,target,reference):
    """Remove the in-plane translation/rotation fitted to the physical locating features."""
    p=points[reference,:2];d=disp[reference,:2]
    A=np.zeros((len(p),2,3));A[:,0,0]=1.;A[:,1,1]=1.;A[:,0,2]=-p[:,1];A[:,1,2]=p[:,0]
    tx,ty,rz=np.linalg.lstsq(A.reshape(-1,3),d.ravel(),rcond=None)[0]
    v=points[target,:2];actual=disp[target,:2]-[tx,ty]-rz*np.column_stack([-v[:,1],v[:,0]])
    if len(v)<2:raise ValueError("No radial clearance sampling points")
    dr=(actual*v).sum(axis=1)/np.linalg.norm(v,axis=1)
    return float(dr.min()),float(dr.max())


def grid(h,rotation,*,split_flat=True,joint_lands=False,local_mesh=None,surface_algorithm=None):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0)
        gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ
        parts=occ.importShapes(str(STEP))
        if BACK:
            rear=occ.importShapes(str(BACK))
            attachments=[tag for path in WELD_FILES for tag in occ.importShapes(str(path))]
            parts+=rear+attachments
        if rotation:
            occ.rotate(parts,0,0,0,0,0,1,math.radians(-rotation))
        # Conform the mesh to the 0.08 mm press stripes. Quadrature point selection
        # alone can change the effective footprint when a stripe is narrower than h.
        patches=[]
        z=53.56-LIP_THICKNESS
        outer=(OUTER_EDGE,OUTER_EDGE+BEARING_WIDTH,OUTER_EDGE)
        footprint=[outer] if OUTER_ONLY else [(4.375-BEARING_WIDTH,4.375,4.375),outer]
        for ri,ro,edge in (footprint if split_flat else []):
            center=occ.addPoint(0.,0.,z)
            a,b=math.radians(START_DEG), math.radians(START_DEG)+BEARING_LENGTH/edge
            p=[occ.addPoint(r*math.cos(t),r*math.sin(t),z) for r,t in ((ri,a),(ro,a),(ro,b),(ri,b))]
            contour=occ.addCurveLoop([occ.addLine(p[0],p[1]),occ.addCircleArc(p[1],center,p[2]),
                                      occ.addLine(p[2],p[3]),occ.addCircleArc(p[3],center,p[0])])
            patches.append((2,occ.addPlaneSurface([contour])))
        if NEAR_RIM_BAND:
            ring=occ.addDisk(0.,0.,52.85,RIM_OUT,RIM_OUT)
            bore=occ.addDisk(0.,0.,52.85,RIM_IN,RIM_IN)
            band,_=occ.cut([(2,ring)],[(2,bore)])
            patches.extend(band)
        _,assoc=occ.fragment(parts,patches)
        occ.synchronize()
        ring_mesh=RIM_MESH or (.10 if BACK and "journalpeg" in BACK.name else 0.)
        if local_mesh is not None:
            cx,cy,cz,radius,target=local_mesh
            if not 0<target<radius:raise ValueError("Local element size must be positive and smaller than its core radius")
        gmsh.option.setNumber("Mesh.MeshSizeMin",min(v for v in (h,ring_mesh,LIP_MESH,local_mesh[-1] if local_mesh else None) if v))
        if surface_algorithm is not None:gmsh.option.setNumber("Mesh.Algorithm",surface_algorithm)
        gmsh.option.setNumber("Mesh.MeshSizeMax",.56)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary",0)
        box=gmsh.model.mesh.field.add("Box")
        for k,v in dict(XMin=2.9,XMax=5.3,YMin=1.65,YMax=4.25,ZMin=52.82,ZMax=53.57,
                        VIn=h,VOut=.56,Thickness=.35).items():gmsh.model.mesh.field.setNumber(box,k,v)
        gmsh.model.mesh.field.setAsBackgroundMesh(box)
        if ring_mesh or LIP_MESH or local_mesh:
            # The worst peg window at R6.264 lies only 0.006 mm inside the
            # circumferential weld at R6.270. Resolve both curved surfaces so
            # their linearized chords cannot cross near the fusion floor.
            def fine_ring(dim,tag,x,y,z,lc):
                r=math.hypot(x,y)
                if joint_lands and 13.<math.degrees(math.atan2(y,x))%120.<51. and 3.81<r<6.:
                    if 52.99<z<53.58:
                        bearing=(r<4.49 or r>5.45) and (53.10<z<53.21 or z>53.50)
                        lc=min(lc,LIP_MESH if bearing else h)
                if ring_mesh and min(6.21,RIM_IN-.06)<r<RIM_IN+.07 and 52.62<z<52.97:lc=min(lc,ring_mesh)
                lip_z=53.56-LIP_THICKNESS
                if INNER_LAND and LIP_MESH and 4.06-INNER_EXTENSION<r<4.40 and lip_z-.16<z<lip_z+.16:
                    # The identical seats at the two unloaded sites also need
                    # enough facets to keep the thin ground transitions disjoint.
                    angle=math.degrees(math.atan2(y,x))%360.
                    if REFINE_PEER_LANDS and 13.<angle%120.<47.:
                        lc=min(lc,LIP_MESH if angle<47. else max(.066,LIP_MESH))
                    elif 14.<angle<46.:
                        lc=min(lc,LIP_MESH)
                if LIP_MESH and OUTER_EDGE-.028<r<6.0 and lip_z-.051<z<lip_z+.154:
                    angle=math.degrees(math.atan2(y,x))
                    if START_DEG-2.2<angle<START_DEG+math.degrees(BEARING_LENGTH/OUTER_EDGE)+2.2:lc=min(lc,LIP_MESH)
                if local_mesh:
                    distance=math.sqrt((x-cx)**2+(y-cy)**2+(z-cz)**2)
                    lc=min(lc,target+.45*max(0.,distance-radius))
                return lc
            gmsh.model.mesh.setSizeCallback(fine_ring)
        if "MAGDOCK_GMSH_ALGORITHM" in os.environ:
            gmsh.option.setNumber("Mesh.Algorithm3D",int(os.environ["MAGDOCK_GMSH_ALGORITHM"]))
        gmsh.logger.start()
        try:gmsh.model.mesh.generate(3)
        except Exception:
            print("\n".join(gmsh.logger.get()[-15:]),flush=True)
            raise
        finally:gmsh.logger.stop()
        tags,coords,_=gmsh.model.mesh.getNodes()
        order=np.argsort(tags)
        groups=[];seen=set()
        for item in assoc[:len(parts)]:
            vol=[i for dim,i in item if dim==3]
            if not vol or seen.intersection(vol):raise ValueError(f"CAD subdomain is ambiguous {vol}")
            seen.update(vol)
            local=[]
            for i in vol:
                _,el=gmsh.model.mesh.getElementsByType(4,i)
                local.append(node_indices(tags,order,el).reshape(-1,4))
            groups.append(np.concatenate(local))
        coords=coords.reshape(-1,3)
        if BACK:
            lid=groups[0]
            back=np.concatenate(groups[1:])
            shared=np.intersect1d(lid,back)
            joined=np.isin(shared,np.unique(np.concatenate(groups[2:])))
            split=shared[~joined]
            if joined.sum()<20 or len(split)<30:raise ValueError("Incomplete weld interfaces")
            remap=np.arange(len(coords));remap[split]=len(coords)+np.arange(len(split))
            coords=np.vstack([coords,coords[split]])
            groups=[remap[lid],back]
        conn=np.concatenate(groups)
        used,number=np.unique(conn,return_inverse=True)
        return MeshTet(coords[used].T,number.reshape(-1,4).T),len(groups[0])
    finally:
        gmsh.finalize()


def calc(h,load,rotation):
    mesh,lid_cells=grid(h,rotation); e=ElementVector(ElementTetP2()); basis=Basis(mesh,e,intorder=2)
    E,nu=114000.,.34
    mu=E/(2*(1+nu));lam=E*nu/((1+nu)*(1-2*nu))
    xyz=basis.global_coordinates().reshape(3,-1)
    lower,upper=(RIM_IN,RIM_OUT) if NEAR_RIM_BAND else (6.39,6.81)
    fixed=mesh.facets_satisfying(lambda x: np.isclose(x[2],52.85,atol=1e-6)&(np.hypot(x[0],x[1])>lower)&(np.hypot(x[0],x[1])<upper),
                                 boundaries_only=True)
    for a in range(30,390,60) if not BACK else ():
        radius,plug=(3.33,.39) if NEAR_RIM_BAND else (3.30,.35)
        cx,cy=radius*np.cos(np.radians(a)),radius*np.sin(np.radians(a))
        loc=mesh.facets_satisfying(lambda x: (abs(np.hypot(x[0]-cx,x[1]-cy)-plug)<.026)&
                                   (x[2]>52.86)&(x[2]<53.55),boundaries_only=True)
        if len(loc)<6:raise ValueError(f"Missing welded bore at {a} deg")
        fixed=np.union1d(fixed,loc)
    if BACK:
        c,s=math.cos(math.radians(-rotation)),math.sin(math.radians(-rotation))
        def grip(v):
            # Undo the mesh rotation to recover the square-tube axis in the Pitch frame.
            x=c*v[0]+s*v[1]+2.;y=-s*v[0]+c*v[1]+3.25
            half=np.maximum(abs(x),abs(y))
            return ((v[2]>44.501)&(v[2]<51.15)&np.isclose(half,1.10)) | (
                    (v[2]>44.001)&(v[2]<51.35)&np.isclose(half,2.10))
        fixed=mesh.facets_satisfying(grip,boundaries_only=True)
    fixed=basis.get_dofs(facets=fixed).all();free=np.setdiff1d(np.arange(basis.N),fixed)
    cache_dir=Path(tempfile.gettempdir())/"magdock-fem-cache";cache_dir.mkdir(exist_ok=True)
    key=hashlib.sha256(b"lip-v2"+mesh.p.tobytes()+mesh.t.tobytes()+fixed.tobytes()+
          repr((LIP_THICKNESS,BEARING_LENGTH,BEARING_WIDTH,START_DEG,OUTER_ONLY)).encode()).hexdigest()[:24]
    cache=cache_dir/f"lip-{key}.npz"
    xy_cache=cache.with_suffix(".xy.npz")
    need_factor=not cache.exists() or (SHEAR_BOUND>0 and not xy_cache.exists())
    if cache.exists():
        with np.load(cache) as data: unit_u=data["unit_u"]
    else:
        unit_u=None
    if need_factor:
        K=linear_elasticity(lam,mu).assemble(basis).tocsc()
        solver=factor_spd(K[free][:,free])
    faces=mesh.facets_satisfying(lambda x: np.isclose(x[2],53.56-LIP_THICKNESS,atol=1e-6)&(x[0]>0)&(x[1]>0),
                                 boundaries_only=True)
    fb=FacetBasis(mesh,e,facets=faces,intorder=5)
    def mask(x,side):
        r=np.hypot(x[0],x[1]);a=np.arctan2(x[1],x[0])
        edge=4.375 if side=="inner" else OUTER_EDGE
        return ((a>math.radians(START_DEG))&(a<math.radians(START_DEG)+BEARING_LENGTH/edge)&
                (r>edge-(BEARING_WIDTH if side=="inner" else 0.))&(r<edge+(BEARING_WIDTH if side=="outer" else 0.)))
    out=[];pressures=[];displacements=[];deviators=[]
    for side in ["outer"] if OUTER_ONLY else ["inner","outer"]:
        area=(mask(fb.global_coordinates(),side)*fb.dx).sum()
        if not .95<area/(BEARING_LENGTH*BEARING_WIDTH)<1.05: raise ValueError(f"Lip patch area {area} mm2")
        @LinearForm
        def pressure(v,w):
            return load/area*mask(w.x,side)*v[2]
        rhs=pressure.assemble(fb)
        if unit_u is None:
            u=np.zeros(basis.N);u[free]=solver(rhs[free])
            reaction=(K@u-rhs)[basis.split_indices()[2]].sum()
            if abs(reaction+load)>.0001:raise ValueError("Receiver force residual")
        else:
            u=unit_u[len(out)]*load
        strain=basis.interpolate(u).grad.reshape(3,3,-1)
        stress=mu*(strain+strain.swapaxes(0,1))+lam*np.eye(3)[:,:,None]*np.trace(strain)
        dev=stress-np.eye(3)[:,:,None]*np.trace(stress)/3
        vm=np.sqrt(1.5)*np.linalg.norm(dev,axis=(0,1))
        pressures.append(rhs/load);displacements.append(u/load);deviators.append(dev/load)
        active=lid_cells*basis.dx.shape[1]
        backing=float(vm[active:].max()) if BACK else ""
        vm=vm[:active];vol=basis.dx.ravel()[:active];hot=xyz[:,:active][:,np.argmax(vm)].copy()
        angle=math.radians(rotation);c,s=math.cos(angle),math.sin(angle)
        hot[:2]=np.array([[c,-s],[s,c]])@hot[:2]
        components=np.stack(basis.split_indices());p=basis.doflocs[:,components[0]].T
        ref_points=np.zeros(len(p),dtype=bool);rp=np.hypot(p[:,0],p[:,1])
        for deg in (82.,98.,202.,218.,322.,338.):
            ctr=4.28*np.array([np.cos(math.radians(deg)),np.sin(math.radians(deg))])
            ref_points|=(np.linalg.norm(p[:,:2]-ctr,axis=1)<.48)&(p[:,2]>53.05)
        inner_edge=4.225 if OUTER_ONLY else 4.375
        phi=np.degrees(np.arctan2(p[:,1],p[:,0]))
        engaged=(p[:,2]>53.18)&(p[:,2]<53.40)&(phi>START_DEG-2)&(phi<START_DEG+math.degrees(BEARING_LENGTH/4.2)+2.)
        dr=radial_range(p,u[components].T,engaged&(abs(rp-inner_edge)<.030),ref_points)
        outer_dr=radial_range(p,u[components].T,engaged&(abs(rp-OUTER_EDGE)<.030),ref_points)
        out.append(dict(h_mm=h,tets=mesh.nelements,body="elastic_back_and_lid" if BACK else "complete_lid",clock_offset_deg=rotation,
                        support=f"R{RIM_IN:g}_{RIM_OUT:g}_band_and_R3.33_plugs" if NEAR_RIM_BAND else "outer_weld_and_R3.30_plugs",
                        lip=side,contact_area_mm2=area,load_N=load,
                        inner_lip_radial_min_mm=dr[0],inner_lip_radial_max_mm=dr[1],
                        outer_lip_radial_min_mm=outer_dr[0],outer_lip_radial_max_mm=outer_dr[1],
                        peak_MPa=vm.max(),back_and_weld_peak_MPa=backing,p999_MPa=ref.weighted_quantile(vm,vol,.999),
                        volume_over_828_mm3=vol[vm>828].sum(),x_mm=hot[0],y_mm=hot[1],pitch_z_mm=hot[2]))
        if SHEAR_BOUND:
            if side!="outer" or not OUTER_ONLY:raise ValueError("Combined shear requires the single outer shoulder")
            unit_xy=[]
            if xy_cache.exists():
                with np.load(xy_cache) as f:unit_xy=list(f["unit_xy"])
            else:
                for axis in (0,1):
                    @LinearForm
                    def shear_traction(v,w):return mask(w.x,side)*v[axis]/area
                    lateral=shear_traction.assemble(fb);dis=np.zeros(basis.N);dis[free]=solver(lateral[free])
                    reactions=(K@dis-lateral)[components].T
                    external=lateral[components].T
                    net=external+reactions
                    if np.linalg.norm(net.sum(axis=0))>1e-5 or np.linalg.norm(np.cross(p-[0,0,53.56],net).sum(axis=0))>1e-5:
                        raise ValueError("Transverse force/moment equilibrium")
                    unit_xy.append(dis)
                np.savez(xy_cache,unit_xy=np.array(unit_xy))
            shear_fields=[];radial=[]
            for dis in unit_xy:
                strain_xy=basis.interpolate(dis).grad.reshape(3,3,-1)
                sig=mu*(strain_xy+strain_xy.swapaxes(0,1))
                shear_fields.append(np.sqrt(1.5)*(sig-np.eye(3)[:,:,None]*np.trace(sig)/3))
                drxy=radial_range(p,dis[components].T,engaged&(abs(rp-OUTER_EDGE)<.030),ref_points)
                radial.append(max(map(abs,drxy)))
            # Maximum singular value of each local 9 x 2 deviator operator.
            a,b=shear_fields
            aa=(a*a).sum(axis=(0,1));bb=(b*b).sum(axis=(0,1));ab=(a*b).sum(axis=(0,1))
            excess=SHEAR_BOUND*np.sqrt((aa+bb+np.hypot(aa-bb,2*ab))/2)
            # A linear receiver has a convex squared equivalent stress. Its disc
            # maximum occurs on the circle. Bound the interval to the nearest
            # sampled circle point by its chord length and the local operator norm.
            d0=np.sqrt(1.5)*dev
            base2=(d0*d0).sum(axis=(0,1))
            ax=(d0*a).sum(axis=(0,1));ay=(d0*b).sum(axis=(0,1))
            combined2=base2.copy()
            for theta in np.arange(0,2*np.pi,2*np.pi/120):
                x,y=SHEAR_BOUND*np.array([np.cos(theta),np.sin(theta)])
                trial=base2+2*(ax*x+ay*y)+aa*x*x+2*ab*x*y+bb*y*y
                np.maximum(combined2,trial,out=combined2)
            combined=np.minimum(np.sqrt(base2)+excess,np.sqrt(combined2)+2*np.sin(np.pi/240)*excess)
            out[-1].update(lateral_bound_N=SHEAR_BOUND,combined_cap_upper_MPa=combined[:active].max(),
                           combined_back_weld_upper_MPa=combined[active:].max(),
                           combined_outer_radial_lower_mm=outer_dr[0]-SHEAR_BOUND*np.linalg.norm(radial),
                           combined_outer_radial_upper_mm=outer_dr[1]+SHEAR_BOUND*np.linalg.norm(radial))
    C=np.array(pressures)@np.array(displacements).T
    if unit_u is None:np.savez(cache,unit_u=np.array(displacements))
    if OUTER_ONLY:return out,[]
    np.testing.assert_allclose(C,C.T,rtol=1e-7,atol=1e-12)
    k=C[0,0]+C[1,1]-2*C[0,1]; rows=[]
    threshold=828.
    def balance(F,gap):
        if F<=0:return np.zeros(2)
        inner=np.clip((gap+(C[1,1]-C[0,1])*F)/k,0.,F)
        return np.array([inner,F-inner])
    def verify(gap):
        # Unilateral springs: sign of the initial gap chooses the first contacting lip.
        # Check both endpoints of each of the two linear segments in 0..design load.
        single=C[0,0]-C[0,1] if gap>=0 else C[1,1]-C[0,1]
        knee=min(load,abs(gap)/single) if single>0 else load
        peak=0.;force=np.zeros(2)
        for F in (knee,load):
            fi,fo=balance(F,gap)
            vm=np.sqrt(1.5)*np.linalg.norm(fi*deviators[0][:,:,:active]+fo*deviators[1][:,:,:active],axis=(0,1))
            if vm.max()>peak:peak=vm.max();force=np.array([fi,fo])
        return peak,force
    for gap in (0.,-.005,.005,-.010,.010,-.020,.020,-.021,.021,-.030,.030,-.050,.050):
        peak,force=verify(gap)
        rows.append(dict(h_mm=h,clock_offset_deg=rotation,gap_inner_minus_outer_mm=gap,
                         approach_Cii_mm_N=C[0,0],approach_Cio_mm_N=C[0,1],approach_Coo_mm_N=C[1,1],
                         design_N=load,governing_inner_N=force[0],governing_outer_N=force[1],peak_MPa=peak))
    return out,rows


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--step",type=Path,default=STEP)
    parser.add_argument("--lip-thickness",type=float,default=LIP_THICKNESS)
    parser.add_argument("--output-dir",type=Path,default=HERE)
    parser.add_argument("--quick",action="store_true")
    parser.add_argument("--near-rim-band",action="store_true")
    parser.add_argument("--outer-only",action="store_true")
    parser.add_argument("--shear-bound",type=float,default=0.)
    parser.add_argument("--rim-mesh",type=float,default=0.)
    parser.add_argument("--lip-mesh",type=float,default=0.)
    parser.add_argument("--rim-in",type=float,default=RIM_IN);parser.add_argument("--rim-out",type=float,default=RIM_OUT)
    parser.add_argument("--outer-edge",type=float,default=OUTER_EDGE)
    parser.add_argument("--back",type=Path)
    parser.add_argument("--weld-prefix",default="")
    parser.add_argument("--mesh",type=float)
    parser.add_argument("--position",type=float,default=0.)
    parser.add_argument("--bearing-length",type=float,default=BEARING_LENGTH)
    parser.add_argument("--bearing-width",type=float,default=BEARING_WIDTH)
    parser.add_argument("--start-deg",type=float,default=START_DEG)
    parser.add_argument("--proof-load",type=float,help="Use a fixed separating force at least as large as the current design demand (N)")
    args=parser.parse_args()
    STEP=args.step;LIP_THICKNESS=args.lip_thickness;NEAR_RIM_BAND=args.near_rim_band
    BACK=args.back;OUTER_ONLY=args.outer_only;SHEAR_BOUND=args.shear_bound;RIM_MESH=args.rim_mesh
    RIM_IN=args.rim_in;RIM_OUT=args.rim_out;OUTER_EDGE=args.outer_edge
    LIP_MESH=args.lip_mesh
    BEARING_LENGTH=args.bearing_length;BEARING_WIDTH=args.bearing_width;START_DEG=args.start_deg
    if BACK:
        WELD_FILES=[BACK.parent/f"{args.weld_prefix}rim_laser_weld.step"]
        WELD_FILES.extend(BACK.parent/f"{args.weld_prefix}hub_plug_weld_{i}.step" for i in range(1,7))
    args.output_dir.mkdir(exist_ok=True,parents=True)
    paths=[STEP]+([] if args.proof_load else [HERE/"port_strength.csv"])+([BACK]+WELD_FILES if BACK else [])
    hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths}
    with (HERE/"port_strength.csv").open() as f:
        load=max(float(r["upper"]) for r in csv.DictReader(f) if r["case"]=="two_module" and r["metric"]=="one_stud_tension_N")
    if args.proof_load is not None:
        if args.proof_load<load:raise ValueError("Fixed proof load is below the current two-module demand")
        load=args.proof_load
    rows=[];shared=[]
    levels=[(.105,0)] if args.quick else [(.19,0),(.14,0),(.105,0),(.105,120),(.105,240)]
    if args.mesh is not None:levels=[(args.mesh,args.position)]
    for h,rotation in levels:
        local,bilateral=calc(h,load,rotation);rows.extend(local);shared.extend(bilateral)
        print(h,rotation,[r["peak_MPa"] for r in local],flush=True)
    if any(hashes[p.name]!=hashlib.sha256(p.read_bytes()).hexdigest() for p in paths):
        raise ValueError("Input changed during calculation")
    with (args.output_dir/"receiver_lip_mesh.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    if shared:
        with (args.output_dir/"receiver_lip_sharing.csv").open("w",newline="") as f:
            w=csv.DictWriter(f,fieldnames=shared[0]);w.writeheader();w.writerows(shared)
    (args.output_dir/"receiver_lip_inputs.json").write_text(json.dumps(hashes,indent=2)+"\n")
