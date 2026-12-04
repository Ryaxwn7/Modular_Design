"""3-D scalar-potential FEM sensitivity to soft steel around the docking faces.

Uses two half air boxes with a conforming midplane, prescribed magnetization and
linear effective permeability. Integrates Maxwell stress from both sides of
the midplane, then compares the all-air result to the analytic 12-disc model.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np
import gmsh
import pyamg
from scipy.sparse.linalg import cg
from scipy.spatial.transform import Rotation
from skfem import Basis, ElementTetP1, InteriorFacetBasis, LinearForm, MeshTet, asm
from skfem.models.poisson import laplace
from magnets import MU0, wrench

HERE=Path(__file__).resolve().parent


def candidate_parts(manifest):
    inventory=json.loads(manifest.read_bytes())
    with (manifest.parent/"candidate_geometry.csv").open() as f:
        parts=list(csv.DictReader(f))
    drive=inventory["motor_carrier"]["path"]
    with (HERE.parent/drive).parents[1].joinpath("drive.csv").open() as f:
        parts.extend(csv.DictReader(f))
    selected=[]
    for row in parts:
        name=row["part"]
        mat=row.get("material_basis") or row.get("material")
        if mat not in ("steel","spring_steel","mp35n") or row["group"] in ("spring_out","detent_flex"):
            continue
        src=HERE.parent/inventory[name]["path"] if name in inventory else HERE.parent/"Geometry/Parts"/(name+".step")
        if name in inventory and hashlib.sha256(src.read_bytes()).hexdigest()!=inventory[name]["sha256"]:
            raise ValueError("Candidate geometry changed: "+name)
        selected.append((src,3 if mat=="mp35n" else 2))
    if not any(material==3 for _,material in selected):raise ValueError("Missing stowed MP35N rotor")
    return selected


def field_mesh(gap,radius,height,recess,h,bound,tray=False,offset=0.,tilt=0.,twist=0.,azimuth=0.,candidate=None,embedded=False):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0);gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ
        mid=gap/2
        levels=[-bound,0.,bound]
        if embedded and gap<1.:
            # Keep the Maxwell integration facets and both adjacent elements
            # wholly inside the air gap even when bulk metal cells are coarser.
            half_slab=min(.060,gap*.15)
            levels=[-bound,-half_slab,0.,half_slab,bound]
        boxes=[(3,occ.addBox(-bound,-bound,mid+lo,2*bound,2*bound,hi-lo)) for lo,hi in zip(levels,levels[1:])]
        solids=[];materials=[];fine_bodies=[]
        heading=Rotation.from_euler("z",azimuth,degrees=True).as_matrix()
        moving=(heading @ Rotation.from_euler("y",tilt,degrees=True).as_matrix() @ heading.T
                @ Rotation.from_euler("z",60+twist,degrees=True).as_matrix() @ np.diag([1.,-1.,-1.]))
        center=heading@np.array([offset,0.,gap])
        for side in (0,1):
            transform=moving if side else np.eye(3)
            def cyl(x,y,lo,hi,r):
                start=transform@np.array([x,y,lo])+(center if side else 0.)
                delta=transform[:,2]*(hi-lo)
                return (3,occ.addCylinder(*start,*delta,r))
            def soft_ring(lo,hi,inner,outer,material=2):
                outer=cyl(0,0,lo,hi,outer);inside=cyl(0,0,lo-.01,hi+.01,inner)
                ring,_=occ.cut([outer],[inside]);solids.extend(ring);materials.extend([material]*len(ring))
            if tray and not candidate:
                # Fill the stowed rotor and lug annulus, including the voids.
                # Magnets and steel below take precedence in shared cells.
                soft_ring(-1.80,-.008,3.40,6.22,3)
            for i in range(6):
                x,y=2.55*np.array([np.cos(i*np.pi/3),np.sin(i*np.pi/3)])
                solids.append(cyl(x,y,-recess-height,-recess,radius));materials.append((4 if side else 1)*(-1)**i)
            if candidate:
                if embedded:continue
                for src,material in candidate:
                    if src.stem=="return_spring_rest" or src.stem.startswith("cam_rivet_"):
                        # Resolve the 0.10 mm helical wire and the 0.005 mm
                        # radial clearance between the cam bores and rivets.
                        fine_bodies.append(len(solids))
                    body=occ.importShapes(str(src),highestDimOnly=True)
                    if len(body)!=1 or body[0][0]!=3:raise ValueError(str(src))
                    occ.translate(body,0,0,-53.56)
                    if side:
                        occ.rotate(body,0,0,0,1,0,0,np.pi)
                        occ.rotate(body,0,0,0,0,0,1,np.radians(60+twist))
                        occ.rotate(body,0,0,0,*heading[:,1],np.radians(tilt))
                        occ.translate(body,*center)
                    solids.extend(body);materials.append(material)
                continue
            # Full revolving rings enclose the slotted outer track and the geared
            # sector. The plunger, compound and pinion preserve their actual azimuths.
            soft_ring(-1.77,-.72,5.63,6.32)
            if offset or tilt or twist:
                # Include the candidate front radial bearing and the rear steel
                # shaft. Use the full outer surface to bound the slot reliefs.
                soft_ring(-1.77,-1.00,6.32,6.375)
            soft_ring(-4.35,-3.80,5.29,6.30)
            for x,y,lo,hi,rad in [(.45,.7794,-3.37,-.04,.315),
                                  (4.4017,.9356,-4.91,-4.37,2.28),(4.4017,.9356,-4.35,-3.80,1.05),
                                  (6.4381,2.9721,-4.91,-4.37,.84),(6.4381,2.9721,-9.,-3.84,.40)]:
                solids.append(cyl(x,y,lo,hi,rad));materials.append(2)
            if offset or tilt or twist:
                solids.append(cyl(0.,0.,-4.70,-3.35,.29));materials.append(2)
        _,mapping=occ.fragment(boxes,solids)
        occ.synchronize()
        if candidate:
            seen={}
            for group,material in zip(mapping[len(boxes):],materials,strict=True):
                volumes=[t for dim,t in group if dim==3]
                if not volumes:raise ValueError("Lost magnetic solid during CAD fragmentation")
                for tag in volumes:
                    if tag in seen and seen[tag]!=material:raise ValueError("Overlapping magnetic material")
                    seen[tag]=material
        tags={t:m for row,m in zip(mapping[len(boxes):],materials) for dim,t in row if dim==3}
        gmsh.option.setNumber("Mesh.MeshSizeMax",2.4)
        gmsh.option.setNumber("Mesh.MeshSizeMin",h*.55)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary",0)
        field=gmsh.model.mesh.field.add("Box")
        width,depth=(7.8,6.8) if embedded else (4.1,1.7)
        for k,v in dict(XMin=-width,XMax=width,YMin=-width,YMax=width,ZMin=-depth,ZMax=gap+depth,VIn=h,VOut=2.4,Thickness=3.).items():
            gmsh.model.mesh.field.setNumber(field,k,v)
        if fine_bodies:
            fields=[field]
            for i in fine_bodies:
                for dim,tag in mapping[len(boxes)+i]:
                    if dim!=3:continue
                    bounds=gmsh.model.getBoundingBox(dim,tag)
                    local=gmsh.model.mesh.field.add("Box")
                    for key,value in zip(("XMin","YMin","ZMin","XMax","YMax","ZMax"),bounds):
                        gmsh.model.mesh.field.setNumber(local,key,value+(-.02 if key.endswith("Min") else .02))
                    for key,value in (("VIn",.040),("VOut",2.4),("Thickness",.20)):
                        gmsh.model.mesh.field.setNumber(local,key,value)
                    fields.append(local)
            field=gmsh.model.mesh.field.add("Min")
            gmsh.model.mesh.field.setNumbers(field,"FieldsList",fields)
            gmsh.option.setNumber("Mesh.MeshSizeMin",.018)
        gmsh.model.mesh.field.setAsBackgroundMesh(field)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature",14)
        if candidate:
            gmsh.option.setNumber("Mesh.Algorithm",6)
            gmsh.option.setNumber("Mesh.Algorithm3D",10)
            gmsh.option.setNumber("Mesh.RandomFactor",1e-8)
            gmsh.logger.start()
        try:gmsh.model.mesh.generate(3)
        except Exception:
            if candidate:print("\n".join(gmsh.logger.get()[-18:]),flush=True)
            raise
        ids,xyz,_=gmsh.model.mesh.getNodes();order=np.argsort(ids)
        cells=[];groups=[]
        for dim,tag in gmsh.model.getEntities(3):
            _,nodes=gmsh.model.mesh.getElementsByType(4,tag)
            el=order[np.searchsorted(ids[order],nodes)].reshape(-1,4)
            cells.append(el);groups.extend([tags.get(tag,0)]*len(el))
        return MeshTet(xyz.reshape(-1,3).T,np.vstack(cells).T),np.array(groups),moving[:,2],center
    finally:gmsh.finalize()


@LinearForm
def z_polarization(v,w):
    return v.grad[2]


def study(label,gap,h,bound,tray=False,offset=0.,tilt=0.,twist=0.,azimuth=0.,candidate=None,embedded=False,mixing="arithmetic",volume_report=None):
    d,height,br,recess={"weak":(1.9,.9,1.37,.35),"strong":(2.1,1.1,1.42,.25)}[label]
    mesh,groups,moving_axis,center=field_mesh(gap,d/2,height,recess,h,bound,tray,offset,tilt,twist,azimuth,candidate,embedded)
    el=ElementTetP1();basis=Basis(mesh,el)
    rhs=br*(asm(z_polarization,basis.with_elements(np.flatnonzero(groups==1)))-asm(z_polarization,basis.with_elements(np.flatnonzero(groups==-1))))
    @LinearForm
    def moving_polarization(v,w):
        return sum(moving_axis[i]*v.grad[i] for i in range(3))
    rhs+=br*(asm(moving_polarization,basis.with_elements(np.flatnonzero(groups==4)))-
             asm(moving_polarization,basis.with_elements(np.flatnonzero(groups==-4))))
    K=asm(laplace,basis)
    if embedded:
        from embedded_field import integrate,permeability_increment
        heading=Rotation.from_euler("z",azimuth,degrees=True).as_matrix()
        moving=heading@Rotation.from_euler("y",tilt,degrees=True).as_matrix()@heading.T@Rotation.from_euler("z",60+twist,degrees=True).as_matrix()@np.diag([1.,-1.,-1.])
        fractions,volumes=integrate(mesh,basis,groups,candidate,moving,center)
        volume_report.update(volumes)
    else:
        S=asm(laplace,basis.with_elements(np.flatnonzero(groups==2)))
        T=asm(laplace,basis.with_elements(np.flatnonzero(groups==3))) if tray else None
    free=basis.complement_dofs(basis.get_dofs())
    facets=mesh.facets_satisfying(lambda x:abs(x[2]-gap/2)<1e-8)
    if np.any(mesh.f2t[1,facets]==-1):raise ValueError("not an internal field plane")
    if candidate and np.any(groups[mesh.f2t[:,facets]]!=0):
        raise ValueError("Stress integration plane touches head material")
    if embedded and np.any(fractions[:,mesh.f2t[:,facets]]>0):
        raise ValueError("Embedded metal reaches stress integration cells")
    faces=[InteriorFacetBasis(mesh,el,facets=facets,side=i) for i in range(2)]
    target=wrench(*center[:2],gap,tilt,twist,azimuth,diameter=d,height=height,remanence=br,recess=recess,order=9)
    ref=-target[2]
    out=[]
    combinations=[(1.,1.),(300.,1.),(300.,1.05),(300.,1.20)] if tray else [(x,1.) for x in (1.,30.,300.)]
    for mu,mu_tray in combinations:
        if embedded:
            operator=K+permeability_increment(basis,fractions,mu,mu_tray,mixing)
        else:
            operator=K+(mu-1)*S
            if tray:operator=operator+(mu_tray-1)*T
        A=operator[free][:,free].tocsr()
        ml=pyamg.smoothed_aggregation_solver(A)
        u=np.zeros(basis.N)
        u[free],info=cg(A,rhs[free],rtol=5e-9,maxiter=360,M=ml.aspreconditioner())
        if info:raise ValueError(("field solver",info))
        B=-.5*(faces[0].interpolate(u).grad+faces[1].interpolate(u).grad)
        pull=np.sum((B[2]**2-B[0]**2-B[1]**2)*faces[0].dx)*1e-6/(2*MU0)
        row=[label,gap,h,bound,mesh.nelements,basis.N,mu,pull,ref,pull/ref,pull/(out[0][7] if out else pull)]
        if tray:
            row.append(mu_tray)
        if offset or tilt or twist:
            traction=-B*B[2]
            traction[2]+=.5*np.sum(B**2,axis=0)
            dF=traction*(faces[0].dx*1e-6/MU0)[None,:,:]
            lever=np.asarray(faces[0].global_coordinates())-center[:,None,None]
            torque=np.cross(lever,dF,axisa=0,axisb=0,axisc=0)
            row.extend([offset,tilt,twist,azimuth,*dF.sum(axis=(1,2)),*torque.sum(axis=(1,2)),*target])
        out.append(row)
    return out


if __name__=="__main__":
    p=argparse.ArgumentParser();p.add_argument("--h",type=float,default=.30)
    p.add_argument("--bound",type=float,default=12.);p.add_argument("--gap",type=float,required=True)
    p.add_argument("--case",choices=["strong","weak"],required=True)
    p.add_argument("--tray",action="store_true",help="Include the titanium tray permeability sensitivity")
    p.add_argument("--candidate",type=Path,help="CAD input manifest for stowed MP35N and steel shapes")
    p.add_argument("--output-dir",type=Path)
    p.add_argument("--embedded",action="store_true",help="Integrate isolated CAD surfaces in a common air/magnet mesh")
    p.add_argument("--mixing",choices=("arithmetic","harmonic"),default="arithmetic")
    for param in ("offset","tilt","twist","azimuth"):
        p.add_argument("--"+param,type=float,default=0.)
    a=p.parse_args()
    if a.candidate and not a.output_dir:p.error("Select an output directory for the candidate")
    selected=candidate_parts(a.candidate) if a.candidate else None
    if a.embedded and not selected:p.error("Embedded study requires a candidate")
    a.tray=a.tray or bool(selected)
    if selected:print("Meshing two stowed heads with",len(selected),"magnetic CAD bodies each",flush=True)
    volumes={}
    rows=study(a.case,a.gap,a.h,a.bound,a.tray,a.offset,a.tilt,a.twist,a.azimuth,selected,a.embedded,a.mixing,volumes)
    print(rows)
    filename=f"{'tray' if a.tray else 'steel'}_{a.case}_g{a.gap:g}_h{a.h:g}_b{a.bound:g}.csv"
    tilted=bool(a.offset or a.twist or a.tilt)
    if tilted:
        filename="registration_"+filename.replace(".csv",f"_o{a.offset:g}_t{a.tilt:g}_r{a.twist:g}_a{a.azimuth:g}.csv")
    if a.embedded:
        # Leave room for the input manifest under a deep Windows study path.
        filename="embedded_"+a.mixing+"_"+filename.removeprefix("registration_").removeprefix("tray_")
    folder=a.output_dir or HERE
    folder.mkdir(parents=True,exist_ok=True)
    with (folder/filename).open("w",newline="") as f:
        columns="case gap_mm cell_target_mm domain_halfwidth_mm elements nodes steel_mu_r axial_pull_N analytic_air_N relative_analytic relative_same_mesh_air".split()
        if a.tray:columns+=["tray_mu_r"]
        if tilted:
            columns+="offset_mm tilt_deg twist_deg azimuth_deg".split()
            columns+=[f"{method}_{quantity}" for method in ("FEM","disc") for quantity in
                      ("Fx_N","Fy_N","Fz_N","Mx_Nmm","My_Nmm","Mz_Nmm")]
        w=csv.writer(f);w.writerow(columns);w.writerows(rows)
    if selected:
        (folder/(Path(filename).stem+"_inputs.json")).write_text(json.dumps({
            "cad_manifest_sha256":hashlib.sha256(a.candidate.read_bytes()).hexdigest(),
            "bodies":{path.name:hashlib.sha256(path.read_bytes()).hexdigest() for path,_ in selected},
            "embedded_material_volumes":volumes,
            "steel_mu_r":[1,300],"rotor_mu_r":[1,1.05,1.2],
            "excluded":"Purchased motor internal magnetic circuit and remanent fields; nonferrous hardware treated as air"
        },indent=2))
