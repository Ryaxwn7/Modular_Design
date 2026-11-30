"""3-D scalar-potential FEM sensitivity to soft steel around the docking faces.

Uses two half air boxes with a conforming midplane, prescribed magnetization and
linear effective permeability. Integrates Maxwell stress from both sides of
the midplane, then compares the all-air result to the analytic 12-disc model.
"""
import argparse
import csv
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


def field_mesh(gap,radius,height,recess,h,bound,tray=False,offset=0.,tilt=0.,twist=0.,azimuth=0.):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0);gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ
        mid=gap/2
        boxes=[(3,occ.addBox(-bound,-bound,mid+i*bound,2*bound,2*bound,bound)) for i in (-1,0)]
        solids=[];materials=[]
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
            if tray:
                # Fill the stowed rotor and lug annulus, including the voids.
                # Magnets and steel below take precedence in shared cells.
                soft_ring(-1.80,-.008,3.40,6.22,3)
            for i in range(6):
                x,y=2.55*np.array([np.cos(i*np.pi/3),np.sin(i*np.pi/3)])
                solids.append(cyl(x,y,-recess-height,-recess,radius));materials.append((4 if side else 1)*(-1)**i)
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
        tags={t:m for row,m in zip(mapping[2:],materials) for dim,t in row if dim==3}
        gmsh.option.setNumber("Mesh.MeshSizeMax",2.4)
        gmsh.option.setNumber("Mesh.MeshSizeMin",h*.55)
        gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary",0)
        field=gmsh.model.mesh.field.add("Box")
        for k,v in dict(XMin=-4.1,XMax=4.1,YMin=-4.1,YMax=4.1,ZMin=-1.7,ZMax=gap+1.7,VIn=h,VOut=2.4,Thickness=3.).items():
            gmsh.model.mesh.field.setNumber(field,k,v)
        gmsh.model.mesh.field.setAsBackgroundMesh(field)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature",14)
        gmsh.model.mesh.generate(3)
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


def study(label,gap,h,bound,tray=False,offset=0.,tilt=0.,twist=0.,azimuth=0.):
    d,height,br,recess={"weak":(1.9,.9,1.37,.35),"strong":(2.1,1.1,1.42,.25)}[label]
    mesh,groups,moving_axis,center=field_mesh(gap,d/2,height,recess,h,bound,tray,offset,tilt,twist,azimuth)
    el=ElementTetP1();basis=Basis(mesh,el)
    rhs=br*(asm(z_polarization,basis.with_elements(np.flatnonzero(groups==1)))-asm(z_polarization,basis.with_elements(np.flatnonzero(groups==-1))))
    @LinearForm
    def moving_polarization(v,w):
        return sum(moving_axis[i]*v.grad[i] for i in range(3))
    rhs+=br*(asm(moving_polarization,basis.with_elements(np.flatnonzero(groups==4)))-
             asm(moving_polarization,basis.with_elements(np.flatnonzero(groups==-4))))
    K=asm(laplace,basis);S=asm(laplace,basis.with_elements(np.flatnonzero(groups==2)))
    T=asm(laplace,basis.with_elements(np.flatnonzero(groups==3))) if tray else None
    free=basis.complement_dofs(basis.get_dofs())
    facets=mesh.facets_satisfying(lambda x:abs(x[2]-gap/2)<1e-8)
    if np.any(mesh.f2t[1,facets]==-1):raise ValueError("not an internal field plane")
    faces=[InteriorFacetBasis(mesh,el,facets=facets,side=i) for i in range(2)]
    target=wrench(*center[:2],gap,tilt,twist,azimuth,diameter=d,height=height,remanence=br,recess=recess,order=9)
    ref=-target[2]
    out=[]
    combinations=[(1.,1.),(300.,1.),(300.,1.05),(300.,1.20)] if tray else [(x,1.) for x in (1.,30.,300.)]
    for mu,mu_tray in combinations:
        operator=K+(mu-1)*S
        if tray:
            operator=operator+(mu_tray-1)*T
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
    for param in ("offset","tilt","twist","azimuth"):
        p.add_argument("--"+param,type=float,default=0.)
    a=p.parse_args()
    rows=study(a.case,a.gap,a.h,a.bound,a.tray,a.offset,a.tilt,a.twist,a.azimuth)
    print(rows)
    filename=f"{'tray' if a.tray else 'steel'}_{a.case}_g{a.gap:g}_h{a.h:g}_b{a.bound:g}.csv"
    tilted=bool(a.offset or a.twist or a.tilt)
    if tilted:
        filename="registration_"+filename.replace(".csv",f"_o{a.offset:g}_t{a.tilt:g}_r{a.twist:g}_a{a.azimuth:g}.csv")
    with (HERE/filename).open("w",newline="") as f:
        columns="case gap_mm cell_target_mm domain_halfwidth_mm elements nodes steel_mu_r axial_pull_N analytic_air_N relative_analytic relative_same_mesh_air".split()
        if a.tray:columns+=["tray_mu_r"]
        if tilted:
            columns+="offset_mm tilt_deg twist_deg azimuth_deg".split()
            columns+=[f"{method}_{quantity}" for method in ("FEM","disc") for quantity in
                      ("Fx_N","Fy_N","Fz_N","Mx_Nmm","My_Nmm","Mz_Nmm")]
        w=csv.writer(f);w.writerow(columns);w.writerows(rows)
