"""Plane-stress tooth and thin bore-wall screen cut from the actual motor pinion STEP."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import gmsh
import numpy as np
from scipy.sparse.linalg import splu
from skfem import Basis, ElementTriP2, ElementVector, FacetBasis, LinearForm, MeshTri, asm
from skfem.helpers import dot
from skfem.models.elasticity import linear_elasticity


def section(step,center,z,h):
    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal",0)
        gmsh.option.setNumber("General.NumThreads",1)
        occ=gmsh.model.occ
        body=occ.importShapes(str(step))
        disk=occ.addDisk(*center,z,1.,1.)
        faces,_=occ.intersect(body,[(2,disk)])
        if len(faces)!=1 or faces[0][0]!=2:raise ValueError("Missing single pinion cross section")
        occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMin",h)
        gmsh.option.setNumber("Mesh.MeshSizeMax",h)
        gmsh.model.mesh.generate(2)
        ids,xyz,_=gmsh.model.mesh.getNodes()
        order=np.argsort(ids)
        _,tri=gmsh.model.mesh.getElementsByType(2)
        nodes=xyz.reshape(-1,3)[:,:2]-center
        return MeshTri(nodes.T,order[np.searchsorted(ids[order],tri)].reshape(-1,3).T)
    finally:gmsh.finalize()


@LinearForm
def inward(v,w):
    return -dot(v,w.n)


def stresses(basis,u,E,nu):
    grad=basis.interpolate(u).grad
    strain=(grad+grad.swapaxes(0,1))*.5
    sig=strain*E/(1+nu)
    trace=np.trace(strain,axis1=0,axis2=1)*E*nu/(1-nu**2)
    sig[0,0]+=trace;sig[1,1]+=trace
    x,y,xy=sig[0,0],sig[1,1],sig[0,1]
    return np.sqrt(x*x-x*y+y*y+3*xy*xy)


def run(folder,out):
    spec=json.loads((folder/"gears.json").read_bytes())
    with (folder/"drive.csv").open() as f:drive={r["part"]:r for r in csv.DictReader(f)}
    count,_=spec["external_teeth"];m=spec["external_module_mm"]
    name=f"motor_pinion_{count}"
    motor=drive[name]
    compound=drive[next(k for k in drive if k.startswith("compound_") and k!="compound_journal")]
    def center(row):return np.array([float(row[k]) for k in ("com_x_mm","com_y_mm")])
    C=center(motor);delta=C-center(compound)
    base_angle=math.atan2(delta[1],delta[0])+math.pi+math.pi/count
    pitch=count*m/2;tip=pitch+spec["profiles"]["motor"][0]*m
    dedendum=pitch-spec["profiles"]["motor"][1]*m
    path=folder/"Parts"/(name+".step")
    E,nu=200000.,.29
    width=.54
    rows=[]
    for size in (.013,.008,.005):
        mesh=section(path,C,float(motor["com_z_pitch_mm"]),size)
        elem=ElementVector(ElementTriP2())
        b=Basis(mesh,elem,intorder=3)
        K=linear_elasticity(E*nu/(1-nu**2),E/(2*(1+nu))).assemble(b)
        boundary=mesh.boundary_facets()
        tips=mesh.p[:,mesh.facets[:,boundary]]
        radial=np.linalg.norm(tips,axis=0)
        bore=boundary[np.max(abs(radial-.4),axis=0)<1e-6]
        free=b.complement_dofs(b.get_dofs(facets=bore))
        solver=splu(K[free][:,free].tocsc())
        # Actual corner stresses of the P2 plane-stress field, before any nodal averaging.
        vert=Basis(mesh,elem,quadrature=(np.array([[0.,1.,0.],[0.,0.,1.]]),np.ones(3)/6))
        rad=np.linalg.norm(vert.global_coordinates(),axis=0)
        point=tips.mean(axis=1)
        a=np.angle(np.exp(1j*(np.arctan2(point[1],point[0])-base_angle)))
        r=np.linalg.norm(point,axis=0)
        direct=np.zeros(b.N);ix,iy=b.split_indices()
        direct[ix]=-b.doflocs[1,ix];direct[iy]=b.doflocs[0,iy]
        for sign in (-1,1):
            flank=(a*sign>0)&(a*sign<math.pi/count)
            # Sweep two finite flank segments. The outer segment reaches the
            # tooth tip; its selection excludes the circumferential top land.
            for start,end in ((.60,.63),(tip-.025,tip)):
                selection=boundary[flank&(r>=start)&(r<=end)&(np.ptp(radial,axis=0)>1e-5)]
                if len(selection)<2:raise ValueError("Tooth flank selection too short")
                F=asm(inward,FacetBasis(mesh,elem,facets=selection,intorder=3))
                # Use the upstream gearbox 0.88 Nmm continuous limit, even
                # though the adverse motor-efficiency case delivers less.
                scale=.88/abs(direct@F)
                u=np.zeros(b.N);u[free]=solver.solve(F[free]*scale/width)
                stress=stresses(vert,u,E,nu)
                root=(rad<=dedendum+.035)
                hotspot=np.unravel_index(np.argmax(np.where(root,stress,-1.)),stress.shape)
                at=vert.global_coordinates()[:,hotspot[0],hotspot[1]]
                reaction=K@u*width
                if abs(abs(direct@(reaction-F*scale))-.88)>1e-6:
                    raise ValueError("Bore reaction does not balance applied torque")
                rows.append(dict(target_h_mm=size,triangles=mesh.nelements,flank=sign,
                    loaded_from_mm=start,loaded_to_mm=end,face_width_mm=width,input_Nmm=.88,
                    resultant_N=math.hypot(F[ix].sum(),F[iy].sum())*scale,
                    root_vertex_MPa=stress[hotspot],hot_x_mm=at[0],hot_y_mm=at[1],
                    bore_vertex_MPa=np.max(stress[abs(rad-.4)<1e-6]),
                    loaded_flank_vertex_MPa=stress.max(),
                    mean_bore_torsional_shear_MPa=.88/(2*math.pi*.4**2*width)))
    out.mkdir(parents=True,exist_ok=True)
    with (out/"motor_pinion_section.csv").open("w",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows)
    (out/"motor_pinion_section_inputs.json").write_text(json.dumps(dict(
        sources={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in (path,folder/"gears.json",Path(__file__))},
        support="fully secured rigid bore",material_law="isotropic linear plane stress",E_MPa=E,poisson=nu,
        scope="tooth bending and thin wall; shaft attachment, contact indentation, fatigue and face misalignment separate"
    ),indent=2))
    for h in sorted({r["target_h_mm"] for r in rows}):
        print(h,max(r["root_vertex_MPa"] for r in rows if r["target_h_mm"]==h))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("drive",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args();run(args.drive,args.output)
