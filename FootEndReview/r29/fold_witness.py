"""Independent detailed mesh distances and exact B-rep intersection witnesses near the stops."""
import csv
import sys
import math
import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

from build import OUT, R29, OE, OFFSET, PIVOT, cad, fork, translated, write_json
from verify import tagged, intersections, corners
sys.path.insert(0,str(OUT.parent/"assembly"))
from check_motion import obj, gap, move


def mesh(group):
    chunks=[]
    for s in group:
        BRepMesh_IncrementalMesh(s,.015,False,.07,True)
        ex=TopExp_Explorer(s,TopAbs_FACE)
        while ex.More():
            loc=TopLoc_Location();tri=BRep_Tool.Triangulation_s(TopoDS.Face_s(ex.Current()),loc)
            if tri is None:
                # An unmeshed trimmed face is enclosed by its six B-rep box faces.
                vs=corners(cad.bounds(ex.Current()))
                fs=np.array([[0,1,3],[0,3,2],[4,6,7],[4,7,5],[0,4,5],[0,5,1],[2,3,7],[2,7,6],[0,2,6],[0,6,4],[1,5,7],[1,7,3]])
                chunks.append(vs[fs]);ex.Next();continue
            v=np.array([tri.Node(i).Transformed(loc.Transformation()).Coord() for i in range(1,tri.NbNodes()+1)])
            f=np.array([tri.Triangle(i).Get() for i in range(1,tri.NbTriangles()+1)])-1
            chunks.append(v[f]);ex.Next()
    return obj(np.vstack(chunks))


def angles(y,p):
    cy,cp=np.cos(np.deg2rad([y,p]));sy,sp=np.sin(np.deg2rad([y,p]))
    return np.array([[cy,-sy,0],[sy,cy,0],[0,0,1]])@np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])


def certify_ends(moving,chassis,carriage,new):
    outer_radius=max(np.linalg.norm(corners(cad.bounds(s)),axis=1).max() for s in new)
    mesh_margin=.06
    pending=[(q0,q1,y,y+10.) for q0,q1 in [(-120.,-106.),(106.,120.)] for y in range(0,360,10)]
    cells=[];smallest=(1.e6,0.,0.)
    while pending:
        p0,p1,y0,y1=pending.pop();p=(p0+p1)/2;y=(y0+y1)/2
        move(moving,angles(y,p),PIVOT);fixed_gap=gap(moving,chassis)
        move(moving,angles(0,p),PIVOT);carriage_gap=gap(moving,carriage)
        pg=2*outer_radius*math.sin(math.radians(p1-p0)/4.)
        yg=2*outer_radius*math.sin(math.radians(y1-y0)/4.)
        lower=min(fixed_gap-pg-yg,carriage_gap-pg)-mesh_margin
        smallest=min(smallest,(min(fixed_gap,carriage_gap),p,y))
        if lower>.10:
            cells.append([p0,p1,y0,y1,fixed_gap,carriage_gap,lower]);continue
        if max(p1-p0,y1-y0)<.035:
            cells.append([p0,p1,y0,y1,fixed_gap,carriage_gap,lower]);continue
        if y1-y0>p1-p0:pending.extend([(p0,p1,y0,y),(p0,p1,y,y1)])
        else:pending.extend([(p0,p,y0,y1),(p,p1,y0,y1)])
    with (OUT/"endrange_cells.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow(["pitch_from_deg","pitch_to_deg","yaw_from_deg","yaw_to_deg","mesh_gap_fixed_mm","mesh_gap_carriage_mm","lower_bound_mm"]);w.writerows(cells)
    return dict(cells=len(cells),yaw_deg=[0,360],pitch_intervals_deg=[[-120,-106],[106,120]],motion_radius_mm=outer_radius,
                combined_mesh_allowance_mm=mesh_margin,minimum_sample=[*smallest],estimated_min_after_mesh_and_cell_motion_mm=min(c[-1] for c in cells))


def main():
    original=cad.solids(cad.read(R29/"bench_N20.step"));assert len(original)==109
    base=original[:56]+original[98:]+[cad.read(R29/"plug_service_space.step")]
    upper=[original[i] for i in range(56,88) if i!=68]
    ext=fork(cad.read(R29/"pitch/pitch_fork.step"))[1]
    new=[ext,*cad.solids(translated(cad.read(OE/"oe_foot.step"),OFFSET)),*cad.solids(translated(cad.read(OE/"oe_retained_pins.step"),OFFSET))]
    for z in (43.65,51.65):new.append(cad.tube((-2,.64,z),(0,1,0),2.4,.56))
    moving=mesh(new);chassis=mesh(base);carriage=mesh(upper);samples=[]
    if "--ends" in sys.argv:
        result=certify_ends(moving,chassis,carriage,new)
        fixed=[tagged(i,s) for i,s in zip([*range(56),*range(98,110)],base)]
        result["stop_witnesses"]=[]
        for p in (-120.,120.):
            def lookup(y):
                move(moving,angles(y,p),PIVOT)
                return gap(moving,chassis),y
            trial,y=min(lookup(y) for y in range(0,360,5));trial,y=min(lookup(a) for a in np.arange(y-5,y+5.01,.1))
            moved=[tagged(i,cad.pose(s,angles(y,p),PIVOT)) for i,s in enumerate(new)]
            smallest=(np.inf,None,None)
            for i,s,b in moved:
                for j,t,c in fixed:
                    spans=np.maximum(0.,np.maximum(b[:3]-c[3:],c[:3]-b[3:]))
                    if np.linalg.norm(spans)>=min(smallest[0],trial+.15):continue
                    dist=BRepExtrema_DistShapeShape(s,t);assert dist.IsDone()
                    smallest=min(smallest,(dist.Value(),i,j))
            assert np.isfinite(smallest[0]);result["stop_witnesses"].append(dict(pitch_deg=p,yaw_deg=y,mesh_gap_mm=trial,exact_gap_mm=smallest[0],moving_index=smallest[1],original_bench_index=smallest[2],exact_intersections=intersections(moved,fixed)))
        write_json("endrange.json",result)
        return
    for p in (-120,-115,-110,-105,-101,101,105,110,115,120):
        move(moving,angles(0,p),PIVOT);high=gap(moving,carriage)
        for yaw in range(0,360,5):
            move(moving,angles(yaw,p),PIVOT)
            samples.append((p,yaw,gap(moving,chassis),high))
    with (OUT/"fold_witness.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow(["pitch_deg","yaw_deg","mesh_stationary_gap_mm","mesh_carriage_gap_mm"]);w.writerows(samples)
    # Exact Boolean intersections at the closest sampled Yaw at both stops and the two nearest approach bands.
    witness=[]
    for p in (-120,-110,-105,105,110,120):
        _,yaw,g,h=min((r for r in samples if r[0]==p),key=lambda r:r[2]);grp=[]
        for group,obstacles,az,minimum in [("fixed",base,yaw,g),("co_rotating",upper,0,h)]:
            inspected=intersections([tagged(i,cad.pose(s,angles(az,p),PIVOT)) for i,s in enumerate(new)],
                [tagged(i,s) for i,s in enumerate(obstacles)])
            if inspected["overlaps"]:print(p,az,group,inspected["overlaps"],flush=True)
            grp.append(dict(group=group,yaw_deg=az,min_mesh_gap_mm=minimum,**inspected))
        witness.append(dict(pitch_deg=p,tests=grp))
    write_json("fold_witness.json",dict(sample_count=len(samples),yaw_step_deg=5,mesh_deflection_mm=.015,
        min_sampled_stationary_gap_mm=min(r[2] for r in samples),min_sampled_carriage_gap_mm=min(r[3] for r in samples),
        exact_intersection_witness=witness))


if __name__=="__main__":main()
