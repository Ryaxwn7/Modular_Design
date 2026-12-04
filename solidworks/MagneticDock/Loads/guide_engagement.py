"""Recover full-diameter shear-pin engagement from the two seated CAD heads."""
import argparse
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.TopAbs import TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"Geometry"))
from build_heads import FACE, read_servo
from check_stroke import bounds


def cylinder_span(part, center, radius):
    solid = read_servo(part)[0]
    it = TopExp_Explorer(solid, TopAbs_FACE)
    spans = []
    while it.More():
        face = TopoDS.Face_s(it.Current())
        surface = BRepAdaptor_Surface(face)
        if surface.GetType() == GeomAbs_Cylinder:
            cyl = surface.Cylinder()
            axis = cyl.Axis()
            xy = np.array(axis.Location().Coord()[:2])
            if (abs(cyl.Radius()-radius)<1e-6 and np.linalg.norm(xy-center)<1e-5 and
                    abs(axis.Direction().Z())>.999999):
                lo, hi = bounds(face)[:,2]
                spans.append((lo,hi))
        it.Next()
    spans.sort()
    if not spans or any(b[0]>a[1]+1e-5 for a,b in zip(spans,spans[1:])):
        raise ValueError(f"Expected a continuous guide cylinder at {center} in {part.name}")
    return min(a for a,_ in spans),max(b for _,b in spans)


def overlap(shaft,bore,gap,lift):
    return min(shaft[1]-FACE+lift, gap+FACE-bore[0])-max(shaft[0]-FACE+lift, gap+FACE-bore[1])


def check(study):
    geo=HERE.parent/"Geometry"
    manifest=study/"Loads/cad_inputs.json"
    cap_data=json.loads(manifest.read_bytes())["receiver_plate"]
    cap=HERE.parent/cap_data["path"]
    if hashlib.sha256(cap.read_bytes()).hexdigest()!=cap_data["sha256"]:
        raise ValueError("Receiver changed after candidate mass calculation")
    reference=geo/"Parts/receiver_plate.step"
    pose_file=geo/"poses.json"
    old_pose=next(s for s in json.loads(pose_file.read_bytes()) if s["name"]=="LoadedLocked")
    lift,old_gap=old_pose["active_tray_dz_mm"],old_pose["face_gap_mm"]
    seat_files=[study/"SeatedPair/full_head_check.json",*sorted(study.parent.glob("Release_*.json"))]
    seats=[]
    for path in seat_files:
        data=json.loads(path.read_bytes())
        if path.name=="full_head_check.json":
            if data["replacements"]["receiver_plate"]["sha256"]!=cap_data["sha256"]:
                raise ValueError("The seated pair is a different revision")
            seat=data["loaded_seating"]
        else:
            if data["receiver_plate.step"]!=cap_data["sha256"]:
                raise ValueError("The offset seat is a different revision")
            seat=data["seating_at_0p83_mm_lift"]
        seats.append((path.stem,float(seat["bracket_mm"][1])))
    cfg=json.loads((study/"Loads/candidate_assumptions.json").read_bytes())["worst_dimensions_mm"]
    with (study/"Loads/port_strength.csv").open() as stream:
        forces=[r for r in csv.DictReader(stream) if r["case"]=="two_module" and r["metric"]=="stop_tangent_N"]
    force=max(float(r["upper"]) for r in forces)
    pins=[geo/"Parts"/f"shear_dowel_{k}.step" for k in (1,2,3)]
    def center(deg):
        a=math.radians(deg)
        return 4.28*np.array([math.cos(a),math.sin(a)])
    shafts=[cylinder_span(pin,center(98+120*i),.345) for i,pin in enumerate(pins)]
    bore=[cylinder_span(cap,center(82+120*i),.380) for i in range(3)]
    original=[cylinder_span(reference,center(82+120*i),.380) for i in range(3)]
    # Preserve the loss between the measured baseline fit and its assessed lower limit.
    tolerance=min(overlap(a,b,old_gap,lift) for a in shafts for b in original)-cfg["stop_contact_length_min"]
    if tolerance<0:
        raise ValueError("The inherited baseline minimum exceeds nominal CAD engagement")
    result=[]
    for name,gap in seats:
        length=min(overlap(a,b,gap,lift) for a in shafts for b in bore)-tolerance
        if length<=0:
            raise ValueError("Lost full-diameter pin engagement")
        arm=cfg["stop_arm_max"]+max(0.,gap-old_gap)
        d=cfg["stop_d_min"]
        result.append(dict(seating=name, gap_upper_mm=gap,minimum_contact_length_mm=length,arm_upper_mm=arm,
                           bearing_MPa=force/(d*length),von_mises_upper_MPa=math.hypot(
                               32*force*arm/(math.pi*d**3),math.sqrt(3)*16*force/(3*math.pi*d**2))))
    paths=[*pins,cap,reference,manifest,pose_file,*seat_files,study/"Loads/port_strength.csv",Path(__file__)]
    out=dict(baseline_gap_mm=old_gap,reference_min_mm=cfg["stop_contact_length_min"],
             retained_axial_allowance_mm=tolerance,force_upper_N=force,seats=result,
             full_diameter_geometry=dict(pin_radius_mm=.345,bore_radius_mm=.380,pitch_radius_mm=4.28,
                 pin_angles_deg=[98+120*i for i in range(3)],bore_angles_deg=[82+120*i for i in range(3)],
                 pin_z_mm=shafts,bore_z_mm=bore,face_z_mm=FACE),
             scope="Full-diameter engagement at measured seating gaps, centered and supplied eccentric seats; same inherited axial manufacturing allowance.",
             sources={str(p.resolve().relative_to(HERE.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in paths})
    (study/"Loads/guide_engagement.json").write_text(json.dumps(out,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    check(parser.parse_args().study)
