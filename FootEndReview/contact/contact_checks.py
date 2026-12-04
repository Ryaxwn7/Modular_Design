"""Check the actual stowed RT28AU head and machined support lands against a level contact plane."""

import argparse
import csv
import hashlib
import json
import math
import sys
from itertools import combinations
from pathlib import Path

import numpy as np
from OCP.BRepAdaptor import BRepAdaptor_Curve, BRepAdaptor_Surface
from OCP.BRepGProp import BRepGProp
from OCP.GeomAbs import GeomAbs_Circle, GeomAbs_Plane
from OCP.GProp import GProp_GProps
from OCP.TopAbs import TopAbs_EDGE, TopAbs_FACE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent/"cad"))
from design import bounds, read

DOCK = ROOT/"solidworks/MagneticDock"
PROOF = DOCK/"Loads/Qualification/BroadFit/RT28AU/Proof"
FACE = 53.56
G = 9.80665

def sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()

def csv_rows(p: Path) -> list[dict]:
    with p.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))

def read_au(key: str):
    row = json.loads((PROOF/"Loads/cad_inputs.json").read_text())[key]
    path = DOCK / row["path"]
    assert sha(path) == row["sha256"]
    return read(path)

def pad_geometry(part: Path) -> tuple:
    shape = read(part)
    z_top = bounds(shape)[5]
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    pads = []
    while ex.More():
        face = TopoDS.Face_s(ex.Current())
        ex.Next()
        surf = BRepAdaptor_Surface(face)
        if surf.GetType() != GeomAbs_Plane or abs(bounds(face)[2]-z_top)>1e-5:
            continue
        curve_it = TopExp_Explorer(face, TopAbs_EDGE)
        edge = BRepAdaptor_Curve(TopoDS.Edge_s(curve_it.Current()))
        assert edge.GetType() == GeomAbs_Circle
        r = edge.Circle().Radius()
        props = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, props)
        assert abs(props.Mass() - math.pi*r*r) < 1e-6
        pads.append((props.CentreOfMass().Coord(),r,props.Mass()))
    assert len(pads) == 3
    # The support function of three disks equals that of their convex hull.
    centers = np.array([p[0][:2] for p in pads])
    assert np.linalg.norm(centers.mean(0)) < 1e-5
    radii = [p[1] for p in pads]
    center_hull_inradius = min(abs(a[0]*b[1]-a[1]*b[0])/np.linalg.norm(b-a)
                               for a,b in combinations(centers,2))
    return pads, center_hull_inradius+min(radii), min(p[0][2] for p in pads)

def out_table(name: str, keys: list[str], rows) -> None:
    with (HERE/name).open("w",newline="",encoding="utf-8") as f:
        w=csv.writer(f); w.writerow(keys); w.writerows(rows)

def run() -> None:
    source = HERE.parent/"cad/parts/spine.step"
    pads, support_radius, height = pad_geometry(source)
    tip_z = bounds(read_au("lift_rotor"))[5]
    old_z = bounds(read_au("receiver_plate"))[5]
    assert abs(old_z - FACE) < 1e-5
    env = json.loads((PROOF/"stowed_hook_enclosure.json").read_text())
    assert abs(tip_z-FACE +.001-env["tip_height_mm"]) < 1e-5
    # Check every component behind the measured old-head bulk enclosure, including the power-off cam.
    # The old head rotation and its other components are retained. Removed parts give conservative bounds.
    for name, digest in env["stowed_bulk_sources"].items():
        assert sha(DOCK/name) == digest, name
    hulls = [*env["bulk_radius_height_mm"],
             [env["center_radius_mm"]+env["tip_circle_radius_mm"],env["tip_height_mm"]]]
    # Axial placement of the rotor +/-0.008 from AU, plus first-article acceptance allocations;
    # total loss along the plane normal is conservative over the accepted 0...3 degrees.
    deductions = {"AU_axial_mm":env["axial_mount_allowance_each_mm"],
                  "machined_pad_heights_mm":.030, "allowed_loaded_recession_mm":.070,
                  "floor_flatness_debris_mm":.030, "measurement_uncertainty_mm":.010}
    def margin(deg):
        a=math.radians(deg)
        lower=(height-FACE)*math.cos(a)+support_radius*math.sin(a)
        return min(lower-z*math.cos(a)-(r+env["radial_mount_allowance_each_mm"])*math.sin(a) for r,z in hulls)
    # Individual difference = A*cos(theta)+B*sin(theta); for positive endpoints and
    # theta range < 90 degrees each interior point is bounded below by their minimum.
    robust=min(margin(0),margin(3))-sum(deductions.values())
    assert robust > 0
    out_table("ground_plane.csv",["tilt_deg","nominal_separation_bound_mm","reserved_normal_loss_mm","remaining_mm"],
              [(a,margin(a),sum(deductions.values()),margin(a)-sum(deductions.values())) for a in [0,1,2,3,4,5]])
    m = json.loads((HERE.parent/"strength/static_limits.json").read_text())["design_mass_bound_kg"]
    F=m*G*1.5
    width,thick,root_radius=2.60,.58,6.52
    # These are the drawing's minimum prismatic arm section and inner attachment radius.
    # Extension of the thin arm all the way to the outside edge bounds its bending compliance
    # for a rigid root. It does not bound housing compliance or local indentation.
    L_outer=max(math.hypot(x[0][0],x[0][1])+x[1] for x in pads)-root_radius
    area=width*thick
    moment=F*L_outer
    bending=6*moment/(width*thick**2)
    transverse=1.5*F/area
    inert=width*thick**3/12
    E,nu=110000.,.34
    Gmod=E/(2*(1+nu))
    deflection=F*L_outer**3/(3*E*inert)+1.2*F*L_outer/(Gmod*area)
    # Circular land: optimum nominal centred pressure; contact fraction vanishes for
    # a perfectly rigid tilted floor. First-article pressure film must establish actual area.
    out_table("ground_load.csv",["case","resultant_per_loaded_pad_N","avg_on_whole_pad_MPa","outer_edge_bending_MPa","beam_deflection_mm"],[
        (label,load,load/min(p[2] for p in pads),bending*load/F,deflection*load/F)
        for label,load in [("three_feet_three_lands_equal_quasistatic",m*G/9),("one_foot_one_land_service",m*G),
                           ("one_foot_one_land_1p5g",F)]])
    torque={}
    for row in csv_rows(PROOF/"drive_torque_sensitivity.csv"):
        key=row["operation"]; demand=float(row["required_Nmm"])
        if key not in torque or demand>torque[key]["max_required_Nmm"]:
            torque[key]={"max_required_Nmm":demand,"available_model_Nmm":float(row["available_Nmm"]),"reaction_arm_mm":float(row["leaf_reaction_arm_mm"])}
    out_table("bench_spectrum.csv",["block","initial_cycles","frequency_Hz","condition","load","metric"],
        [("A_ground",600,1,"stowed, level, each of three outer lands in turn on spherical fixture; separate 600 cycles for each land",
          f"0 to {m*G:.3f} N per land","load/deflection both directions, marks, residual offset, protected components clear"),
         ("B_ground_peak",1,0,"stowed, 3 deg and level, each land in turn; single static qualification ramp",
          f"0 to {F:.3f} N per land","under-load recession <= 0.070 mm, no hook contact"),
         ("C_dock",60,.1,"two modules carried in guides, approach / lock / unload / release / eject; at least 60 each for 60,180,300 deg",
          "module weight supported, externally applied tensile/shear/moment nominal zero","six-axis interface residual and maximum cam torque, displacement and release success"),
         ("D_repeat",1,0,"repeat B and nine-state dimensions after blocks A-C","as above","no cracks or pads tearing, retained geometric gap under worst stack; note excursions")])
    rep={"source_spine_sha256":sha(source),"original_AU_rotor_Z_mm":tip_z,"original_receiver_Z_mm":old_z,
         "unprotected_tip_protrusion_mm":tip_z-old_z,"pad_disks_pitch_frame_center_radius_area":pads,
         "support_hull_inradius_mm":support_radius,"new_normal_gap_mm":height-tip_z,
         "tilt_range_continuous_deg":[0,3],"nominal_min_plane_margin_mm":min(margin(0),margin(3)),
         "tolerance_and_service_allocations":deductions,"worst_design_gap_after_allowances_mm":robust,
         "single_land_proof_N":F,"single_land_lever_mm":L_outer,"root_moment_Nmm":moment,
         "root_transverse_peak_MPa":transverse,"beam_bending_MPa":bending,"elastic_assumptions_E_MPa":E,
         "fixed_root_beam_tip_displacement_mm":deflection,"old_AU_cam_drive_case_maxima":torque}
    (HERE/"contact_results.json").write_text(json.dumps(rep,indent=2)+"\n")
    print(json.dumps(rep,indent=2))

if __name__ == "__main__":
    run()
