"""Check complete opposed heads along the loaded tilt predicted by the rigid rim screen."""
import argparse
import csv
import hashlib
import json
from itertools import product
from pathlib import Path

import numpy as np
from build_heads import FACE,HERE,placed,read_servo,rz
import check_stroke as stroke


def tilt(rx,ry):
    # The target face plane is z=dz+rx*y-ry*x. Align its normal exactly.
    n=np.array([ry,-rx,1.])
    n/=np.linalg.norm(n)
    v=np.cross([0.,0.,1.],n)
    cross=np.array([[0.,-v[2],v[1]],[v[2],0.,-v[0]],[-v[1],v[0],0.]])
    return np.eye(3)+cross+cross@cross/(1.+n[2])


def run(proof,joint=None,trial_rotor=None,trial_output=None):
    inputs=proof/"Loads/cad_inputs.json"
    witness=proof/"Loads/rim_reactions.json"
    files=json.loads(inputs.read_bytes())
    result=json.loads(witness.read_bytes())
    wrench=result["worst_selected_hook"]
    output=proof
    pose=None
    slope=np.array([wrench["slope_x_rad"],wrench["slope_y_rad"]])
    final_gap=wrench["center_opening_mm"]
    if joint:
        elastic=json.loads(joint.read_bytes())
        source_key=str(witness.resolve().relative_to((HERE.parent/"Loads").resolve()))
        if hashlib.sha256(witness.read_bytes()).hexdigest()!=elastic["inputs"][source_key]:
            raise ValueError("Elastic and rigid witness sources differ")
        wrench=elastic["case"]
        final_gap=elastic["center_opening_mm"]
        slope=np.array(elastic["slopes_rad"])
        output=joint.parent
        pose=elastic["rotor_pose"]
        carrier=np.array(pose["rotation"])
        angle=np.arccos(np.clip((np.trace(carrier)-1.)/2.,-1.,1.))
        if angle>np.pi/2:
            raise ValueError("Fitted elastic hub pose exceeds a quarter turn")
        skew=(carrier-carrier.T)/(2*np.sin(angle)) if angle>1e-8 else np.zeros((3,3))
    gap=result["measured_seat_gap_mm"]
    model=stroke.load(files)
    for name,record in files.items():
        path=HERE.parent/record["path"]
        if hashlib.sha256(path.read_bytes()).hexdigest()!=record["sha256"]:
            raise ValueError("Candidate source changed for "+name)
        if trial_rotor and name=="lift_rotor":
            path=trial_rotor
        shape=placed(read_servo(path)[0],np.eye(3),np.array([0.,0.,-FACE]))
        model[name]=(shape,model[name][1],np.array(list(product(*stroke.bounds(shape).T))))
    gears=json.loads((stroke.drive_manifest(files).parent/"gears.json").read_bytes())
    ratios=(gears["compound_per_cam"],gears["motor_pinion_per_cam"])
    poses=json.loads((HERE/"poses.json").read_bytes())
    locked=next(s for s in poses if s["name"]=="LoadedLocked")
    clock=wrench["clock_deg"]
    hits=[]
    unwanted=[]
    cam_gaps=[]
    if trial_rotor or trial_output:
        if not (trial_rotor and joint and trial_output):
            raise ValueError("A rotor comparison requires a solved pose, a trial rotor and a separate output")
        if trial_output.resolve() in (proof.resolve(),joint.parent.resolve()):
            raise ValueError("Do not overwrite the baseline loaded-pose study")
        output=trial_output
        output.mkdir(parents=True,exist_ok=True)
    with (output/"tilted_lock_contacts.csv").open("w",newline="") as stream:
        writer=csv.writer(stream)
        writer.writerow(["fraction","face_gap_mm","tilt_deg","active_part","peer_part","intersection_mm3"])
        for fraction in (0.,.25,.50,.75,1.):
            plane=tilt(*(fraction*slope))
            orientation=plane@rz(clock)@stroke.FLIP
            separation=gap+fraction*(final_gap-gap)
            sides=[]
            for peer in (False,True):
                bodies=[]
                drive=0. if peer else locked["active_drive_rot_deg"]
                for name,(shape,group,corners) in model.items():
                    if not stroke.active(group,drive):
                        continue
                    if peer:
                        rot,shift=stroke.transform(group,0.,ratios)
                        rot,shift=orientation@rot,orientation@shift+[0.,0.,separation]
                    else:
                        rot,shift=stroke.transform_state(group,drive,result.get("loaded_lift_mm",locked["active_tray_dz_mm"]),
                                                       locked["active_tray_rot_deg"],ratios)
                        if pose and name=="lift_rotor":
                            # The extracted pose uses the local pre-lift mesh and
                            # includes both carrier axial travel and its tilt.
                            delta=(rot@np.array(pose["translation_mm"])
                                   +[0.,0.,pose["reference_lift_mm"]]-shift)
                            shift=shift+fraction*delta
                            theta=fraction*angle
                            rot=rot@(np.eye(3)+np.sin(theta)*skew+(1.-np.cos(theta))*skew@skew)
                    xyz=corners@rot.T+shift
                    bodies.append((name,shape,rot,shift,xyz.min(axis=0),xyz.max(axis=0)))
                sides.append(bodies)
            tests=count=0
            for a,A,R,t,lo,hi in sides[0]:
                for b,B,S,u,low,high in sides[1]:
                    if joint and (a,b)==("lift_rotor","follower_cam_ring"):
                        from OCP.BRepExtrema import BRepExtrema_DistShapeShape
                        distance=BRepExtrema_DistShapeShape(A,placed(B,R.T@S,R.T@(u-t)))
                        if not distance.IsDone():
                            raise ValueError("Could not measure rotor-to-cam separation")
                        cam_gaps.append(dict(fraction=fraction,separation_mm=distance.Value(),
                            rotor_cad_point_mm=(np.array(distance.PointOnShape1(1).Coord())+[0.,0.,FACE]).tolist()))
                    if np.min(np.minimum(hi,high)-np.maximum(lo,low))<=1e-6:
                        continue
                    tests+=1
                    volume=stroke.interference(A,placed(B,R.T@S,R.T@(u-t)))
                    if volume>stroke.EPS:
                        count+=1
                        writer.writerow([fraction,separation,np.rad2deg(np.arccos(plane[2,2])),a,b,volume])
                        if joint and (a,b)==("lift_rotor","follower_cam_ring"):
                            op=stroke.BRepAlgoAPI_Common(A,placed(B,R.T@S,R.T@(u-t)))
                            if not op.IsDone():
                                raise ValueError("Could not locate the carrier-to-cam intersection")
                            from OCP.TopAbs import TopAbs_SOLID
                            from OCP.TopExp import TopExp_Explorer
                            it=TopExp_Explorer(op.Shape(),TopAbs_SOLID)
                            while it.More():
                                box=stroke.bounds(it.Current())+np.array([0.,0.,FACE])
                                unwanted.append(dict(fraction=fraction,active=a,peer=b,
                                                     active_cad_bounds_mm=box.tolist()))
                                it.Next()
            stream.flush()
            hits.append(dict(fraction=fraction,tested=tests,positive=count))
    sources=[inputs,witness,Path(__file__)]
    if joint:
        sources.append(joint)
    if trial_rotor:
        sources.append(trial_rotor)
    (output/"tilted_lock_check.json").write_text(json.dumps(dict(states=hits,cam_intersections=unwanted,cam_clearance=cam_gaps,
        inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sources},
        scope="Inter-head intersections along the nominal loaded tilt, including intended contacts. "
              +("The rotor follows its fitted elastic hub pose; local deformation is excluded." if joint else
                "Positive volumes locate surfaces requiring contact or elasticity in a coupled model.")
              +(" The trial rotor is screened at the precursor pose; its own equilibrium must be recalculated." if trial_rotor else "")),indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("proof",type=Path)
    p.add_argument("--joint",type=Path)
    p.add_argument("--trial-rotor",type=Path);p.add_argument("--trial-output",type=Path)
    args=p.parse_args()
    run(args.proof,args.joint,args.trial_rotor,args.trial_output)
