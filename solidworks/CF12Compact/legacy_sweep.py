"""Find the earliest sampled positive-volume R0 fork/tube to fixed servo contact."""
import csv
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SWARM = HERE.parents[1] / "swarm-bots"
sys.path.insert(0, str(SWARM))
from examples.mechanical_single_leg import build_fork, placed, shared_volume
from examples.mechanical_cad_screen import projected_gap, read_servo, yaw_rotation
from swarmbots.design_analysis.kinematics import forward
from swarmbots.design_analysis.model import RobotModel


def run():
    run_dir = SWARM / "runs/mechanical_design_300g"
    servo, mid, half = read_servo(run_dir / "vendor_inputs/cf12.step")
    robot = RobotModel((run_dir / "generate/robot.urdf").read_bytes())
    home = forward(robot, np.zeros(8))
    fixed = []
    for joint, phase in zip(robot.active[::2], [36.3, -148.2, -159.1, 87.5]):
        root = home.joints[joint.name]
        frame = root.rotation @ yaw_rotation(np.deg2rad(phase))
        origin = root.position * 1000 + frame @ [0, -30, 4-mid[2]-half[2]]
        fixed.append((frame, origin + frame @ mid, placed(servo, frame, origin)))
    sizes, pieces, _ = build_fork()
    pitch, yaw = np.meshgrid(np.arange(0,121,2), np.arange(0,360,5), indexing="ij")
    with (HERE/"legacy_contacts.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["leg","direction","first_sample_deg","yaw_deg","piece","fixed_servo","overlap_mm3","min_box_gap_to_100_mm"])
        for leg, joint in enumerate(robot.active[1::2]):
            for sign in (-1,1):
                q = np.zeros((yaw.size,8))
                q[:,2*leg:2*leg+2] = np.deg2rad(np.column_stack((yaw.ravel(),sign*pitch.ravel())))
                q[:,2*leg+1] = np.clip(q[:,2*leg+1], *joint.limits)
                pose = forward(robot,q).links[joint.child]
                candidates = []
                clearance = np.inf
                for name,(center,extent) in sizes.items():
                    centers = pose.position*1000 + pose.rotation @ center
                    for n,(frame,fc,_) in enumerate(fixed):
                        gaps = projected_gap(centers,pose.rotation,np.array(extent),fc,frame,half)
                        clearance = min(clearance, gaps[pitch.ravel()<=100].min())
                        candidates.extend((pitch.ravel()[i],gaps[i],i,n,name) for i in np.flatnonzero(gaps<0))
                result = ["","","","",""]
                for angle,gap,i,n,name in sorted(candidates):
                    shape = placed(pieces[name],pose.rotation[i],pose.position[i]*1000)
                    overlap = shared_volume(shape,fixed[n][2])
                    if overlap > 1e-5:
                        result = [sign*angle,yaw.ravel()[i],name,n+1,round(overlap,6)]
                        break
                writer.writerow([leg+1,sign,*result,round(clearance,5)])
                stream.flush()
                print(leg+1,sign,result,flush=True)


if __name__ == "__main__":
    run()
