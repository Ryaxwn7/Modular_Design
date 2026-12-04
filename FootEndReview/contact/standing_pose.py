"""CF12 B three-foot standing pose, from the native tessellation and the measured foot plane (mm)."""

import argparse
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "solidworks/CF12Compact"))
from layout import FRAMES, HERE as CF12, OPTIONS, ry, rz


def solve(mesh: Path, plane_z: float) -> dict:
    down = -FRAMES[0][:, 2]
    pitch_r = sum(OPTIONS["B"]) + 17
    joint = []
    for i, frame in enumerate(FRAMES):
        u = frame.T @ down
        yaw = math.degrees(math.atan2(u[1], u[0])) if i else 0.
        pitch = math.degrees(math.acos(np.clip(u[2], -1, 1))) if i else 0.
        joint.append((yaw, pitch))

    def rotation(i, distal):
        y, p = joint[i]
        return FRAMES[i] @ rz(y) @ (ry(p) if distal else np.eye(3))

    feet = np.array([F[:, 2] * pitch_r + rotation(i, True)[:, 2] * plane_z for i, F in enumerate(FRAMES)])
    assert all(np.linalg.norm(rotation(i, True)[:, 2] - down) < 1e-8 for i in (1, 2, 3))
    ground = feet[1] @ down
    assert np.ptp(feet[1:] @ down) < 1e-8

    with (mesh / "parts.tsv").open(encoding="utf-8-sig") as stream:
        files = {r["id"]: r for r in csv.DictReader(stream, delimiter="\t")}
    F = FRAMES[0]
    tops = {}
    leaf_count = 0
    sha = hashlib.sha256()
    for path in sorted([mesh / "parts.tsv", mesh / "B.tsv", *mesh.glob("*.f32")]):
        sha.update(path.name.encode() + b"\0" + path.read_bytes())
    for line in (mesh / "B.tsv").read_text(encoding="utf-8-sig").splitlines():
        leaf, idx, tr = line.split("\t")
        pose = np.fromstring(tr, sep=" ")
        vertices = np.fromfile(mesh / f"{idx}.f32", dtype="<f4").reshape(-1, 3)
        neutral = vertices @ pose[:9].reshape(3, 3) + pose[9:12] * 1000
        leaf_count += 1
        distal = leaf.startswith("CC_Distal-")
        if distal or leaf.startswith("CC_B_carrier-"):
            local = (neutral - F[:, 2] * pitch_r) @ F
            for i, f in enumerate(FRAMES):
                high = local @ (rotation(i, distal).T @ down) + (f[:, 2] @ down) * pitch_r
                prefix = "old_head" if distal and "RT28AU_Common_Head" in leaf else "structure"
                key = (prefix, leaf, i+1)
                tops[key] = float(high.max())
        else:
            tops[("structure", leaf, 0)] = float((neutral @ down).max())

    # B mass ledger includes four real placements, including duplicate part instances.
    mass, position = [], []
    moving_group = []
    changed_rows=list(csv.DictReader((HERE.parent/"loads/mass_change.csv").open(encoding="utf-8-sig")))
    removed={r["part"] for r in changed_rows if float(r["total_mass_change_g"])<0 and not r["part"].startswith("back_body")}
    with (CF12 / "mass_budget.csv").open() as stream:
        for row in csv.DictReader(stream):
            if row["option"] != "B" or row["part"] in removed:
                continue
            q = np.array([float(row[k + "_mm"]) for k in "xyz"])
            group = int(row["expanded_leg"])
            if group:
                i = group-1
                pivot = FRAMES[i][:, 2] * pitch_r
                q = pivot + rotation(i, row["component"].startswith("CC_Distal-")) @ FRAMES[i].T @ (q-pivot)
            mass.append(float(row["mass_g"]))
            position.append(q)
            moving_group.append((group,row["component"].startswith("CC_Distal-")))
    cad=json.loads((HERE.parent/"cad/manufactured.json").read_bytes())
    back=next(r for r in csv.DictReader((ROOT/"solidworks/MagneticDock/Loads/Qualification/BroadFit/RT28AU/Proof/Loads/head_mass.csv").open()) if r["part"]=="back_body")
    delta=[(-float(back["mass_g"]),np.array([float(back["com_x_mm"]),float(back["com_y_mm"]),float(back["com_z_face_mm"])+53.56]))]
    for r in changed_rows:
        if r["part"] in cad:
            delta.append((float(r["unit_mass_g"]),np.array(cad[r["part"]]["centroid_mm"])))
    for i, F in enumerate(FRAMES):
        for m, local in delta:
            mass.append(m)
            position.append(F[:,2]*pitch_r+rotation(i,True)@local)
            moving_group.append((i+1,True))
    new_mass=json.loads((HERE.parent/"loads/basis.json").read_bytes())["analysis_mass_kg"]
    assert abs(sum(mass) - 1000*new_mass)<1e-6
    com = np.average(position, weights=mass, axis=0)
    basis = FRAMES[0][:, :2]
    supports = feet[1:] @ basis
    xy = com @ basis
    reactions = np.linalg.solve(np.vstack((supports.T, np.ones(3))), np.r_[xy, 1])
    assert min(reactions) > 0 and np.linalg.norm(reactions @ supports-xy) < 1e-9
    torques=[]
    for i,frame in enumerate(FRAMES):
        pivot=frame[:,2]*pitch_r
        axes=[frame[:,2], (frame@rz(joint[i][0]))[:,1]]
        contact=-(sum(mass)/1000*9.80665)*reactions[i-1]*down if i else np.zeros(3)
        efforts=[]
        for axis,is_pitch in zip(axes,[False,True]):
            couple=np.cross(feet[i]-pivot,contact)
            for m,pos,(leg,distal) in zip(mass,position,moving_group):
                if leg==i+1 and (not is_pitch or distal):
                    couple+=np.cross(pos-pivot,m/1000*9.80665*down)
            efforts.append(float(-axis@couple/1000))
        torques.append(efforts)
    limits = {}
    for kind in ["old_head", "structure"]:
        key = max((k for k in tops if k[0] == kind), key=tops.get)
        limits[kind] = {"leg": key[-1], "component": key[1], "nominal_gap_mm": ground-tops[key]}
    return {
        "source": "CF12Compact B original native tessellation, mapped as fold.py plus source geometry",
        "mesh_sha256_names_and_bytes": sha.hexdigest(), "n_layout_leaves": leaf_count,
        "gravity_unit_body_xyz": down.tolist(), "joints_deg_yaw_pitch_L1_to_L4": joint,
        "foot_plane_z_local_mm": plane_z, "origin_height_mm": ground,
        "ground_feet_body_xyz_mm": feet[1:].tolist(), "tilt_work_limit_deg_from_B": 100,
        "structure_ground_clearance": limits,
        "candidate_static_joint_effort_Nm_yaw_pitch":torques,"candidate_mass_g": sum(mass), "candidate_pose_COM_mm": com.tolist(),
        "candidate_normal_reactions_N_L2_L3_L4": (reactions * sum(mass) / 1000 * 9.80665).tolist(),
        "perpendicular_distance_central_axis_to_support_triangle_edges_mm": min(np.linalg.norm((supports[i]+supports[(i+1)%3])/2) for i in range(3)),
        "scope": "Static level floor, rigid planar feet, vertical reactions at all three foot centres. Torques, compliance, approach path and dynamic gait need separate checks; mesh is nominal. New spine qualified separately."
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mesh", type=Path)
    parser.add_argument("--plane-z", type=float, required=True)
    args = parser.parse_args()
    result = solve(args.mesh, args.plane_z)
    (HERE/"standing_pose.json").write_text(json.dumps(result, indent=2)+"\n")
    print(result["structure_ground_clearance"], result["joints_deg_yaw_pitch_L1_to_L4"])

