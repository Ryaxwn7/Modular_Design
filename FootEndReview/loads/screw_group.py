"""Engineering demand on a four-M2 group. No preload/friction credited."""
from math import pi, hypot, sqrt
import csv
from pathlib import Path
out=Path(__file__).resolve().parent
# Screw coordinates x=±3, y=−22/+18; four screws run parallel to local Y.
# Face centre to bolt group centre; worst COM radius carried from static envelope.
lever=hypot(53.56-31,2)
cases=[
 ("supported_fixture",hypot(8,2),hypot(20,10)),
 ("single_peer_cone5",8.825985,hypot(169.17682,3.84618)),
 ("single_peer_transverse_bound",8.825985,1478.88205),
]
records=[]
for name,force,face_moment in cases:
    moment=face_moment+lever*force
    # Couple in Y is carried by the two screws in a single cheek at 6 mm spacing.
    # In-plane moments about X/Z are reacted across the two opposed rows, 40 mm apart.
    shear=force+moment/6+moment/40
    tensile=force
    area=pi*.77**2
    vm=hypot(tensile/area,sqrt(3)*shear/area)
    # 2 mm plate less 0.9 mm countersink depth, nominal M2 major diameter.
    bearing=shear/(2*(2-.90))
    records.append([name,force,moment,shear,tensile,vm,bearing])
with (out/"screw_group.csv").open("w",newline="") as f:
    w=csv.writer(f);w.writerow("case force_upper_N bolt_group_moment_upper_Nmm shank_shear_N direct_tension_N shank_nominal_vm_MPa cheek_projected_bearing_MPa".split());w.writerows(records)
