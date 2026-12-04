"""Cross-section and fastener demand on the final machined cheek. Units N and mm."""
import csv
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
def main():
    cases = list(csv.DictReader((ROOT / 'loads/screw_group.csv').open()))
    records = []
    # 2 mm plate, through hole radius 1.10; use the full clearance on each side of
    # the taper for a conservative ligament area without crediting the screw head.
    deep = 1.10
    shallow = 0.90
    bore = 1.10
    seat = 1.96
    # The original hole at (0,29) neighbours each bolt at (+/-3,31).
    axis_spacing = math.hypot(3, 31 - 29)
    small_bore = 1.10
    inner_ligament = axis_spacing - seat - small_bore
    net_inner_area = deep*(axis_spacing-bore-small_bore) + shallow*inner_ligament
    side_edge_area = deep*(3-bore) + shallow*(3-seat)
    horn_radius = 6.0
    horn_hole_radius = 0.85
    horn_edge = 6.0 - 6.0/math.sqrt(2) - horn_hole_radius
    net_width = 12 - 5    # central Ø5 shaft hole
    for row in cases:
        v = float(row['shank_shear_N'])
        force = float(row['force_upper_N'])
        group_m = float(row['bolt_group_moment_upper_Nmm'])
        # A second conservative transfer to Pitch centre using the group-centre lever.
        shaft_m = group_m + math.hypot(31,2)*force
        horn_force = force + shaft_m/horn_radius
        records.append({
            'case':row['case'],'inner_ligament_face_mm':inner_ligament,
            'inner_ligament_area_mm2':net_inner_area,
            'one_plane_inner_ligament_average_shear_MPa':v/net_inner_area,
            'one_plane_side_edge_average_shear_MPa':v/side_edge_area,
            'single_cheek_weak_axis_net_bending_MPa':shaft_m/(net_width*2**2/6),
            'single_horn_bolt_side_force_N':horn_force,
            'horn_hole_edge_mm':horn_edge,
            'single_horn_hole_projected_bearing_MPa':horn_force/(1.6*2),
            'single_horn_edge_average_shear_MPa':horn_force/(2*horn_edge),
        })
    with (HERE/'cheek_sections.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=records[0]);w.writeheader();w.writerows(records)
if __name__ == '__main__': main()
