"""Extract actual OE foot lands, bound their floor clearance and solve a three-foot stance."""
import json
import math
import sys

import numpy as np
from oe_foot import OUT, OE, PROOF, DOCK, FACE, cad, facet_points, write_rows
from oe_fold import rot
sys.path.insert(0, str(OUT.parent / "contact"))
from contact_checks import pad_geometry, sha


def main():
    source = OUT / "oe_head_spine.step"
    pads, inradius, z = pad_geometry(source)
    env = json.loads((PROOF / "stowed_hook_enclosure.json").read_bytes())
    assert all(sha(DOCK / name) == digest for name, digest in env["stowed_bulk_sources"].items())
    hull = [*env["bulk_radius_height_mm"],
            [env["center_radius_mm"] + env["tip_circle_radius_mm"], env["tip_height_mm"]]]
    reserve = sum((env["axial_mount_allowance_each_mm"], .030, .070, .030, .010))
    rows = []
    for deg in (0, 1, 2, 3, 4, 5):
        a = math.radians(deg)
        nearest = min((z - FACE[2] - height) * math.cos(a) +
                      (inradius - r - env["radial_mount_allowance_each_mm"]) * math.sin(a)
                      for r,height in hull)
        rows.append(dict(tilt_deg=deg, nominal_floor_mm=nearest,
                         allowance_mm=reserve, remaining_mm=nearest - reserve))
    write_rows("ground_plane.csv", rows)
    assert min(rows[i]["remaining_mm"] for i in (0,3)) > 0
    force = .600 * 9.80665 * 1.5
    width, thick, root_r = 2.60, .58, 6.52
    arm = max(math.hypot(p[0][0], p[0][1]) + p[1] for p in pads) - root_r
    bending = 6*force*arm / (width*thick**2)
    shear = 1.5*force / (width*thick)
    E, G = 110000., 110000./(2*1.34)
    deflection = force*arm**3/(3*E*(width*thick**3/12)) + 1.2*force*arm/(G*width*thick)
    # Solve with the actual original lower frames. Pivots stay at the neutral Yaw-axis offset.
    f = json.loads((OE / "baseline.json").read_bytes())["neutral_link_to_base_transforms_mm"]
    frames = [np.array(f[f"leg_{i}_lower"]) for i in range(1,5)]
    down = -frames[0][:3,2]
    head = facet_points(cad.read(OUT / "oe_foot.step"))
    upper = facet_points(cad.read(OUT / "oe_upper_clearance.step"))
    hardware = facet_points(cad.group([cad.read(OUT / "oe_square_clevis.step"),cad.read(OUT / "oe_retained_pins.step")]))
    heights, ground_xy, foot_axes = [], [], []
    for i, F in enumerate(frames):
        target = F[:3,:3].T @ down
        yaw = math.degrees(math.atan2(target[1], target[0])) if i else 0.
        pitch = math.degrees(math.acos(np.clip(target[2],-1.,1.))) if i else 0.
        r = F[:3,:3] @ rot(yaw, pitch)
        if i:
            assert np.linalg.norm(r[:,2]-down) < 1e-6
        plane_center = F[:3,3] + r[:,2]*z
        if i:
            ground_xy.append(plane_center @ frames[0][:3,:2])
            foot_axes.append(float(plane_center @ down))
        upper_F = np.array(f[f"leg_{i+1}_upper"])
        upper_r = upper_F[:3,:3] @ rot(yaw,0.)
        heights.append(dict(leg=i+1,yaw_deg=yaw,pitch_deg=pitch,
            head_and_lands_down_mm=max((head @ r.T+F[:3,3])@down),
            clevis_and_pins_down_mm=max((hardware @ r.T+F[:3,3])@down),
            slotted_upper_down_mm=max((upper @ upper_r.T+upper_F[:3,3])@down)))
    support = np.array(ground_xy)
    origin_inradius = min(abs(np.linalg.det(np.array([s,t])))/np.linalg.norm(s-t) for s,t in zip(support,np.roll(support,1,axis=0)))
    assert np.ptp(foot_axes) < 1e-6
    ground = min(foot_axes)
    for d in heights:
        for name in ("head_and_lands","clevis_and_pins","slotted_upper"):
            d[name+"_clearance_mm"] = ground-d.pop(name+"_down_mm")
    write_rows("stance.csv", heights)
    data=dict(mount_sha256=sha(source),pad_pitch_radius_mm=math.hypot(*pads[0][0][:2]),
              pad_radius_mm=pads[0][1],pad_z_mm=z,all_azimuth_support_inradius_mm=inradius,
              pad_area_mm2=pads[0][2],robust_0_to_3_deg_mm=min(rows[i]["remaining_mm"] for i in (0,3)),
              design_mass_kg=.600,single_pad_force_N=force,single_pad_root_arm_mm=arm,
              nominal_edge_bend_MPa=bending,nominal_root_shear_MPa=shear,ideal_edge_deflection_mm=deflection,
              whole_pad_average_pressure_MPa=force/pads[0][2],gravity_unit=down.tolist(),
              body_origin_height_mm=ground,sphere_ground_gap_mm=ground-25.75,
              foot_center_triangle_inradius_mm=origin_inradius,
              ground_load_reference="Equal reactions for a centered vertical resultant. Verify actual mass properties and support fractions on finished hardware.")
    (OUT / "ground.json").write_text(json.dumps(data,indent=2))


if __name__=="__main__":
    main()
