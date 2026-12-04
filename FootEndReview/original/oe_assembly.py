"""Insertion witnesses in the Pitch frame, before the two supported journals receive their shaft."""
import json
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from oe_foot import OUT,ID,cad,write_rows
from oe_keepers import pin_at,ring_keepouts


def gap(a,b):
    m=BRepExtrema_DistShapeShape(a,b)
    assert m.IsDone()
    return m.Value()


def overlap(a,b):
    op=cad.BRepAlgoAPI_Common(a,b)
    assert op.IsDone()
    return abs(cad.metrics(op.Shape())[0])


def main():
    spine=cad.read(OUT/"oe_head_spine.step")
    fork=cad.read(OUT/"oe_square_clevis.step")
    pins=[pin_at(z) for z in (14.,22.)]
    rings=ring_keepouts()
    upper=cad.read(OUT/"oe_upper_clearance.step")
    rows=[]
    def record(name,t,a,b):
        rows.append(dict(step=name,travel_from_seat_mm=t,gap_mm=gap(a,b),common_mm3=overlap(a,b)))
    for t in np.linspace(0,19,11):
        record("lug_into_fork",t,cad.pose(spine,ID,np.array([0,0,t])),fork)
    for i,pin in enumerate(pins):
        others=[fork,spine]+pins[:i]
        for t in np.linspace(0,9.45,12):
            record("pin_"+str(i+1),t,cad.pose(pin,ID,np.array([0,-t,0])),cad.group(others))
    for i,ring in enumerate(rings):
        # Own shaft deliberately omitted: elastic snap over its groove requires the real spring.
        opposite=pins[1-i]
        obstacles=cad.group([fork,spine,opposite,*rings[:i]])
        for t in np.linspace(0,12,7):
            record("clip_"+str(i+1)+"_other_obstacles",t,cad.pose(ring,ID,np.array([-t,0,0])),obstacles)
    # Z split removes remote head members. Their lowest point reaches at worst z=31 in
    # the Pitch frame and all insertions have nonnegative axial translation.
    near=cad.group([spine,fork,*pins,*rings])
    upper_pitch=cad.pose(upper,ID,np.array([0,0,-20.6]))
    descent=[]
    for t in np.arange(0.,7.01,.5):
        moved=cad.pose(near,ID,np.array([0,0,t]))
        record("assembled_foot_into_upper",t,moved,upper_pitch)
        descent.append(rows[-1]["gap_mm"])
    write_rows("assembly_path.csv",rows)
    assert max(r["common_mm3"] for r in rows)<1e-6
    # For a rigid translation, the gap varies by at most the travel. Past 7 mm
    # the lowest moving point is 7 - 4.8 = 2.2 mm above the upper's end.
    descent_lower=min(min(descent)-.25,7.-4.80)
    assert descent_lower>.20
    (OUT/"assembly_path.json").write_text(json.dumps(dict(
        sampled_steps=len(rows),max_common_mm3=max(r["common_mm3"] for r in rows),
        fork_lug_side_clearance_each_mm=.030,root_endface_gap_mm=.10,
        pin_hole_diametral_clearance_mm=.010,pin_centerline_misalignment_budget_mm=.005,
        ring_to_fork_plane_min_mm=.040,ring_to_other_ring_full_envelope_min_mm=3.20,
        descent_pitch_deg=0.,descent_min_sample_mm=min(descent),descent_continuous_lower_mm=descent_lower,
        descent_after_020mm_budget_mm=descent_lower-.20,
        clip_snap="The maker supplies the installed dimensions. Elastic insertion force, spring retention, applicator fit and shaft burrs require samples."
    ),indent=2))


if __name__=="__main__":
    main()
