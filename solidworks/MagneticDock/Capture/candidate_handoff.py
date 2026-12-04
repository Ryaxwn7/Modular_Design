"""Run the controlled approach to the pilots, including both projecting stowed trays."""
import argparse
import csv
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path

from capture_motion import FIELDS,Trial,run


def case(task):
    trial,mag,gains,projection,enclosure=task
    row,_=run(Trial(*trial),magnetic_case=mag,gains=gains,handoff_gap=.15,
              stowed_projection_mm=projection,tip_enclosure=enclosure)
    return row


def main(rotor,output,workers,enclosure_path=None):
    inputs=output/"Loads/cad_inputs.json"
    source=json.loads(inputs.read_bytes())["lift_rotor"]
    if hashlib.sha256(rotor.read_bytes()).hexdigest()!=source["sha256"]:
        raise ValueError("Different rotor in the package inventory")
    packing=output/"package_occupancy.csv"
    with packing.open() as stream:
        row=next(r for r in csv.DictReader(stream) if r["part"]=="lift_rotor")
    # The stowed solid has planar pin tips. The measured vertex extremum
    # is the top seating plane of the native tip extrusion.
    tip=float(row["zmax_pitch_mm"])-53.56
    # Same individual axial placement allowance used in the head tolerance stack.
    allowance=.008
    projection=max(0.,tip+allowance)
    enclosure=None
    if enclosure_path:
        enclosure=json.loads(enclosure_path.read_bytes())
        if (enclosure["inputs"][rotor.name]!=source["sha256"] or
                enclosure["inputs"][inputs.name]!=hashlib.sha256(inputs.read_bytes()).hexdigest() or
                enclosure["axial_mount_allowance_each_mm"]!=allowance):
            raise ValueError("The tip enclosure belongs to another rotor or candidate")
    trials=list(product((.55,1.,1.5),(.15,.35),(-1.,1.),(-5.,5.),(0.,30.)))
    controls=[(3.,.35,1.,5.,0.),(1.,0.,0.,60.,0.)]
    corners=list(product((.90,1.10),(.95,1.05),(.85,1.15)))
    tasks=[(trial,mag,gains,projection,enclosure) for trial in trials+controls for mag in FIELDS for gains in corners]
    output.mkdir(parents=True,exist_ok=True)
    rows=[]
    with ProcessPoolExecutor(max_workers=workers) as pool,(output/"pilot_handoff.csv").open("w",newline="") as f:
        for row in pool.map(case,tasks,chunksize=4):
            if not rows:
                w=csv.DictWriter(f,fieldnames=row)
                w.writeheader()
            rows.append(row);w.writerow(row)
            if len(rows)%32==0:f.flush()
    envelope=rows[:len(trials)*len(corners)*len(FIELDS)]
    paths=[rotor,inputs,packing,Path(__file__),Path(__file__).with_name("capture_motion.py"),Path(__file__).with_name("magnets.py")]
    if enclosure_path:
        paths.extend([enclosure_path,Path(__file__).with_name("stowed_clearance.py")])
    report=dict(inputs={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths},
                nominal_projection_mm=tip,individual_axial_allowance_mm=allowance,
                initial_gap_mm=[.55,1.,1.5],lateral_mm=[.15,.35],tilt_deg=[-1.,1.],roll_deg=[-5.,5.],
                field_gain_cases=corners,scope="Controlled quasi-static magnetic approach to 0.15 mm guide handoff",
                tested=len(envelope),handoffs=sum(r["status"]=="pilot_handoff" for r in envelope),
                worst_mismatch_mm=max(r["pin_mismatch_mm"] for r in envelope),
                min_clearance_mm=min(r["minimum_approach_clearance_mm"] for r in envelope),
                controls={s:sum(r["status"]==s for r in rows[len(envelope):]) for s in sorted({r["status"] for r in rows[len(envelope):]})})
    (output/"pilot_handoff.json").write_text(json.dumps(report,indent=2))
    print(report,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--rotor",required=True,type=Path)
    p.add_argument("--output",required=True,type=Path)
    p.add_argument("--workers",type=int,default=2)
    p.add_argument("--enclosure",type=Path,help="Bounds of all three projecting hooks and all stowed parts")
    a=p.parse_args()
    main(a.rotor,a.output,a.workers,a.enclosure)
