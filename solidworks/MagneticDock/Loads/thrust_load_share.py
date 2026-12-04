"""Report inner-hub versus outer-wing thrust transfer for each solved surface form."""
import argparse
import csv
import json
import math
from pathlib import Path


def summarize(joint,output):
    rows=[]
    for folder in [joint,*sorted((joint/"Form").iterdir())]:
        state=json.loads((folder/"own_housing.json").read_bytes())
        with (folder/"engaged_thrust_seats.csv").open() as stream:
            seats=[r for r in csv.DictReader(stream) if float(r["normal_sign"])>0]
        inner=middle=outer=0.
        for x in seats:
            r=math.hypot(float(x["x_mm"]),float(x["y_mm"]))
            f=float(x["reaction_N"])
            if r<4.1: inner+=f
            elif r>5.4: outer+=f
            else: middle+=f
        total=inner+middle+outer
        if abs(total-state["upper_thrust_N"])>1e-6:
            raise ValueError("Quadrature totals differ from the housing reaction")
        peak=state["receiver"]
        rows.append(dict(profile=state["profile"],r_below_4p1_N=inner,r_4p1_to_5p4_N=middle,r_above_5p4_N=outer,
                         inner_fraction=inner/total,contact_peak_MPa=max(float(s["pressure_MPa"]) for s in seats),
                         own_cap_MPa=peak["peak_MPa"],hotspot_radius_mm=math.hypot(*peak["point_mm"][:2]),
                         hotspot_z_mm=peak["point_mm"][2]))
    if len(rows)!=9 or len({r["profile"] for r in rows})!=9:
        raise ValueError("Expected all nine distinct form profiles")
    with output.open("w",newline="") as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0])
        writer.writeheader();writer.writerows(rows)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("joint",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    summarize(a.joint,a.output)
