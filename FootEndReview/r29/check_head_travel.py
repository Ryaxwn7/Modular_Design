"""Check head internal motion stays beyond the new R29 pin socket in all nine states."""
import csv
import json
import sys

from build import OUT, OE, OFFSET, cad

sys.path.insert(0,str(OE))
from oe_foot import inventory, PROOF, state_geometry


def main():
    source=inventory();parts=set(json.loads((OE/"summary.json").read_bytes())["part_count"])
    inspected={k:v for k,v in source.items() if (k in parts or v[1] in {"spring_out","detent_flex"}) and k!="back_body"}
    baseline=json.loads((PROOF/"SeatedPair/full_head_check.json").read_bytes())
    with (OUT/"head_travel.csv").open("w",newline="") as f:
        w=csv.writer(f);w.writerow(["head_state","inspected_non_spine_parts","minimum_axial_gap_to_fork_end_mm","limiting_part"])
        for row in baseline["states"]:
            placed=state_geometry(inspected,row,baseline["gear_ratios"])
            min_z,name=min((cad.bounds(s)[2],k) for k,s in placed.items());gap=min_z+OFFSET[2]-55.65
            assert gap>8.,(row["state"],name,gap)
            w.writerow([row["state"],len(placed),gap,name])


if __name__=="__main__":main()
