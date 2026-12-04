"""Map material space above the active hook against the actual stowed peer along the docking stroke."""
import argparse
import csv
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path

import numpy as np
from OCP.IntCurvesFace import IntCurvesFace_ShapeIntersector
from OCP.gp import gp_Dir, gp_Lin, gp_Pnt

import check_stroke as stroke
from build_heads import FACE, HERE, read_servo


def sliced_part(path):
    body = read_servo(path)[0]
    query = IntCurvesFace_ShapeIntersector()
    query.Load(body, 1e-7)
    return query, stroke.bounds(body), path


def main(study):
    inventory = json.loads((study/"Loads/cad_inputs.json").read_bytes())
    seated = json.loads((study/"SeatedPair/full_head_check.json").read_bytes())
    peer = {}
    for manifest in (HERE/"geometry.csv", stroke.drive_manifest(inventory), HERE.parent/"Electronics/electronics.csv"):
        with manifest.open(encoding="utf-8-sig") as f:
            for row in csv.DictReader(f):
                if not stroke.active(row["group"], 0):
                    continue
                name = row["part"]
                path = manifest.parent/"Parts"/(name+".step")
                if name in inventory:
                    path = HERE.parent/inventory[name]["path"]
                    if hashlib.sha256(path.read_bytes()).hexdigest()!=inventory[name]["sha256"]:
                        raise ValueError("Candidate geometry changed: "+name)
                query, bounds, path = sliced_part(path)
                # The active top never enters more than 1.1 mm below the peer face.
                if bounds[1,2] > FACE-1.1 and bounds[0,2] < FACE+1.1:
                    peer[name] = query, bounds, path

    def heights(query, x, y):
        query.Perform(gp_Lin(gp_Pnt(x,y,FACE),gp_Dir(0,0,1)), -1.1, 1.1)
        return [query.Pnt(i).Z()-FACE for i in range(1,query.NbPnt()+1)]

    @lru_cache(maxsize=None)
    def peer_surfaces(x, y):
        found = []
        for name,(query, box, _) in peer.items():
            if np.all(box[0,:2]-1e-7 <= (x,y)) and np.all((x,y) <= box[1,:2]+1e-7):
                found.extend((z,name) for z in heights(query,x,y))
        return sorted(found,reverse=True)

    gap = seated["loaded_seating"]["face_gap_mm"]
    poses = stroke.stroke_states([],guided=True)+stroke.stroke_states(list(range(-45,57))+[56])
    poses += stroke.stroke_states([],loaded=True,seated_gap=gap)
    result = []
    for r in np.round(np.arange(5.40,5.841,.02),3):
        for theta in range(-12,13,2):
            h = heights(peer["lift_rotor"][0], r*math.cos(math.radians(theta)),r*math.sin(math.radians(theta)))
            if not h or max(h)<0.:
                continue
            top = max(h)
            best = None
            # All three opposing clock positions and all three hook sites produce
            # these same three distinct azimuths in the stowed peer frame.
            for clock in (60.,180.,300.):
                for drive, lift, turn, separation in poses:
                    a = math.radians(clock-theta-turn)
                    x,y = round(r*math.cos(a),8),round(r*math.sin(a),8)
                    z0 = separation-lift-top
                    if z0 < -1.1:
                        raise ValueError("Hook origin exceeds the sampled peer depth")
                    room, obstacle = z0+1.1, "depth_limit"
                    for z,obstacle in peer_surfaces(x,y):
                        if z<=z0+1e-7:
                            room=z0-z
                            break
                    else:
                        obstacle="depth_limit"
                    if best is None or room<best[0]:
                        best=(room,obstacle,clock,drive,lift,turn,separation)
            if best:
                result.append([r,theta,top,*best])
    with (study/"hook_top_clearance.csv").open("w",newline="") as f:
        w=csv.writer(f)
        w.writerow("radius_mm theta_deg top_above_face_mm available_mm peer_part peer_clock_deg drive_deg lift_mm turn_deg face_gap_mm".split())
        w.writerows(result)
    if not result:
        raise ValueError("No hook tips sampled")


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("study",type=Path)
    main(parser.parse_args().study)
