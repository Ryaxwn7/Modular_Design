"""Certify the rigid stowed foot envelope and a conservative cover of the chassis."""

import csv
import hashlib
import json
from itertools import product

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.Bnd import Bnd_OBB
from OCP.TopAbs import TopAbs_FACE, TopAbs_OUT, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.gp import gp_Pnt

from build_heads import HERE, block, combine, cylinder
from check_continuous import HeadSweep, part
from check_stroke import bounds
from examples.mechanical_cad_screen import projected_gap


def stowed_cover(sweep, physical_pairs, candidate=None, top=53.565):
    # Limits are in each leg's local Pitch frame. The cover moves with Pitch.
    # A component may use it only after exact subtraction leaves no solid.
    disk = cylinder((0., 0., 48.40), (0., 0., 1.), 6.855, top-48.40)
    socket = block(np.array([-2., -3.25, 47.7725]), np.array([2.605, 2.605, 3.7775]))
    cover = combine(disk, socket)
    paths = {}
    for manifest in (HERE / "geometry.csv", HERE.parent / "Drive/drive.csv", HERE.parent / "Electronics/electronics.csv"):
        for row in csv.DictReader(manifest.open(encoding="utf-8-sig")):
            paths[row["part"]] = manifest.parent / "Parts" / (row["part"] + ".step")
    if candidate:
        paths.update({n:HERE.parent/item["path"] for n,item in candidate.items()})
    membership = {}
    unchanged = {}
    parts = []
    mapping = {}
    covers = {}
    for i, p in enumerate(sweep.parts):
        name = p.name
        if name in paths and name not in membership:
            cut = BRepAlgoAPI_Cut(p.shape, cover)
            if not cut.IsDone():
                raise ValueError("Foot envelope difference failed for " + name)
            membership[name] = not TopExp_Explorer(cut.Shape(), TopAbs_SOLID).More()
            if not membership[name]:
                unchanged[name] = hashlib.sha256(paths[name].read_bytes()).hexdigest()
        if membership.get(name, False):
            if p.leg not in covers:
                covers[p.leg] = len(parts)
                parts.append(part("stowed_head_cover", p.leg, p.frame, cover))
            position = covers[p.leg]
            if parts[position].frame != p.frame:
                raise ValueError("Parts of one enclosure must move rigidly together")
        else:
            position = len(parts)
            parts.append(p)
        mapping[i] = position
    pairs = sorted({tuple(sorted((mapping[a], mapping[b]))) for a, b in physical_pairs})
    if any(a == b for a, b in pairs):
        raise ValueError("A fold check erroneously included parts inside a common rigid cover")
    def label(i):
        p = parts[i]
        return (p.name, p.leg, p.frame)
    # Labels make this independent of manifest ordering and the number of
    # internal solids. The source STEP is still rechecked on every invocation.
    scope = sorted(tuple(sorted((label(a), label(b)))) for a, b in pairs)
    signature = hashlib.sha256(json.dumps((unchanged, scope,top), sort_keys=True).encode()).hexdigest()
    return HeadSweep(sweep.model, parts, sweep.margin), pairs, {
        "covered_parts": sorted(k for k, inside in membership.items() if inside),
        "uncovered_part_sha256": unchanged, "pair_scope_sha256": signature,
        "pair_count": len(pairs), "physical_pair_count": len(physical_pairs),"cover_top_pitch_mm":top,
    }


def chassis_cells(sweep):
    solid = sweep.parts[sweep.chassis_id].shape
    lo, hi = bounds(solid)
    # Exact face extents enclose every boundary point. A cell that touches no
    # such box cannot change inside/outside classification anywhere in it.
    faces = TopExp_Explorer(solid, TopAbs_FACE)
    centers, axes, half = [], [], []
    while faces.More():
        obb = Bnd_OBB()
        BRepBndLib.AddOBB_s(faces.Current(), obb, False, False, True)
        centers.append(obb.Center().Coord())
        axes.append(np.array([getattr(obb, k + "Direction")().Coord() for k in "XYZ"]).T)
        half.append(np.array([getattr(obb, k + "HSize")() for k in "XYZ"]) + .001)
        faces.Next()
    centers, axes, half = map(np.asarray, (centers, axes, half))
    classifier = BRepClass3d_SolidClassifier(solid)
    pitch = 8.
    start = np.floor((lo-.002)/pitch)*pitch
    count = np.ceil((hi+.002-start)/pitch).astype(int)
    retained = np.zeros(count, dtype=bool)
    for key in product(*(range(n) for n in count)):
        center = start + (np.array(key)+.5)*pitch
        separated = projected_gap(center, np.eye(3), np.full(3, pitch/2+.001), centers, axes, half)
        if separated.min() <= .001:
            retained[key] = True
        else:
            classifier.Perform(gp_Pnt(*center), 1e-6)
            retained[key] = classifier.State() != TopAbs_OUT
    # A union of contiguous rectangular cells is exactly one box.
    boxes = []
    while retained.any():
        origin = np.argwhere(retained)[0]
        end = origin+1
        for axis in range(3):
            while end[axis] < count[axis]:
                test = end.copy()
                test[axis] += 1
                region = tuple(slice(i,j) for i,j in zip(origin,test,strict=True))
                if not retained[region].all():
                    break
                end = test
        retained[tuple(slice(i,j) for i,j in zip(origin,end,strict=True))] = False
        boxes.append([start+origin*pitch, start+end*pitch])
    limits = np.array(boxes)
    sweep.chassis_boxes = boxes
    sweep.chassis_centers = limits.mean(axis=1)
    sweep.chassis_axes = np.repeat(np.eye(3)[None],len(boxes),axis=0)
    sweep.chassis_half = (limits[:,1]-limits[:,0])/2+.001
    return {"method": "padded face enclosures and exact inside/outside classification", "boxes":len(boxes),"pitch_mm":pitch}
