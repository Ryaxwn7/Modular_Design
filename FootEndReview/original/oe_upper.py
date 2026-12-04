"""Machine a slotted upper inside the original cylinder and check the installed proximal assembly."""
import hashlib
import json
import math
import sys

import fcl
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer

from oe_foot import OUT, ID, cad, facet_points, write_rows
from oe_fold import hull_mesh, move, distance, rot


def make_upper():
    # Upper-local Z=0 at Yaw, Z=20.60 at the Pitch trunnion. All values in mm.
    stock = cad.tube((0, 0, 0), (0, 0, 1), 10., 20.60)
    part = cad.cut(stock, cad.box(-11., -8.20, 3., 22., 10.75, 19.))
    # Open journals, followed by two cap-screw pilot holes in the broad cheek.
    part = cad.cut(part, cad.tube((0, -11., 20.60), (0, 1, 0), 2.52, 22.))
    for x in (-4.60, 4.60):
        part = cad.cut(part, cad.tube((x, 5., 15.40), (0, 0, 1), .625, 5.30))
    for x in (-4.80, 4.80):
        part = cad.cut(part, cad.tube((x, -2.80, -.10), (0, 0, 1), 1.10, 3.30))
    path = OUT / "oe_upper_clearance.step"
    cad.write(path, part)
    part = cad.read(path)
    assert len(cad.solids(part)) == 1 and cad.BRepCheck_Analyzer(part).IsValid()
    BRepMesh_IncrementalMesh(part, .015, False, .08, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    assert writer.Write(part, str(OUT / "oe_upper_clearance.stl"))
    return part, path


def check_upper(upper, path, retained=False):
    origin = np.array([0., 0., 20.60])
    if retained:
        from oe_keepers import ring_keepouts
        files = [OUT / k for k in ("oe_foot.step", "oe_square_clevis.step", "oe_retained_pins.step")]
        installed = cad.group([*(cad.read(p) for p in files), *ring_keepouts()])
    else:
        files = [OUT / "oe_foot_with_clevis.step"]
        installed = cad.read(files[0])
    suffix = "_retained" if retained else ""
    prox = []
    z_split = 31.
    clip = cad.box(-21., -21., -6., 42., 42., z_split + 6.)
    for body in cad.solids(installed):
        limits = cad.bounds(body)
        if limits[2] >= z_split:
            continue
        if limits[5] > z_split:
            common = cad.BRepAlgoAPI_Common(body, clip)
            assert common.IsDone()
            body = common.Shape()
        if cad.solids(body):
            prox.append(body)
    proximal = cad.group(prox)
    limits = cad.bounds(proximal)
    # Y is invariant throughout Pitch. The cylindrical stock above the pocket floor
    # exists only in the left and right cheeks. Every distal point stays beyond radius 31.
    flank_gap = min(limits[1] + 8.20, 2.55 - limits[4])
    distal_gap = z_split - math.hypot(10., 20.60)
    cloud = facet_points(proximal)
    radius = np.linalg.norm(cloud, axis=1).max() + .003
    hull = fcl.CollisionObject(hull_mesh(cloud))
    floor = fcl.CollisionObject(fcl.Cylinder(10., 3.))
    move(floor, ID, np.array([0., 0., 1.50]))
    floor_rows = []
    for q in range(-121, 122):
        move(hull, rot(0, q), origin)
        floor_rows.append((distance(hull, floor), q))
    floor_gap, floor_q = min(floor_rows)
    # One-degree sweep through +/-121 includes +/-0.5 degree tracking error at the stops.
    floor_bound = floor_gap - 2 * radius * math.sin(math.radians(.5) / 2) - .006
    geometric = min(flank_gap, distal_gap, floor_bound)
    allowance = .20
    assert geometric > allowance
    exact = []
    for q in (-120, -104, -100, -90, 0, 90, 100, 104, 120):
        # Distal bodies cannot set the nearest pair because their proved gap exceeds
        # these distances. The reloaded solid/trimmed solid B-reps give the witness.
        shape = cad.pose(proximal, rot(0, q), origin)
        witness = BRepExtrema_DistShapeShape(upper, shape)
        assert witness.IsDone()
        gap = witness.Value()
        assert geometric - 1e-6 <= gap < distal_gap
        exact.append(dict(pitch_deg=q, upper_to_actual_foot_clevis_pins_mm=gap))
    write_rows("upper_installed_gap" + suffix + ".csv", exact)
    proof = dict(upper_step_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                 checked_step_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
                 stock_upper_radius_mm=10., upper_height_mm=20.60,
                 finish_volume_mm3=cad.metrics(upper)[0], proximal_y_range_mm=limits[[1, 4]].tolist(),
                 flank_lower_mm=flank_gap, distal_lower_mm=distal_gap, proximal_radius_mm=radius,
                 floor_sample_min_mm=floor_gap, floor_min_pitch_deg=floor_q,
                 floor_continuous_lower_mm=floor_bound, lower_all_pitch_mm=geometric,
                 lower_with_assembly_budget_mm=geometric - allowance, budget_mm=allowance)
    (OUT / ("upper_installed" + suffix + ".json")).write_text(json.dumps(proof, indent=2))


if __name__ == "__main__":
    if "--retained" in sys.argv:
        source = OUT / "oe_upper_clearance.step"
        check_upper(cad.read(source), source, retained=True)
    else:
        check_upper(*make_upper())
