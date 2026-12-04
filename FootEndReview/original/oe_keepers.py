"""Production pin set and installed envelope for the DIN 6799 size 1.9 E rings."""
import json
import math
import numpy as np
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer

from oe_foot import OUT, ID, cad


def clip(z):
    # Simplified three-lug installed outline within the maker's stated clearance.
    mid = np.array([-2., .67, float(z)])
    y = (0, 1, 0)
    ring = cad.cut(cad.tube(mid, y, 2.20, .50), cad.tube(mid - [0,.01,0], y, 1.58, .52))
    for degrees in (60, 180, 300):
        a = math.radians(degrees)
        offset = [1.53*math.cos(a), 0, 1.53*math.sin(a)]
        ring = cad.fusion(ring, cad.tube(mid+offset, y, .61, .50))
    ring = cad.cut(ring, cad.tube(mid-[0,.01,0], y, .95, .52))
    return cad.cut(ring, cad.box(-2., .66, z-.80, 3., .52, 1.60))


def pin_at(z):
    direction = (0, 1, 0)
    body = cad.tube((-2., -6.90, z), direction, 1.345, 9.15)
    body = cad.fusion(body, cad.tube((-2., -7.49, z), direction, 1.90, .59))
    groove = cad.cut(cad.tube((-2., .64, z), direction, 1.36, .56),
                     cad.tube((-2., .63, z), direction, .935, .58))
    return cad.cut(body, groove)


def print_stl(path, body):
    # Orient the negative-Y face (screw head or outer fork cheek) on the slicer bed.
    r = np.array([[1.,0.,0.],[0.,0.,-1.],[0.,1.,0.]])
    shape = cad.pose(body, r, np.zeros(3))
    shape = cad.pose(shape, ID, -cad.bounds(shape)[:3])
    BRepMesh_IncrementalMesh(shape, .010, False, .060, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    assert writer.Write(shape, str(path))


def ring_keepouts():
    # Use a full circle out to the installed maximum 4.8 mm diameter, allowing the
    # purchased ring any clocking, anywhere between the two actual groove shoulders.
    return [cad.tube((-2., .64, z), (0,1,0), 2.40, .56) for z in (14., 22.)]


def main():
    pins = [pin_at(z) for z in (14.,22.)]
    rings = [clip(z) for z in (14.,22.)]
    fork = cad.read(OUT / "oe_square_clevis.step")
    lug = cad.read(OUT / "oe_head_spine.step")
    parts = [*pins,*rings,fork,lug]
    overlaps = []
    for i, a in enumerate(parts):
        for b in parts[i+1:]:
            common = cad.BRepAlgoAPI_Common(a,b)
            assert common.IsDone()
            overlaps.append(abs(cad.metrics(common.Shape())[0]))
    assert max(overlaps)<1.e-6
    path = OUT / "oe_retained_pins.step"
    cad.write(path, cad.group(pins+rings))
    reread = cad.read(path)
    assert len(cad.solids(reread))==4 and cad.BRepCheck_Analyzer(reread).IsValid()
    print_stl(OUT / "oe_square_clevis.stl", fork)
    print_stl(OUT / "oe_production_pin.stl", pins[0])
    # The clip is snapped on radially before the completed fork is placed in its
    # bearing seats. The far cheek ends below its insertion plane.
    (OUT / "retained_pins.json").write_text(json.dumps(dict(
        purchasing_code="Rotor Clip DE-1.9ST PD", source="https://www.rotorclip.com/product/de-1-9/",
        catalogue="https://www.rotorclip.com/wp-content/uploads/2023/06/de.pdf", pin_shank_mm=2.69,
        groove_diameter_mm=1.87, groove_width_mm=.56, pin_end_margin_mm=1.05,
        groove_y_interval_mm=[.64,1.20], cheek_y_max_mm=.60, ring_swing_diameter_mm=4.80,
        pin_y_limits_mm=[-7.49,2.25], pin_pair_volume_mm3=sum(cad.metrics(p)[0] for p in pins),
        nominal_model_pair_max_common_mm3=max(overlaps), nominal_model_pair_count=len(overlaps),
        ring_geometry="three-lug representation; use purchased manufacturer's part, reviewed in a full circular installed envelope"
    ), indent=2))


if __name__ == "__main__":
    main()
