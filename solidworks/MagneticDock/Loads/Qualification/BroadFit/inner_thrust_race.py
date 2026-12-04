"""Machine a matched inner thrust race on the rotor and its own stationary hub."""
import argparse
import hashlib
import json
from pathlib import Path

from OCP.BRepCheck import BRepCheck_Analyzer
from rim_fusion import one_solid
from root_transition import h
from wing_thrust_relief import volume


def finish(source, target, tool, remove):
    stock = h.read_servo(source)[0]
    finished = one_solid(h.combine(stock, tool, cut=remove))
    if not BRepCheck_Analyzer(finished).IsValid():
        raise ValueError(f"Invalid race on {source}")
    change = volume(finished) - volume(stock)
    if not .003 < (-change if remove else change) < 1.0:
        raise ValueError(f"Unexpected signed material change on {source}: {change}")
    target.parent.mkdir(exist_ok=True, parents=True)
    h.write_step(target, [finished])
    return dict(volume_change_mm3=change, stock_sha256=digest(source), result_sha256=digest(target))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build(parent, output):
    loads = Path(__file__).resolve().parents[2]
    config = json.loads(parent.read_bytes())
    rotor = (loads / config["rotor"]).parent
    receiver = (loads / config["cap"]).parent
    # The stationary track includes radial float in either direction. In the
    # locked position the moving ring is 0.001 mm below the stationary face.
    inner, outer = 3.755, 3.875
    tool_inner, tool_outer = 3.705, 3.925
    top, ceiling = 52.135, 52.966
    race = h.ring(inner, outer, 52.020, top)
    groove = h.ring(tool_inner, tool_outer, 52.700, ceiling)
    parts = {}
    for name in ("nominal.step", "mesh_limit.step", "loaded_cam_rib_blank.step"):
        parts[name] = finish(rotor / name, output / name, race, False)
    for name in ("receiver_plate.step", "Blank/receiver_plate.step"):
        parts[name] = finish(receiver / name, output / name, groove, True)
    config.update(rotor=(output / "mesh_limit.step").resolve().relative_to(loads).as_posix(),
                  cap=(output / "receiver_plate.step").resolve().relative_to(loads).as_posix())
    config["inner_thrust_race"] = dict(rotor_radii_mm=[inner, outer], receiver_radii_mm=[tool_inner, tool_outer],
                                       rotor_top_mm=top, receiver_ceiling_mm=ceiling, parts=parts,
                                       parent_sha256=digest(parent), script_sha256=digest(Path(__file__)))
    (output / "model.json").write_text(json.dumps(config, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("parent", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    build(args.parent, args.output)
