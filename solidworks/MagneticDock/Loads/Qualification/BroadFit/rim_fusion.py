"""Increase the rim fusion width inward in the existing backing metal."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

from root_transition import BRepAlgoAPI_Common, h


def one_solid(shape):
    solids = h.TopExp_Explorer(shape, h.TopAbs_SOLID)
    if not solids.More():
        raise ValueError("Empty backing or fusion root")
    solid = solids.Current()
    solids.Next()
    if solids.More() or not h.BRepCheck_Analyzer(solid).IsValid():
        raise ValueError("Expected one closed, valid solid")
    return solid


def build(model, output, inner):
    loads = Path(__file__).resolve().parents[2]
    config = json.loads(model.read_bytes())
    original = loads/config["back"]
    original_root = next(original.parent.glob("*rim_laser_weld.step"))
    old_inner, outer = config["weld_radii_mm"]
    if not 0 < inner < old_inner:
        raise ValueError("New fusion root must extend inboard")
    band = h.ring(inner, old_inner, 52.70, 52.85)
    added = h.metrics(band)[0]
    root = h.read_servo(original_root)[0]
    if abs(h.metrics(root)[0]-h.metrics(h.ring(old_inner,outer,52.70,52.85))[0]) > 1e-6:
        raise ValueError("Source rim differs from the assumed annular root")
    new_root = one_solid(h.combine(root, band))
    output.mkdir(exist_ok=True, parents=True)
    rim_path = output/"revised_rim_laser_weld.step"
    h.write_step(rim_path, [new_root])
    config["weld_radii_mm"] = [inner, outer]
    config["rim_laser_weld"] = rim_path.relative_to(loads).as_posix()
    inputs = [model, original_root, Path(__file__)]
    for key, source in (("back", original), ("nominal_back", original.parent/"broadfit26_back_body.step")):
        body = h.read_servo(source)[0]
        filled = h.metrics(BRepAlgoAPI_Common(body,band).Shape())[0]
        if abs(filled-added) > 1e-6:
            raise ValueError("Proposed weld root crosses a void in "+source.name)
        new_body = one_solid(h.combine(body, band, cut=True))
        balance = h.metrics(new_body)[0]+h.metrics(new_root)[0]-h.metrics(body)[0]-h.metrics(root)[0]
        if abs(balance)>1e-5:
            raise ValueError("Backing and fusion-root volumes failed to balance")
        target = output/source.name
        h.write_step(target,[new_body])
        config[key] = target.relative_to(loads).as_posix()
        inputs.append(source)
    plugs = sorted(original.parent.glob("*hub_plug_weld_*.step"))
    if len(plugs)!=6:
        raise ValueError("Expected six unchanged hub plugs")
    for plug in plugs:
        shutil.copyfile(plug, output/plug.name)
    config["additional_fused_parent_volume_mm3"] = added
    config["rim_input_sha256"] = {str(p.name):hashlib.sha256(p.read_bytes()).hexdigest() for p in [*inputs,*plugs]}
    (output/"model.json").write_text(json.dumps(config,indent=2))


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model",type=Path)
    parser.add_argument("output",type=Path)
    parser.add_argument("--inner",type=float,required=True)
    args=parser.parse_args()
    build(args.model.resolve(),args.output.resolve(),args.inner)
