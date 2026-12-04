"""Take the lap-joint weld out to the backing OD, with a separate minimum-fusion model."""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

from rim_fusion import BRepAlgoAPI_Common, h, one_solid


def build(model, out, nominal_outer, minimum_outer):
    loads = Path(__file__).resolve().parents[2]
    cfg = json.loads(model.read_bytes())
    inner, prior_outer = cfg["weld_radii_mm"]
    if not prior_outer < minimum_outer <= nominal_outer:
        raise ValueError("Both fusion radius bounds must extend past the current weld")
    old_rim = loads/cfg["rim_laser_weld"]
    cap_path = loads/cfg["cap"]
    cap = h.read_servo(cap_path)[0]
    root = h.read_servo(old_rim)[0]
    if abs(h.metrics(root)[0]-h.metrics(h.ring(inner, prior_outer, 52.70, 52.85))[0]) > 1e-6:
        raise ValueError("The original seam is not the expected annulus")
    records = {}
    files = [model, old_rim, cap_path, Path(__file__)]
    sources = {key: loads/cfg[key] for key in ("back", "nominal_back")}
    for key, radius, directory in (("back", minimum_outer, out/"Limit"), ("nominal_back", nominal_outer, out/"Nominal")):
        source = sources[key]
        files.append(source)
        directory.mkdir(parents=True, exist_ok=True)
        stock = h.read_servo(source)[0]
        band = h.ring(prior_outer, radius, 52.70, 52.85)
        contact = h.ring(prior_outer, radius, 52.85, 52.852)
        for material, region in ((stock, band), (cap, contact)):
            if abs(h.metrics(BRepAlgoAPI_Common(material, region).Shape())[0]-h.metrics(region)[0]) > 1e-6:
                raise ValueError("The added seam crosses a void or runs past the edge of the mating plate")
        rear = one_solid(h.combine(stock, band, cut=True))
        weld = one_solid(h.combine(root, band))
        added = h.metrics(band)[0]
        if abs(h.metrics(stock)[0]-h.metrics(rear)[0]-added) > 1e-5 or abs(
                h.metrics(weld)[0]-h.metrics(root)[0]-added) > 1e-5:
            raise ValueError("Parent stock and fused metal must conserve their combined volume")
        rear_path, rim_path = directory/source.name, directory/"revised_rim_laser_weld.step"
        h.write_step(rear_path, [rear])
        h.write_step(rim_path, [weld])
        cfg[key] = rear_path.resolve().relative_to(loads).as_posix()
        if key == "nominal_back":
            cfg["rim_laser_weld"] = rim_path.resolve().relative_to(loads).as_posix()
        else:
            plugs = sorted(source.parent.glob("*hub_plug_weld_*.step"))
            if len(plugs) != 6:
                raise ValueError("The six physical hub welds are required")
            for plug in plugs:
                shutil.copyfile(plug, directory/plug.name)
            files.extend(plugs)
        records[key] = dict(outer_radius_mm=radius, additional_fused_stock_mm3=added)
    cfg["weld_radii_mm"] = [inner, minimum_outer]
    cfg["perimeter_seam"] = dict(inner_radius_mm=inner, original_outer_radius_mm=prior_outer,
                                 models=records, input_sha256={
                                     str(p.resolve().relative_to(loads)): hashlib.sha256(p.read_bytes()).hexdigest()
                                     for p in files})
    (out/"model.json").write_text(json.dumps(cfg, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--nominal-outer", type=float, default=6.80)
    parser.add_argument("--minimum-outer", type=float, default=6.74)
    args = parser.parse_args()
    build(args.model, args.output, args.nominal_outer, args.minimum_outer)
