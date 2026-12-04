"""Open the radial wall of the six entry windows inside their existing corner reliefs."""
import argparse
import json
from pathlib import Path

from root_transition import h


def build(model,output,radius):
    cfg=json.loads(model.read_bytes())
    loads=Path(__file__).resolve().parents[2]
    source=h.read_servo(loads/cfg["cap"])[0]
    cap=source
    for angle in range(0,360,60):
        # At +/-13.4 degrees the old R0.160 mm relief already extends beyond
        # the new radial wall. Keep the intervening load-bearing lips intact.
        cap=h.combine(cap,h.sector(5.78,radius,52.985,53.61,angle-13.4,angle+13.4),cut=True)
    solids=h.TopExp_Explorer(cap,h.TopAbs_SOLID)
    body=solids.Current();solids.Next()
    loss=h.metrics(source)[0]-h.metrics(body)[0]
    if solids.More() or loss<=0 or not h.BRepCheck_Analyzer(body).IsValid():
        raise ValueError("Invalid receiver entry cut")
    output.mkdir(parents=True,exist_ok=True)
    target=output/"receiver_plate.step"
    h.write_step(target,[body])
    cfg.update(cap=target.resolve().relative_to(loads).as_posix(),
               entry_radius_mm=radius,entry_floor_mm=52.985,entry_removed_mm3=loss)
    (output/"model.json").write_text(json.dumps(cfg,indent=2))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("model",type=Path);p.add_argument("output",type=Path)
    p.add_argument("--radius",type=float,default=5.948)
    a=p.parse_args();build(a.model,a.output,a.radius)
