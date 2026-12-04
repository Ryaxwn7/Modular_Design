"""Build the R29 fork with a two-pin socket for the unchanged OE docking head (mm)."""
import csv
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
sys.path.insert(0, str(OUT.parent / "cad"))
import design as cad

R29 = ROOT / "R29_N20"
OE = OUT.parent / "original"
PIVOT = np.array([0., 0., 20.60])
OFFSET = np.array([0., 0., 29.65])
IDENTITY = np.eye(3)


def translated(s, offset):
    return cad.pose(s, IDENTITY, offset)


def digest(p):
    return hashlib.sha256(p.read_bytes()).hexdigest()


def write_json(name, obj):
    (OUT / name).write_text(json.dumps(obj, indent=2) + "\n", encoding="utf-8")


def fork(old):
    # Bridge on both sides of the old 4.10 square stem socket. Existing shaft ears stay native.
    floor = cad.box(-7.,-6.90,36.9,10.,7.5,.65)
    # Fill the blind square pocket under the new floor to avoid trapping print powder.
    floor = cad.fusion(floor,cad.box(-4.06,-5.31,36.03,4.12,4.12,.90))
    for lo, hi in [(-6.90,-5.43),(-1.07,.60)]:
        floor = cad.fusion(floor, cad.box(-7.,lo,37.50,10.,hi-lo,18.15))
    for z in (43.65,51.65):
        floor = cad.cut(floor, cad.tube((-2.,-7.0,z),(0,1,0),1.375,7.8))
    return cad.fusion(old, floor), floor


def export_stl(body):
    # Place the planar negative Y cheek/ear side down for a reproducible slicer import.
    orientation = np.array([[1,0,0],[0,0,1],[0,-1,0]])
    body = cad.pose(body, orientation, np.zeros(3))
    body = translated(body, -cad.bounds(body)[:3])
    BRepMesh_IncrementalMesh(body,.012,False,.07,True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    assert writer.Write(body,str(OUT/"r29_oe_fork.stl"))


def mass(fork_part, original, pins):
    catalog = ROOT/"solidworks/MagneticDock/Loads/Qualification/BroadFit/RT28AU/Proof/Loads/head_mass.csv"
    items = {r["part"]:r for r in csv.DictReader(catalog.open(encoding="utf-8-sig"))}
    selected = json.loads((OE/"summary.json").read_bytes())["part_count"]
    ledger = []
    def add(name, weight, xyz):
        ledger.append((name, float(weight), np.array(xyz)))
    for name in selected:
        if name == "motor_output_shaft":
            # The bought motor mass in the source ledger includes its output shaft.
            continue
        if name == "back_body":
            v, pos = cad.metrics(cad.read(OE/"oe_head_spine.step"))
            add(name, v*.00443, np.array(pos)+OFFSET)
        else:
            r=items[name]
            pos=[float(r["com_x_mm"]),float(r["com_y_mm"]),53.56+float(r["com_z_face_mm"])]
            add(name,float(r["mass_g"]),np.array(pos)+OFFSET)
    for i,p in enumerate(pins):
        v,pos=cad.metrics(p)
        add("steel_pin_or_retainer_"+str(i+1),v*.00785,pos)
    fork_volume,pos=cad.metrics(fork_part)
    add("R29_OE_PA12_fork",fork_volume*.00103,pos)
    weight=sum(m for _,m,_ in ledger)
    com=sum(m*xyz for _,m,xyz in ledger)/weight
    with (OUT/"moving_parts_mass.csv").open("w",newline="",encoding="utf-8") as f:
        w=csv.writer(f);w.writerow(["part","mass_g","com_x_pitch_mm","com_y_pitch_mm","com_z_pitch_mm"])
        for n,m,v in ledger:w.writerow([n,m,*v])
    return dict(included="OE head, PA12 fork and steel pins/rings; excludes R29 carried gearing and loose cables",fork_material_density_g_cm3=1.03,
        steel_density_g_cm3=7.85,ti64_density_g_cm3=4.43, fork_mass_g=fork_volume*.00103, old_fork_mass_same_density_g=cad.metrics(original)[0]*.00103,
        total_mass_g=weight,com_pitch_mm=com.tolist(),peak_gravity_pitch_Nm=weight*9.80665e-6*np.hypot(com[0],com[2]))


def main():
    bench_path = R29/"bench_N20.step"
    stock_path = R29/"pitch/pitch_fork.step"
    bench = cad.solids(cad.read(bench_path))
    assert len(bench)==109
    stock=cad.read(stock_path)
    for index,part in [(92,stock),(96,cad.read(R29/"foot/lower_tube.step")),(97,cad.read(R29/"foot/datum_foot.step"))]:
        located=translated(part,PIVOT)
        assert np.allclose(cad.bounds(bench[index]),cad.bounds(located),atol=2.e-5,rtol=0.)
        assert abs(cad.metrics(bench[index])[0]-cad.metrics(located)[0])<.001
    path=OUT/"r29_oe_fork.step"
    measure_only="--measure-existing" in sys.argv
    make_fork=not measure_only and "--update-bench" not in sys.argv
    if make_fork:
        adapter,_ = fork(stock)
        cad.write(path,adapter)
    adapter=cad.read(path)
    assert len(cad.solids(adapter))==1 and cad.BRepCheck_Analyzer(adapter).IsValid()
    if make_fork:
        export_stl(adapter)
    head = translated(cad.read(OE/"oe_foot.step"),OFFSET)
    pins = [translated(p,OFFSET) for p in cad.solids(cad.read(OE/"oe_retained_pins.step"))]
    assert len(cad.solids(head)) == 55 and len(pins) == 4
    # The longer R29 horn retaining screw replaces the OEM drive-side centre screw.
    # Keep the opposite factory screw at 73. Confirm features by location before substitution.
    screw=cad.bounds(bench[68]);long_screw=cad.bounds(bench[75]);opposite=cad.bounds(bench[73])
    assert np.allclose(screw[[1,4]],[9.20,15.10],atol=.01) and np.allclose(long_screw[[1,4]],[10.60,19.10],atol=.01) and opposite[4]<0.
    updated = [p for i,p in enumerate(bench) if i not in (68,92,96,97)]
    parts=[adapter,head,*pins]
    assembly=OUT/"bench_oe_head.step"
    datum_assembly=OUT/"bench_datum_corrected.step"
    if not measure_only:
        cad.write(datum_assembly,cad.group([p for i,p in enumerate(bench) if i!=68]))
        cad.write(assembly,cad.group([*updated,*[translated(s,PIVOT) for s in parts]]))
    datum_readback=cad.solids(cad.read(datum_assembly))
    assert len(datum_readback)==108
    for s,t in zip(datum_readback,[p for i,p in enumerate(bench) if i!=68]):
        assert np.allclose(cad.bounds(s),cad.bounds(t),rtol=0,atol=2.e-5) and abs(cad.metrics(s)[0]-cad.metrics(t)[0])<.0002
    restored=cad.read(assembly)
    assert len(cad.solids(restored))==165
    support=mass(adapter,stock,pins)
    write_json("geometry.json",dict(source_sha256={str(p.relative_to(ROOT)):digest(p) for p in [bench_path,stock_path,OE/"oe_foot.step",OE/"oe_retained_pins.step"]},
        manufactured_step_sha256=digest(path),stl_sha256=digest(OUT/"r29_oe_fork.stl"),assembly_sha256=digest(assembly),assembly_solids=165,removed_original_bench_indices=[68,92,96,97],neutral_bounds_mm=cad.bounds(restored).tolist(),
        corrected_datum_step_sha256=digest(datum_assembly),corrected_datum_solids=108,corrected_datum_removed_indices=[68],
        neutral_contact_face_pitch_z_mm=83.21,neutral_contact_face_bench_z_mm=103.81,neutral_ground_lands_pitch_z_mm=83.61,
        original_fork_volume_mm3=cad.metrics(stock)[0],adapter_volume_mm3=cad.metrics(adapter)[0],mass_estimate=support))


if __name__ == "__main__":
    main()
