"""Check whether the archived geometry, motion, mass and bonded-joint inputs agree."""

import csv
import hashlib
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
GEO = ROOT / "Geometry"
ELEC = ROOT / "Electronics"
LOADS = ROOT / "Loads"
sys.path.insert(0, str(GEO))
from check_stroke import input_fingerprint


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def read(path):
    return json.loads(path.read_bytes())


def main():
    expected = input_fingerprint()
    faults = []

    def check(label, stored, current):
        if stored != current:
            faults.append(str(label))

    reports = [(GEO / "robot_inputs.json", "head_sha256"),
               (GEO / "continuous_fold.json", "head_sha256"),
               (ELEC / "bus_paths_inputs.json", "head_input_fingerprint_at_start")]
    reports += [(GEO / f"stroke_inputs{s}.json", "geometry_sha256") for s in ("", "_guided", "_loaded")]
    for path, key in reports:
        check(path.name, read(path)[key] if path.exists() else None, expected)
    approved = False
    for name in ("fold_enclosure_result.json", "fold_tolerances.json"):
        path = ROOT / "Verification" / name
        if not path.exists():
            continue
        record = read(path)
        stages = record["cross_leg_chassis_stages"]
        approved |= (record["head_sha256"] == expected and record["verified"] and
                     {r["stage"] for r in stages} == set(range(17)) and all(r["verified"] for r in stages)
                     and record["same_leg_head"]["verified"])
    check("R20 tolerances on all 17 stages", approved, True)
    for name, stored in read(GEO / "internal_stroke.json")["input_sha256"].items():
        check(name, stored, sha(ROOT / name))
    for name, stored in read(ROOT / "Capture/motor_operating_point.json")["input_sha256"].items():
        file = next((p/name for p in (ROOT/"Capture", GEO, LOADS) if (p/name).is_file()), None)
        check("drive torque / "+name, stored, sha(file) if file else None)
    bus = read(ELEC / "bus_paths_inputs.json")
    check("flex generator", bus["ribbon_generator_sha256"], sha(ELEC / "pitch_bus.py"))
    for name, stored in bus["bus_parts"].items():
        check(name, stored, sha(ELEC / "BusParts" / (name + ".step")))

    directories = [LOADS, GEO, GEO / "Parts", GEO / "ModifiedTube", ROOT / "Drive", ELEC,
                   ROOT.parent / "FourLeg/ConnectorLoads"]
    for source in ("mass_and_inputs.json", "bonded_inputs.json"):
        record = read(LOADS / source)
        for name, stored in record.get("source_sha256", record).items():
            matches = [path / name for path in directories if (path / name).is_file()]
            check(f"{source} / {name}", stored, sha(matches[0]) if len(matches) == 1 else None)

    manifest = ROOT / "Native/verified_sha256.csv"
    if not manifest.exists():
        faults.append(str(manifest.name))
    else:
        for entry in csv.DictReader(manifest.open(encoding="utf-8-sig")):
            path = ROOT / entry["path"]
            check(entry["path"], entry["sha256"].lower(), sha(path) if path.exists() else None)
    if faults:
        raise SystemExit("Missing or stale inputs:\n" + "\n".join(faults))
    print("Matching motion, mass, bonded-joint and native inputs:", expected)


if __name__ == "__main__":
    main()
