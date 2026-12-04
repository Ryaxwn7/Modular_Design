"""Measure both opposed three-hook parts in each saved docking state."""
import json

from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from check_fit import rows, shape, snapshot
from design import BRepAlgoAPI_Common, D, metrics, pose


def main():
    report = {}
    for state in sorted(snapshot.glob("RT28AU_Docking_Pair_*.tsv")):
        hooks = [pose(shape(key), rotation, offset)
                 for _, key, rotation, offset in rows(state)
                 if key == "RT28AS_Hook_Adjustable"]
        assert len(hooks) == 2, state
        intersection = BRepAlgoAPI_Common(*hooks)
        assert intersection.IsDone(), state
        volume = abs(metrics(intersection.Shape())[0])
        separation = BRepExtrema_DistShapeShape(*hooks)
        assert separation.IsDone() and volume < 0.000002, state
        report[state.stem.removeprefix("RT28AU_Docking_Pair_")] = {
            "overlap_mm3": volume, "minimum_gap_mm": separation.Value()}
    assert len(report) == 9
    (D / "opposing_hooks.json").write_text(json.dumps(report, indent=2) + "\n")


if __name__ == "__main__":
    main()
