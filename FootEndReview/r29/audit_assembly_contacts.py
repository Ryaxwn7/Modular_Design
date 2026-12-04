"""Recheck every unordered pair in a STEP neutral assembly. Coordinates and tolerances in mm."""

import argparse
import csv
from itertools import combinations
from math import comb
from pathlib import Path

from OCP.TopTools import TopTools_ListOfShape
from build import cad, digest, np


def overlap(left, right, fuzzy):
    arguments = TopTools_ListOfShape()
    arguments.Append(left)
    tools = TopTools_ListOfShape()
    tools.Append(right)
    operation = cad.BRepAlgoAPI_Common()
    operation.SetArguments(arguments)
    operation.SetTools(tools)
    operation.SetNonDestructive(True)
    if fuzzy is not None:
        operation.SetFuzzyValue(fuzzy)
    operation.Build()
    if not operation.IsDone():
        raise RuntimeError("OpenCascade failed to intersect a candidate pair")
    return abs(cad.metrics(operation.Shape())[0])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("step", type=Path)
    parser.add_argument("output", type=Path, help="New raw CSV, outside released verification records")
    args = parser.parse_args()
    before = digest(args.step)
    parts = cad.solids(cad.read(args.step))
    bounds = [cad.bounds(part) for part in parts]
    candidates = 0
    positives = 0
    with args.output.open("x", newline="", encoding="utf-8-sig") as output:
        writer = csv.writer(output)
        writer.writerow(["solid_a_0based", "solid_b_0based", "common_AB_mm3", "common_BA_mm3", "fuzzy_AB_mm3", "fuzzy_BA_mm3"])
        for i, j in combinations(range(len(parts)), 2):
            left, right = bounds[i], bounds[j]
            if min(np.minimum(left[3:], right[3:]) - np.maximum(left[:3], right[:3])) <= 1.e-8:
                continue
            candidates += 1
            a, b = parts[i], parts[j]
            volumes = [overlap(a, b, None), overlap(b, a, None), overlap(a, b, 1.e-6), overlap(b, a, 1.e-6)]
            if max(volumes) > 1.e-8:
                writer.writerow([i, j, *volumes])
                positives += 1
    assert digest(args.step) == before
    print(f"{before}  solids={len(parts)}  pairs={comb(len(parts), 2)}  candidates={candidates}  positives={positives}")


if __name__ == "__main__":
    main()
