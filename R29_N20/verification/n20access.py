from n20run import *
import json, math, itertools
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from chassis_geometry import normals, frame, cylinder, volume, pads
housing = solids(d / "chassis_N20.step")
assert len(housing) == 1 and BRepCheck_Analyzer(housing[0]).IsValid()
posts = [99, 100, 102, 103, 104]
graph = {}
checks = 0
for j, n in enumerate(normals):
    for k, (x, y, r) in enumerate(pads):
        uid = 5 * j + k
        deps = set()
        face = frame(n) @ np.array([x, y, 25.0])
        tool = cylinder(face - 3.001 * n, -n, 2.85, 180)
        assert volume(BRepAlgoAPI_Common(tool, housing[0]).Shape()) < 0.001
        for jj, m in enumerate(normals):
            if j == jj:
                continue
            for kk, index in enumerate(posts):
                post = place(a[index], frame(m), 70 * m)
                checks += 1
                if volume(BRepAlgoAPI_Common(tool, post).Shape()) > 0.001:
                    deps.add(jj * 5 + kk)
        graph[uid] = deps
order = []
pending = set(graph)
while pending:
    starters = sorted(p for p in pending if not any(p in graph[k] for k in pending))
    if not starters:
        break
    order.extend(starters)
    pending -= set(starters)
count = len(solids(d / "four_leg_N20.step"))
rep = {
    "housing_valid": True,
    "four_leg_STEP_solids_read_back": count,
    "screw_tool_diameter_mm": 5.7,
    "tool_length_mm": 180,
    "other_post_intersection_checks": checks,
    "post_install_order": [[i // 5 + 1, i % 5 + 1] for i in order],
    "unresolved_order_cycle": sorted(pending),
}
(d / "fastener_access.json").write_text(json.dumps(rep, indent=2))
print(rep)

assert not pending and count == 433

