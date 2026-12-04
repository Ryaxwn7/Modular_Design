from chassis_geometry import *

wall = 3.0
body = BRepAlgoAPI_Cut(tetra(25), tetra(25 - wall)).Shape()
seats = []
for n in normals:
    R = frame(n)
    for x, y, r in [*pads, (0, 0, 8)]:
        p = R @ np.array([x, y, 25.0])
        body = BRepAlgoAPI_Cut(body, cylinder(p + 0.1 * n, -n, r, wall + 0.2)).Shape()
        if r == 8:
            continue
        # Opposite-wall screwdriver access. Leave the local mounting seat untouched.
        body = BRepAlgoAPI_Cut(
            body, cylinder(p - (wall + 0.02) * n, -n, 3.4, 180)
        ).Shape()
        seats.append((p, n, r))
assert BRepCheck_Analyzer(body).IsValid()
remaining = []
for p, n, r in seats:
    ring = BRepAlgoAPI_Cut(
        cylinder(p - 0.1 * n, -n, r + 0.95, 0.3), cylinder(p + 0.1 * n, -n, r + 0.02, 1)
    ).Shape()
    remaining.append(volume(BRepAlgoAPI_Common(body, ring).Shape()) / volume(ring))
bs = solids(d / "bench_N20.step")
assert len(bs) == 109
# Original base index 101 shifts to 100 when the original Yaw motor (6) is removed.
assert np.allclose(bounds(bs[100]), [-43, -29, -50, 43, 39, -45])
cart = bs[:100] + bs[101:]
assembly = compound([body] + [place(compound(cart), frame(n), 70 * n) for n in normals])
for file, s in [("chassis_N20.step", body), ("four_leg_N20.step", assembly)]:
    write(file, s)
BRepMesh_IncrementalMesh(body, 0.035, False, 0.1, True)
w = StlAPI_Writer()
w.ASCIIMode = False
assert w.Write(body, str(d / "chassis_N20.stl"))
# Bound each cartridge by the tetrahedral Voronoi sector even through complete Yaw rotation.
# For rigid parts use AABB corners; lower leg AABBs sweep about the pitch shaft.
minsector = 1e6
floor = 1e6
for i, s in enumerate(a + bs[-5:] + solids(d / "plug_service_space.step")):
    if i in [6, 101]:
        continue
    b = bounds(s)
    p = np.array(list(itertools.product(*zip(b[:3], b[3:]))))
    pivot = np.array([0, 0, 20.6])
    v = p - pivot
    pitch = 89 <= i < 99
    for angle in np.arange(-120, 120.1, 0.5) if pitch else [0]:
        rad = math.radians(angle)
        c = math.cos(rad)
        ss = math.sin(rad)
        q = v @ np.array([[c, 0, -ss], [0, 1, 0], [ss, 0, c]]) + pivot
        allowance = (
            2
            * np.linalg.norm(v[:, [0, 2]], axis=1).max()
            * math.sin(math.radians(0.125))
            if pitch
            else 0
        )
        gap = (
            np.sqrt(2) * (70 + q[:, 2]) - np.linalg.norm(q[:, :2], axis=1)
        ) / np.sqrt(3)
        minsector = min(minsector, float(gap.min() - allowance))
        if i < 99 or i > 104:
            floor = min(floor, float(q[:, 2].min() + 45 - allowance))
report = {
    "pivot_radius_mm": 70,
    "housing_face_radius_mm": 25,
    "wall_mm": wall,
    "housing_volume_mm3": volume(body),
    "neutral_robot_bounds_mm": bounds(assembly).tolist(),
    "minimum_screw_seat_material_fraction": min(remaining),
    "minimum_cartridge_to_sector_boundary_mm": minsector,
    "minimum_leg_or_service_to_housing_plane_mm_excluding_mount_posts": floor,
    "full_yaw_pitch_range_deg": [-120, 120],
    "sector_test": "Each cartridge fits its own tetrahedral direction Voronoi sector. Distinct cartridges separated by at least twice the boundary clearance. For lower-leg motion subtract maximum half-step displacement.",
    "assembly_solid_count": 1 + 4 * len(cart),
}
print(report, flush=True)
(d / "four_leg_verified.json").write_text(json.dumps(report, indent=2))


assert minsector > 0 and floor > 0 and min(remaining) > 0.999
