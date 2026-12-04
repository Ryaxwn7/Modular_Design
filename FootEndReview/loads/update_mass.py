"""Update the CF12Compact B budget using CAD volumes, original part rows and the AU head ledger."""

from foot_wrenches import *
from foot_wrenches import base_com, base_mass

cad = OUT.parent / "cad/manufactured.json"
old_discrete = {
    "CC_Fork_cheek",
    "CC_Driven_cheek",
    "CC_Fork_bridge",
    "CC_Tube_socket",
    "CC_Tube_extension",
    "MD_lower_tube",
}
au = (
    ROOT
    / "solidworks/MagneticDock/Loads/Qualification/BroadFit/RT28AU/Proof/Loads/head_mass.csv"
)
back = next(x for x in csv.DictReader(au.open()) if x["part"] == "back_body")
back_mass = float(back["mass_g"])
back_pos = np.array(
    [
        float(back["com_x_mm"]),
        float(back["com_y_mm"]),
        53.56 + float(back["com_z_face_mm"]),
    ]
)
new = json.loads(cad.read_bytes())
ledger = []
new_m = 0.0
new_mom = np.zeros(3)
for part, v in new.items():
    density = 0.00785 if part == "fasteners" else 0.00443
    m = v["volume_mm3"] * density
    c = np.array(v["centroid_mm"])
    new_m += m
    new_mom += m * c
    ledger.append(dict(part=part, quantity=4, unit_mass_g=m, total_mass_change_g=4 * m))
for part in sorted(old_discrete):
    matched = [r for r in rows if r["part"] == part]
    assert len(matched) == 4
    m = sum(float(r["mass_g"]) for r in matched) / 4
    ledger.append(
        dict(part=part, quantity=4, unit_mass_g=m, total_mass_change_g=-4 * m)
    )
ledger.append(
    dict(
        part="back_body (within RT28AU budget)",
        quantity=4,
        unit_mass_g=back_mass,
        total_mass_change_g=-4 * back_mass,
    )
)
net = sum(r["total_mass_change_g"] for r in ledger)
new_mass = base_mass + net * 0.001
first = base_com * base_mass * 1000
for row in rows:
    if row["part"] in old_discrete:
        first -= float(row["mass_g"]) * np.array([float(row[k + "_mm"]) for k in "xyz"])
robot = ET.parse(CF / "full_layout.xml").find(".//assembly[@name='CC_B_FourLeg']")
for n in range(1, 5):
    tr = np.fromstring(robot.find(f"use[@id='L{n}_Distal']").get("pose"), sep=" ")
    R = tr[:9].reshape(3, 3).T
    t = 1000 * tr[9:12]
    first += R @ (new_mom - back_mass * back_pos) + t * (new_m - back_mass)
com = first / (1000 * new_mass)
write("mass_change.csv", ledger)
envelope(new_mass, com)
impact(new_mass)
transport(new_mass, com)
(OUT / "basis.json").write_text(
    json.dumps(
        dict(
            reference_mass_kg=base_mass,
            analysis_mass_kg=new_mass,
            com_mm=com.tolist(),
            port_radius_mm=face,
            delta_per_foot_g=net / 4,
            changed_volume_sha256=__import__("hashlib")
            .sha256(cad.read_bytes())
            .hexdigest(),
            mass_basis="Budget from native volume and selected densities, old back shell subtracted from lumped head ledger",
        ),
        indent=2,
    )
)
print(new_mass, com)
