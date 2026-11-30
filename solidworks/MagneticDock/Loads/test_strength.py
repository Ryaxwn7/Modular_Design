"""Cross-check inventory, mating clocks, continuous direction envelope and load paths."""
import csv
import hashlib
import json
from pathlib import Path
import unittest
import numpy as np

from analyze import HERE, GEO, DRIVE, ELEC, BUS, BASE, GRAVITY, response, mass_estimate


class TestHead(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.config=json.loads((HERE/"assumptions.json").read_text())

    def test_outputs_match_current_inputs(self) -> None:
        data=json.loads((HERE/"mass_and_inputs.json").read_text())
        paths=[GEO/"geometry.csv",DRIVE/"drive.csv",ELEC,BUS,GEO/"poses.json",HERE/"assumptions.json",
               BASE/"load_inputs.json",GEO/"ModifiedTube/lower_tube.step",GEO/"tolerance_stack.csv",HERE/"tube_material.json"]
        for p in paths:
            self.assertEqual(data["source_sha256"][p.name],hashlib.sha256(p.read_bytes()).hexdigest())
        with (HERE/"head_mass.csv").open() as f: ledger=list(csv.DictReader(f))
        self.assertEqual(sum(r["part"]=="motor_0308_03B_envelope" for r in ledger),1)
        self.assertNotIn("motor_output_shaft",{r["part"] for r in ledger})
        self.assertAlmostEqual(sum(float(r["mass_g"]) for r in ledger),data["one_head_g"])
        for g in ("spring_out","detent_flex","bus_plus120","bus_minus120"):
            self.assertNotIn(g,{r["group"] for r in ledger})

    def test_contact_areas_conservative_vs_step(self) -> None:
        tol={r["feature"]:float(r["worst_margin"]) for r in csv.DictReader((GEO/"tolerance_stack.csv").read_text().splitlines())}
        s=self.config["worst_dimensions_mm"]
        locked=next(r for r in json.loads((GEO/"poses.json").read_text()) if r["name"]=="Locked")
        self.assertEqual(self.config["locked_tray_deg"],locked["active_tray_rot_deg"])
        effective_width=(s["head_d_min"]-s["slot_width_max"])/2-s["slot_miscenter_max"]
        self.assertLessEqual(effective_width,tol["Outer lip radial overlap"])
        self.assertLessEqual(s["T_contact_length_min"],tol["Terminal bearing length at smallest radius"])
        self.assertGreater(tol["Reverse travel with gauged shoulder clearance"],0.)
        self.assertGreaterEqual(tol["Load key minimum axial engagement"]+1e-9,s["dog_depth_min"])
        self.assertGreaterEqual(tol["Load key minimum flank width"]+1e-9,s["dog_face_width_min"])

    def test_local_force_and_section_invariants(self) -> None:
        cfg=self.config;s=cfg["worst_dimensions_mm"]
        f=np.array([[0.,0.,3.],[0.,0.,0.]])
        m=np.array([[0.,0.,0.],[0.,0.,52.]])
        v=response(f,m,cfg,0.)
        self.assertAlmostEqual(v["stud_ideal_triangle_tension_N"][0],1.)
        self.assertAlmostEqual(v["one_stud_tension_N"][0],3.)
        self.assertAlmostEqual(v["stop_tangent_N"][1],52/s["stop_radius_min"])
        self.assertAlmostEqual(v["receiver_lip_root_strip_MPa"][0],18*s["lip_cantilever_max"]/(s["T_contact_length_min"]*s["lip_thickness_min"]**2))

    def test_other_orientations_bounded(self) -> None:
        cfg=self.config
        with (HERE/"cut_frames.csv").open() as f: frames=list(csv.DictReader(f))
        with (HERE/"port_strength.csv").open() as f:
            limits={(r["case"],r["port"],r["metric"]):float(r["upper"]) for r in csv.DictReader(f)}
        self.assertEqual(len(frames),4*(4+9*4))
        with (HERE/"chain_middle_frames.csv").open() as f:
            middle=list(csv.DictReader(f))
        self.assertEqual(len(middle),48)
        frames+=middle
        with (HERE/"chain_middle_strength.csv").open() as f:
            limits.update({(r["case"],r["port"],r["metric"]):float(r["upper"]) for r in csv.DictReader(f)})
        meta=json.loads((HERE/"mass_and_inputs.json").read_text())
        rng=np.random.default_rng(12367)
        directions=rng.normal(size=(900,3))
        directions/=np.linalg.norm(directions,axis=1)[:,None]
        for r in frames:
            f=directions*float(r["weight_factored_N"])
            arm=np.array([float(r[s]) for s in ("cx_mm","cy_mm","cz_mm")])
            v=response(f,np.cross(arm,f),cfg,cfg["center_uncertainty_mm"]+meta["active_passive_com_shift_bound_mm"])
            for label,raw in v.items():
                self.assertLessEqual(raw.max(),limits[(r["case"],r["port"],label)]+1e-9)


if __name__=="__main__":unittest.main()
