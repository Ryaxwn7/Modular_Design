"""Independent statics, geometry, and published load-basis regressions."""

import unittest
import numpy as np

from load_cases import (AXES, ZERO, GRAVITY, change_chassis, demands, docked_modules,
                        evaluate, input_data, orientation_limits)


class TestFootLoads(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.sec, cls.mass, cls.com, cls.ports, _, _ = input_data()

    def test_known_centered_and_offset_loads(self) -> None:
        push = self.sec.response(np.array([0., 0., 8.]), ZERO)
        np.testing.assert_allclose([push["root_mx_nmm"], push["root_my_nmm"], push["root_mz_nmm"]],
                                   [26., -16., 0.])
        self.assertAlmostEqual(push["root_normal_max_mpa"], 8 / 2.2**2 + 42*6/2.2**3)
        f_x = self.sec.response(8*AXES[0], ZERO)
        self.assertAlmostEqual(f_x["root_mz_nmm"], -26.)
        self.assertAlmostEqual(f_x["root_my_nmm"], 16.48)
        torsion = self.sec.response(ZERO, 52*AXES[2])
        self.assertAlmostEqual(torsion["root_normal_max_mpa"], 0.)
        self.assertAlmostEqual(torsion["root_torsion_shear_peak_mpa"], 52/(.208*2.2**3))

    def test_chassis_first_moment_replacement(self) -> None:
        # Unchanged 0.2 kg at (-1,0,0) plus a 0.1 kg frame at (2,0,0), prior COM = 0.
        new_mass, new_com = change_chassis(.3, ZERO, 100., 2*AXES[0], 50., 4*AXES[2], .001)
        self.assertAlmostEqual(new_mass, .25)
        np.testing.assert_allclose(new_com, [-.8, 0., .8])

    def test_general_rigid_body_balance_at_remote_point(self) -> None:
        masses = [1.4, .31, .6]
        centers = np.array([[7, -5, 10], [8, 19, -5], [33, 73, -50]])
        effective_g = np.array([.1, .3, -9.8])
        origin = np.array([-81, 57, 12])
        f, m = demands(masses, list(centers), effective_g)
        applied = np.asarray(masses)[:, None] * effective_g
        np.testing.assert_allclose(f + applied.sum(axis=0), ZERO, atol=1e-12)
        residual = m + np.cross(-origin, f) + np.cross(centers-origin, applied).sum(axis=0)
        np.testing.assert_allclose(residual, ZERO, atol=1e-10)

    def test_neutral_port_indexing_and_mating(self) -> None:
        np.testing.assert_allclose(np.linalg.norm(self.ports[:, :3, 3], axis=1), 99.91, atol=1e-6)
        for port in range(4):
            exit_port = (port+1) % 4
            p, q = docked_modules(self.ports, port, [(0, exit_port)])
            np.testing.assert_allclose(p @ self.ports[port], np.eye(4), atol=1e-12)
            a = p @ self.ports[exit_port]
            b = q @ self.ports[0]
            np.testing.assert_allclose(a[:3, 3], b[:3, 3], atol=1e-9)
            np.testing.assert_allclose(a[:3, 2], -b[:3, 2], atol=1e-12)

    def test_closed_form_bounds_against_independent_sphere(self) -> None:
        rng = np.random.default_rng(20261126)
        unit = rng.normal(size=(60000, 3))
        forces = unit / np.linalg.norm(unit, axis=1)[:, None] * self.mass * GRAVITY
        r = np.array([83., 42., -102.])
        root = r + self.sec.root_to_face
        moments = np.cross(r, forces)
        rm = np.cross(root, forces)
        sigma = abs(forces[:, 2])/self.sec.width**2 + 6*np.abs(rm[:, :2]).sum(axis=1)/self.sec.width**3
        radius = 6.5
        expected = orientation_limits(self.mass, r, self.sec, radius)
        pull_bound = (np.linalg.norm(moments[:, :2], axis=1) + radius * forces[:, 2])/(2*radius)
        for key, actual in [("max_face_bend_nmm", np.linalg.norm(moments[:, :2], axis=1).max()),
                            ("max_face_torsion_nmm", abs(moments[:, 2]).max()),
                            ("max_root_abs_normal_mpa", sigma.max()),
                            ("rim_lock_tension_lower_bound_n", max(forces[:, 2].max(), pull_bound.max()))]:
            self.assertLessEqual(actual, expected[key] * (1+1e-11))
            self.assertGreater(actual, .999*expected[key])

    def test_signed_reversal_and_reference_geometry(self) -> None:
        rows, limits, _ = evaluate()
        by = {r["case"]: r for r in rows if r["category"] == "coupon"}
        for mode in ("Fx", "Fy", "Fz", "Mx", "My", "Mz", "edge"):
            pos, neg = (by[f"bench_{mode}_{s}"] for s in ("plus", "minus"))
            for k in ("root_mx_nmm", "root_my_nmm", "root_mz_nmm"):
                self.assertAlmostEqual(pos[k], -neg[k])
            self.assertAlmostEqual(pos["root_normal_min_mpa"], -neg["root_normal_max_mpa"])
        all_two = [x for x in limits if x["case"] == "LC04_two"]
        self.assertEqual(len(all_two), 4)
        for x in all_two:
            self.assertTrue(295. < x["max_face_bend_nmm"] < 299.)
        impact = [x["compression_n"] for x in rows if x["category"] == "sensitivity"]
        self.assertAlmostEqual(max(impact) / min(impact), 8.)


if __name__ == "__main__":
    unittest.main()
