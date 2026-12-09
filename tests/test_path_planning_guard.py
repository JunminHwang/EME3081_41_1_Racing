"""Racing line curvature guard: must hold on any map, not one course.

Builds synthetic loops (no course files needed) with a tight hairpin, where an
unguarded minimum-curvature line cuts the apex and exceeds the steering limit.
"""
import math
import unittest

import student_controller as sc


def loop_with_hairpin(radius=3.6, straight=100.0, step=0.5):
    pts = [(step * i, 0.0) for i in range(int(straight / step))]
    m = max(8, int(math.pi * radius / step))
    pts += [(straight + radius * math.sin(math.pi * k / m), radius - radius * math.cos(math.pi * k / m))
            for k in range(m)]
    pts += [(straight - step * i, 2 * radius) for i in range(int(straight / step))]
    pts += [(-radius * math.sin(math.pi * k / m), radius + radius * math.cos(math.pi * k / m))
            for k in range(m)]
    return tuple(pts)


class CurvatureGuardTests(unittest.TestCase):
    def test_hairpin_stays_turnable(self):
        track = loop_with_hairpin()
        planned = sc.plan_path(track, obstacles=())
        report = sc.check_planned_path(track, planned, ())
        self.assertTrue(report["ok"], report)
        self.assertLessEqual(report["max_kappa"], sc.PP_KAPPA_LIMIT)

    def test_guard_does_not_cut_inside_of_tight_corner(self):
        track = loop_with_hairpin()
        path = sc.ReferencePath(track)
        lo, hi = sc._pp_race_bounds(path, [])
        for i in range(path.n):
            k = path.kappa[i]
            if abs(k) > sc.PP_RACE_KAPPA_TARGET:      # tighter than the target radius
                inward = hi[i] if k > 0 else -lo[i]
                self.assertLessEqual(inward, 1e-9)

    def test_start_point_kept(self):
        track = loop_with_hairpin()
        self.assertEqual(sc.plan_path(track, obstacles=())[0], track[0])


class CornerWeightTests(unittest.TestCase):
    def test_weights_only_raise_tight_corners(self):
        path = sc.ReferencePath(loop_with_hairpin())
        weights = sc._pp_corner_weights(path)
        for k, w in zip(path.kappa, weights):
            self.assertGreaterEqual(w, 1.0)
            if abs(k) < 1e-6:                     # middle of a straight
                self.assertAlmostEqual(w, 1.0)
        self.assertGreater(max(weights), 2.0)     # the R 3.6 m hairpin is penalised

    def test_weighted_line_still_passes_checks(self):
        track = loop_with_hairpin(radius=6.0, straight=60.0)
        planned = sc.plan_path(track, obstacles=())
        report = sc.check_planned_path(track, planned, ())
        self.assertTrue(report["ok"], report)


if __name__ == "__main__":
    unittest.main()
