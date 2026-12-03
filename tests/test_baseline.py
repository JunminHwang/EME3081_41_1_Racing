"""Offline regression tests; no CARLA or instructor files required."""
import math
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
import student_controller as sc


def circle():
    return [(20*math.cos(i*math.tau/240), 20*math.sin(i*math.tau/240)) for i in range(240)]


class ControllerTests(unittest.TestCase):
    def test_geometry_and_seam(self):
        p = sc.ReferencePath(circle())
        self.assertEqual(len(p.s), p.n+1)
        self.assertAlmostEqual(p.kappa[0], 0.05, places=5)
        self.assertAlmostEqual(p.interpolate([3]*p.n, p.length-0.01), 3)

    def test_planning_and_profile(self):
        points = tuple(circle())
        with patch.object(sc, "PP_RACE_HALF_WIDTH", 0):
            self.assertEqual(sc.plan_path(points, obstacles=()), list(points))
        with patch.object(sc, "PP_RACE_HALF_WIDTH", 1.5):
            planned = sc.plan_path(points, obstacles=())
        self.assertEqual(len(planned), len(points))
        self.assertEqual(planned[0], points[0])
        report = sc.check_planned_path(points, planned, obstacles=())
        self.assertTrue(report["ok"], report)
        p = sc.ReferencePath(planned)
        with patch.object(sc, "VELOCITY_RACING_MODE", False):
            speeds = sc.plan_velocity(p)
        self.assertEqual(len(speeds), p.n)
        self.assertTrue(all(0 <= v <= sc.TARGET_SPEED for v in speeds))

    def test_tags(self):
        self.assertEqual(sc.pp_active_tags("1,3,1"), (1,3))
        self.assertEqual(sc.pp_active_tags("none"), ())
        with self.assertRaises(ValueError):
            sc.pp_active_tags("5")

    def test_control_and_profile(self):
        p = sc.ReferencePath(circle())
        c = sc.StanleyBaseline(p, [3]*p.n)
        throttle, steer, brake = c.step(20,0,math.pi/2,1)
        self.assertGreater(throttle,0)
        self.assertGreater(steer,0)
        self.assertEqual(brake,0)
        throttle, steer, brake = c.step(20,0,math.pi/2,5)
        self.assertEqual(throttle,0)
        self.assertGreater(brake,0)

    def test_signed_correction(self):
        p = sc.ReferencePath([(0,0),(5,0),(10,0),(15,0),(15,5),(15,10),(10,10),(5,10),(0,10),(0,5)])
        for y, sign in [(-0.3,1),(0.3,-1)]:
            c = sc.StanleyBaseline(p,[3]*p.n)
            _,steer,_ = c.step(7.5,y,0,3)
            self.assertGreater(sign*steer,0)

    def test_make_controller_from_csv(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "reference_path.csv"
            p.write_text("\n".join(f"{x},{y}" for x,y in circle()), encoding="utf-8")
            with patch.dict(os.environ, {"RACING_OBSTACLES":"none"}), patch.object(sc,"PP_RACE_HALF_WIDTH",0), patch.object(sc,"VELOCITY_RACING_MODE",False):
                c = sc.make_controller(p)
            self.assertEqual(c.path.n,240)
            self.assertEqual(len(c.speeds),240)


if __name__ == "__main__":
    unittest.main()
