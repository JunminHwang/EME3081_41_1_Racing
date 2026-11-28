import math
import runpy
import tempfile
import unittest
from pathlib import Path
from reference_path import ReferencePath
from path_planner import plan_path
from velocity_planner import plan_velocity
from vehicle_controller import StanleyBaseline
from build_student import build


def circle():
    return [(20*math.cos(i*math.tau/240),20*math.sin(i*math.tau/240)) for i in range(240)]


class BaselineTests(unittest.TestCase):
    def test_geometry_and_seam(self):
        p = ReferencePath(plan_path(circle()))
        self.assertEqual(len(p.s),p.n+1)
        self.assertAlmostEqual(p.kappa[0],0.05,places=5)
        self.assertAlmostEqual(p.interpolate([3]*p.n,p.length-0.01),3)

    def test_control_and_profile(self):
        p = ReferencePath(circle())
        c = StanleyBaseline(p,plan_velocity(p))
        throttle,steer,brake = c.step(20,0,math.pi/2,1)
        self.assertGreater(throttle,0)
        self.assertGreater(steer,0)
        self.assertEqual(brake,0)
        throttle,steer,brake = c.step(20,0,math.pi/2,5)
        self.assertEqual(throttle,0)
        self.assertGreater(brake,0)

    def test_signed_correction(self):
        p = ReferencePath([(0,0),(5,0),(10,0),(15,0),(15,5),(15,10),(10,10),(5,10),(0,10),(0,5)])
        for y,sign in [(-0.3,1),(0.3,-1)]:
            c = StanleyBaseline(p,[3]*p.n)
            _,steer,_ = c.step(7.5,y,0,3)
            self.assertGreater(sign*steer,0)

    def test_build_parity(self):
        with tempfile.TemporaryDirectory() as d:
            output = build(Path(d)/"student_controller.py")
            ns = runpy.run_path(str(output))
            p = ReferencePath(circle())
            c = StanleyBaseline(p,plan_velocity(p))
            q = ns["ReferencePath"](circle())
            b = ns["StanleyBaseline"](q,ns["plan_velocity"](q))
            self.assertEqual(c.step(20,0,math.pi/2,3),b.step(20,0,math.pi/2,3))


if __name__ == "__main__":
    unittest.main()
