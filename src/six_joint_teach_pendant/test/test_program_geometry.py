import unittest

from six_joint_teach_pendant.program_engine import ProgramError
from six_joint_teach_pendant.program_geometry import circular_arc


class ProgramGeometryTests(unittest.TestCase):
    def test_circular_arc_passes_through_via_and_reaches_target(self):
        points = circular_arc(
            (1.0, 0.0, 0.0),
            (0.0, 1.0, 0.0),
            (-1.0, 0.0, 0.0),
            (0.0, 0.0, 0.0, 1.0),
            (0.0, 0.0, 0.0, 1.0),
            (0.0, 0.0, 0.0, 1.0),
            max_step=0.1,
        )

        self.assertAlmostEqual(points[-1][0][0], -1.0)
        self.assertAlmostEqual(points[-1][0][1], 0.0)
        self.assertTrue(any(abs(position[1] - 1.0) < 1e-8 for position, _ in points))
        self.assertTrue(all(abs(position[0] ** 2 + position[1] ** 2 - 1.0) < 1e-8
                            for position, _ in points))

    def test_rejects_collinear_arc_points(self):
        with self.assertRaises(ProgramError):
            circular_arc(
                (0.0, 0.0, 0.0),
                (1.0, 0.0, 0.0),
                (2.0, 0.0, 0.0),
                (0.0, 0.0, 0.0, 1.0),
                (0.0, 0.0, 0.0, 1.0),
                (0.0, 0.0, 0.0, 1.0),
            )


if __name__ == '__main__':
    unittest.main()
