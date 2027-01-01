import unittest
from unittest.mock import patch

from six_joint_teach_pendant.ros_worker import RosWorker


class PlannedMotionTests(unittest.TestCase):
    def test_rejects_incomplete_or_out_of_range_joint_targets(self):
        worker = RosWorker()

        with self.assertRaises(ValueError):
            worker.move_to_joint_target([0.0] * 5, 0.5)
        with self.assertRaises(ValueError):
            worker.move_to_joint_target([0.0] * 5 + [6.283186], 0.5)

    def test_rejects_invalid_linear_target_orientation(self):
        worker = RosWorker()

        with self.assertRaises(ValueError):
            worker.move_linear((0.1, 0.0, 0.0), (0.0, 0.0, 0.0, 0.0), 0.5)

    def test_normalizes_linear_target_orientation(self):
        worker = RosWorker()

        with patch.object(worker, '_submit_motion', return_value=True) as submit:
            self.assertTrue(
                worker.move_linear(
                    (0.1, 0.2, 0.3),
                    (0.0, 0.0, 0.0, 2.0),
                    0.5,
                )
            )

        submit.assert_called_once_with(
            'linear TCP target',
            ((0.1, 0.2, 0.3), (0.0, 0.0, 0.0, 1.0)),
            0.5,
        )


if __name__ == '__main__':
    unittest.main()
