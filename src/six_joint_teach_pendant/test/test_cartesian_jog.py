import unittest

from builtin_interfaces.msg import Time
from six_joint_teach_pendant.ros_worker import RosWorker


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeTime:
    def to_msg(self):
        return Time(sec=12, nanosec=0)


class FakeClock:
    def now(self):
        return FakeTime()


class FakeNode:
    def get_clock(self):
        return FakeClock()


class CartesianJogTests(unittest.TestCase):
    def test_publishes_twist_in_requested_frame(self):
        worker = RosWorker()
        publisher = FakePublisher()
        worker._twist_publisher = publisher
        worker._jog_controller_active = True
        worker._servo_active = True
        worker.set_cartesian_jog((0.5, 0.0, 0.0), (0.0, 0.0, -0.25), 'tool0')

        worker._publish_joint_jog(FakeNode())

        self.assertEqual(len(publisher.messages), 1)
        message = publisher.messages[0]
        self.assertEqual(message.header.frame_id, 'tool0')
        self.assertEqual(message.header.stamp.sec, 12)
        self.assertEqual(message.twist.linear.x, 0.5)
        self.assertEqual(message.twist.angular.z, -0.25)

    def test_release_publishes_zero_twist_and_velocity(self):
        worker = RosWorker()
        twist_publisher = FakePublisher()
        velocity_publisher = FakePublisher()
        worker._twist_publisher = twist_publisher
        worker._velocity_command_publisher = velocity_publisher
        worker._jog_controller_active = True
        worker._servo_active = True
        worker.set_cartesian_jog((0.0, 0.0, 0.5), (0.0, 0.0, 0.0), 'base_link')

        worker.stop_jog()
        worker._publish_joint_jog(FakeNode())

        self.assertEqual(len(twist_publisher.messages), 1)
        self.assertEqual(twist_publisher.messages[0].header.frame_id, 'base_link')
        self.assertEqual(twist_publisher.messages[0].twist.linear.z, 0.0)
        self.assertEqual(list(velocity_publisher.messages[0].data), [0.0] * 6)

    def test_rejects_invalid_cartesian_commands(self):
        worker = RosWorker()

        with self.assertRaises(ValueError):
            worker.set_cartesian_jog((1.1, 0.0, 0.0), (0.0, 0.0, 0.0), 'base_link')
        with self.assertRaises(ValueError):
            worker.set_cartesian_jog((0.0, 0.0), (0.0, 0.0, 0.0), 'base_link')
        with self.assertRaises(ValueError):
            worker.set_cartesian_jog((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 'world')


if __name__ == '__main__':
    unittest.main()
