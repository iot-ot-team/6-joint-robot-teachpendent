import time
import unittest

from six_joint_teach_pendant.program_engine import ProgramEngine, ProgramError
from six_joint_teach_pendant.simulated_io import SimulatedIo


class SimulatedIoTests(unittest.TestCase):
    def test_wait_input_handshake_and_gripper_feedback(self):
        simulated_io = SimulatedIo()
        engine = ProgramEngine(
            lambda _node: True,
            set_output=simulated_io.set_output,
            wait_for_input=simulated_io.wait_for_input,
        )
        self.assertTrue(
            engine.start(
                [
                    {
                        'type': 'WaitInput',
                        'name': 'plc_ready',
                        'value': True,
                        'timeout': 1.0,
                    },
                    {'type': 'SetOutput', 'name': 'gripper', 'value': True},
                ]
            )
        )
        time.sleep(0.05)
        simulated_io.set_input('plc_ready', True)
        self.assertTrue(engine.wait(1.0))
        snapshot = simulated_io.snapshot()
        self.assertTrue(snapshot['gripper_closed'])
        self.assertEqual(engine.state, 'completed')

    def test_wait_input_timeout_faults_program(self):
        simulated_io = SimulatedIo()
        engine = ProgramEngine(
            lambda _node: True,
            wait_for_input=simulated_io.wait_for_input,
        )
        self.assertTrue(
            engine.start(
                [
                    {
                        'type': 'WaitInput',
                        'name': 'part_present',
                        'value': True,
                        'timeout': 0.02,
                    }
                ]
            )
        )
        self.assertTrue(engine.wait(1.0))
        self.assertEqual(engine.state, 'fault')
        self.assertIn('Timed out waiting', engine.error)

    def test_input_update_rejects_unknown_names(self):
        simulated_io = SimulatedIo()
        with self.assertRaises(ValueError):
            simulated_io.set_input('unknown', True)


if __name__ == '__main__':
    unittest.main()
