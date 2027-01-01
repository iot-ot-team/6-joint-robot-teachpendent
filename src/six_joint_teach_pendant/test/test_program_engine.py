import threading
import time
import unittest

from six_joint_teach_pendant.program_engine import ProgramEngine, ProgramError


class ProgramEngineTests(unittest.TestCase):
    def test_runs_nested_commands_sequentially(self):
        motions = []
        outputs = []
        engine = ProgramEngine(
            execute_motion=lambda node: motions.append(node) or True,
            set_output=lambda name, value: outputs.append((name, value)),
        )
        program = [
            {'type': 'SetVariable', 'name': 'count', 'value': 2},
            {
                'type': 'Loop',
                'count': 2,
                'body': [{'type': 'SetOutput', 'name': 'gripper', 'value': True}],
            },
            {
                'type': 'If',
                'variable': 'count',
                'operator': '==',
                'value': 2,
                'then': [{'type': 'MoveJ', 'waypoint': 'pick'}],
                'else': [{'type': 'MoveL', 'waypoint': 'place'}],
            },
        ]

        self.assertTrue(engine.start(program))
        self.assertTrue(engine.wait(2.0))
        self.assertEqual(engine.state, 'completed')
        self.assertEqual(outputs, [('gripper', True), ('gripper', True)])
        self.assertEqual([node['type'] for node in motions], ['MoveJ'])

    def test_pause_holds_between_commands_and_resume_continues(self):
        started = threading.Event()
        finish_first = threading.Event()
        motions = []

        def execute_motion(node):
            motions.append(node['waypoint'])
            if len(motions) == 1:
                started.set()
                finish_first.wait(2.0)
            return True

        engine = ProgramEngine(execute_motion)
        self.assertTrue(
            engine.start(
                [
                    {'type': 'MoveJ', 'waypoint': 'first'},
                    {'type': 'MoveJ', 'waypoint': 'second'},
                ]
            )
        )
        self.assertTrue(started.wait(1.0))
        self.assertTrue(engine.pause())
        finish_first.set()
        time.sleep(0.1)
        self.assertEqual(motions, ['first'])
        self.assertTrue(engine.resume())
        self.assertTrue(engine.wait(2.0))
        self.assertEqual(motions, ['first', 'second'])
        self.assertEqual(engine.state, 'completed')

    def test_stop_interrupts_wait_and_invalid_program_is_rejected(self):
        engine = ProgramEngine(lambda _node: True)
        with self.assertRaises(ProgramError):
            engine.start([{'type': 'Wait', 'duration': -1}])

        self.assertTrue(engine.start([{'type': 'Wait', 'duration': 10.0}]))
        self.assertTrue(engine.stop())
        self.assertTrue(engine.wait(1.0))
        self.assertEqual(engine.state, 'stopped')

    def test_stop_cancels_active_motion_and_program_can_restart(self):
        started = threading.Event()
        finish_motion = threading.Event()
        cancelled = []

        def execute_motion(_node):
            started.set()
            finish_motion.wait(2.0)
            return False

        engine = ProgramEngine(
            execute_motion,
            cancel_motion=lambda: cancelled.append(True),
        )
        command = [{'type': 'MoveJ', 'waypoint': 'home'}]
        self.assertTrue(engine.start(command))
        self.assertTrue(started.wait(1.0))
        self.assertTrue(engine.stop())
        finish_motion.set()
        self.assertTrue(engine.wait(1.0))
        self.assertEqual(engine.state, 'stopped')
        self.assertEqual(cancelled, [True])

        self.assertTrue(engine.start([]))
        self.assertTrue(engine.wait(1.0))
        self.assertEqual(engine.state, 'completed')

    def test_motion_failure_sets_fault_state(self):
        engine = ProgramEngine(lambda _node: False)
        self.assertTrue(
            engine.start([{'type': 'MoveJ', 'waypoint': 'missing'}])
        )
        self.assertTrue(engine.wait(1.0))
        self.assertEqual(engine.state, 'fault')
        self.assertIn('MoveJ failed', engine.error)


if __name__ == '__main__':
    unittest.main()
