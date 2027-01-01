import tempfile
import unittest
from pathlib import Path

from PySide6.QtWidgets import QApplication

from six_joint_teach_pendant.program_editor import ProgramEditor
from six_joint_teach_pendant.program_engine import ProgramEngine
from six_joint_teach_pendant.program_store import ProgramStore


class ProgramEditorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.application = QApplication.instance() or QApplication([])

    def test_builds_nested_branches_and_supports_undo(self):
        editor = ProgramEditor()
        editor.command_selector.setCurrentText('If')
        editor._add_root()
        conditional = editor.tree.topLevelItem(0)
        editor.tree.setCurrentItem(conditional)
        editor.branch_selector.setCurrentIndex(0)
        editor.command_selector.setCurrentText('Wait')
        editor._add_child()
        conditional = editor.tree.topLevelItem(0)
        editor.tree.setCurrentItem(conditional)
        editor.branch_selector.setCurrentIndex(1)
        editor.command_selector.setCurrentText('SetOutput')
        editor._add_child()

        self.assertEqual(len(editor.nodes[0]['then']), 1)
        self.assertEqual(len(editor.nodes[0]['else']), 1)
        ProgramEngine.validate(editor.nodes)

        conditional = editor.tree.topLevelItem(0)
        editor.tree.setCurrentItem(conditional.child(0).child(0))
        editor._duplicate()
        self.assertEqual(len(editor.nodes[0]['then']), 2)
        editor._undo()
        self.assertEqual(len(editor.nodes[0]['then']), 1)

    def test_program_files_round_trip(self):
        commands = [
            {
                'type': 'Loop',
                'count': 2,
                'body': [{'type': 'SetOutput', 'name': 'gripper', 'value': True}],
            }
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'program.json'
            ProgramStore.save(path, commands)
            self.assertEqual(ProgramStore.load(path), commands)

    def test_sample_pick_place_program_loads_and_validates(self):
        from pathlib import Path

        path = Path(__file__).resolve().parents[1] / 'sample_pick_place.json'
        commands = ProgramStore.load(path)
        self.assertGreater(len(commands), 10)
        self.assertEqual(commands[0], {'type': 'MoveJ', 'waypoint': 'home'})
        self.assertIn('place', [command.get('waypoint') for command in commands])

    def test_reorders_duplicates_edits_and_deletes_commands(self):
        editor = ProgramEditor()
        editor.command_selector.setCurrentText('MoveJ')
        editor._add_root()
        editor.command_selector.setCurrentText('Wait')
        editor._add_root()

        editor.tree.setCurrentItem(editor.tree.topLevelItem(1))
        editor._move(-1)
        self.assertEqual([node['type'] for node in editor.nodes], ['Wait', 'MoveJ'])

        editor.tree.setCurrentItem(editor.tree.topLevelItem(1))
        editor._duplicate()
        self.assertEqual(len(editor.nodes), 3)
        editor.tree.setCurrentItem(editor.tree.topLevelItem(1))
        editor._selection_changed(editor.tree.currentItem(), None)
        editor._fields['waypoint'].setText('pick')
        editor._apply_parameters()
        self.assertEqual(editor.nodes[1]['waypoint'], 'pick')
        editor.tree.setCurrentItem(editor.tree.topLevelItem(1))
        editor._delete()
        self.assertEqual(len(editor.nodes), 2)


if __name__ == '__main__':
    unittest.main()
