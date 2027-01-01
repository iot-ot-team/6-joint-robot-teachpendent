import unittest
from pathlib import Path


class GripperModelTests(unittest.TestCase):
    def setUp(self):
        self.root = Path(__file__).resolve().parents[3]

    def test_robot_description_contains_gripper_and_detachable_joint(self):
        urdf = (
            self.root / 'src/six_joint_description/urdf/six_joint_robot.urdf.xacro'
        ).read_text(encoding='utf-8')

        self.assertIn('part_gripper.stl', urdf)
        self.assertIn('gripper_fixed_joint', urdf)
        self.assertIn(
            '0.594643859 0.397720703 -0.163842197',
            urdf,
        )
        self.assertIn(
            '<origin xyz="0 0 0" rpy="0 0 0"/>',
            urdf,
        )
        self.assertIn('ignition-gazebo-detachable-joint-system', urdf)
        self.assertIn('<parent_link>wrist_3_link</parent_link>', urdf)
        self.assertIn('<child_model>pick_object</child_model>', urdf)

    def test_srdf_disables_gripper_wrist_collisions(self):
        srdf = (
            self.root
            / 'src/six_joint_moveit_config/config/six_joint_robot.srdf'
        ).read_text(encoding='utf-8')

        self.assertIn('link1="gripper_link" link2="wrist_1_link"', srdf)
        self.assertIn('link1="gripper_link" link2="wrist_2_link"', srdf)
        self.assertIn('link1="gripper_link" link2="wrist_3_link"', srdf)

    def test_gazebo_launch_spawns_object_and_bridges_topics(self):
        launch = (
            self.root / 'src/six_joint_bringup/launch/gazebo.launch.py'
        ).read_text(encoding='utf-8')
        sdf = (
            self.root / 'src/six_joint_bringup/config/pick_object.sdf'
        ).read_text(encoding='utf-8')

        self.assertIn('spawn_pick_object', launch)
        self.assertIn('/pick_object/attach', launch)
        self.assertIn('/pick_object/detach', launch)
        self.assertIn('ignition.msgs.StringMsg', launch)
        self.assertIn('pick_object', sdf)
        self.assertIn('<size>0.06 0.06 0.06</size>', sdf)


if __name__ == '__main__':
    unittest.main()
