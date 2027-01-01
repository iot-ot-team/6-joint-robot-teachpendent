import tempfile
import unittest
from pathlib import Path

from six_joint_teach_pendant.waypoint_store import WaypointStore


class WaypointStoreTests(unittest.TestCase):
    def setUp(self):
        self.store = WaypointStore()
        self.waypoint = self.store.add(
            '  pick  ',
            [0.0] * 6,
            [0.2, 0.1, 0.3],
            [0.0, 0.0, 0.0, 2.0],
        )

    def test_normalizes_name_and_quaternion_and_supports_crud(self):
        self.assertEqual(self.waypoint.name, 'pick')
        self.assertEqual(self.waypoint.quaternion, (0.0, 0.0, 0.0, 1.0))

        updated = self.store.update(
            'pick', [0.1] * 6, [0.3, 0.2, 0.4], [0.0, 0.0, 0.0, 1.0]
        )
        self.assertEqual(updated.joint_positions, (0.1,) * 6)
        renamed = self.store.rename('pick', 'place')
        self.assertEqual(renamed.name, 'place')
        self.assertEqual(self.store.remove('place'), renamed)
        self.assertEqual(len(self.store), 0)

    def test_rejects_duplicate_and_invalid_values(self):
        with self.assertRaises(ValueError):
            self.store.add('pick', [0.0] * 6, [0.0] * 3, [0.0, 0.0, 0.0, 1.0])
        with self.assertRaises(ValueError):
            self.store.add('bad', [0.0] * 5, [0.0] * 3, [0.0, 0.0, 0.0, 1.0])
        with self.assertRaises(ValueError):
            self.store.add('bad', [6.283186] + [0.0] * 5, [0.0] * 3, [0.0, 0.0, 0.0, 1.0])
        with self.assertRaises(ValueError):
            self.store.add('bad', [0.0] * 6, [0.0] * 3, [0.0] * 4)

    def test_saves_and_loads_waypoints(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'waypoints.json'
            self.store.save(path)
            loaded = WaypointStore.load(path)

        self.assertEqual(len(loaded), 1)
        self.assertEqual(loaded.get('pick'), self.waypoint)


if __name__ == '__main__':
    unittest.main()
