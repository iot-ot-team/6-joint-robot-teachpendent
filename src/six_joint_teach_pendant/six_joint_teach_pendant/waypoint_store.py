import json
from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True)
class Waypoint:
    name: str
    joint_positions: tuple[float, ...]
    position: tuple[float, ...]
    quaternion: tuple[float, ...]


class WaypointStore:
    JOINT_COUNT = 6
    JOINT_LIMIT = 6.283185
    FORMAT_VERSION = 1

    def __init__(self):
        self._waypoints = {}

    def __len__(self):
        return len(self._waypoints)

    def __iter__(self):
        return iter(self._waypoints.values())

    def get(self, name):
        return self._waypoints[name]

    def add(self, name, joint_positions, position, quaternion):
        name = self._normalize_name(name)
        if name in self._waypoints:
            raise ValueError(f'Waypoint already exists: {name}')
        waypoint = self._create_waypoint(name, joint_positions, position, quaternion)
        self._waypoints[name] = waypoint
        return waypoint

    def update(self, name, joint_positions, position, quaternion):
        if name not in self._waypoints:
            raise ValueError(f'Unknown waypoint: {name}')
        waypoint = self._create_waypoint(
            name, joint_positions, position, quaternion
        )
        self._waypoints[name] = waypoint
        return waypoint

    def rename(self, old_name, new_name):
        if old_name not in self._waypoints:
            raise ValueError(f'Unknown waypoint: {old_name}')
        new_name = self._normalize_name(new_name)
        if new_name != old_name and new_name in self._waypoints:
            raise ValueError(f'Waypoint already exists: {new_name}')
        waypoint = self._waypoints.pop(old_name)
        renamed = Waypoint(
            new_name,
            waypoint.joint_positions,
            waypoint.position,
            waypoint.quaternion,
        )
        self._waypoints[new_name] = renamed
        return renamed

    def remove(self, name):
        try:
            return self._waypoints.pop(name)
        except KeyError as exc:
            raise ValueError(f'Unknown waypoint: {name}') from exc

    def save(self, path):
        payload = {
            'version': self.FORMAT_VERSION,
            'waypoints': [
                {
                    'name': waypoint.name,
                    'joint_positions': waypoint.joint_positions,
                    'position': waypoint.position,
                    'quaternion': waypoint.quaternion,
                }
                for waypoint in self._waypoints.values()
            ],
        }
        with open(path, 'w', encoding='utf-8') as output:
            json.dump(payload, output, indent=2)
            output.write('\n')

    @classmethod
    def load(cls, path):
        with open(path, encoding='utf-8') as source:
            payload = json.load(source)
        if not isinstance(payload, dict) or payload.get('version') != cls.FORMAT_VERSION:
            raise ValueError('Unsupported waypoint file format')
        records = payload.get('waypoints')
        if not isinstance(records, list):
            raise ValueError('Waypoint file must contain a waypoint list')

        store = cls()
        for record in records:
            if not isinstance(record, dict):
                raise ValueError('Waypoint records must be objects')
            try:
                store.add(
                    record['name'],
                    record['joint_positions'],
                    record['position'],
                    record['quaternion'],
                )
            except KeyError as exc:
                raise ValueError('Waypoint record is missing a required field') from exc
        return store

    @classmethod
    def _create_waypoint(cls, name, joint_positions, position, quaternion):
        joints = cls._finite_values(joint_positions, cls.JOINT_COUNT, 'joint positions')
        if any(abs(value) > cls.JOINT_LIMIT for value in joints):
            raise ValueError('Waypoint joint positions exceed the robot limits')
        position = cls._finite_values(position, 3, 'TCP position')
        quaternion = cls._finite_values(quaternion, 4, 'TCP quaternion')
        norm = sum(value * value for value in quaternion) ** 0.5
        if norm < 1e-6:
            raise ValueError('Waypoint TCP quaternion must be nonzero')
        quaternion = tuple(value / norm for value in quaternion)
        return Waypoint(name, joints, position, quaternion)

    @staticmethod
    def _finite_values(values, expected_length, label):
        try:
            normalized = tuple(float(value) for value in values)
        except (TypeError, ValueError) as exc:
            raise ValueError(f'{label} must contain numeric values') from exc
        if len(normalized) != expected_length:
            raise ValueError(f'{label} must contain {expected_length} values')
        if any(not isfinite(value) for value in normalized):
            raise ValueError(f'{label} must contain finite values')
        return normalized

    @staticmethod
    def _normalize_name(name):
        if not isinstance(name, str) or not name.strip():
            raise ValueError('Waypoint name cannot be empty')
        return name.strip()
