import re
from threading import Lock
from time import monotonic, sleep

from six_joint_teach_pendant.program_engine import ProgramError


class SimulatedIo:
    INPUT_NAMES = ('plc_ready', 'part_present', 'cycle_permit')
    NAME_PATTERN = re.compile(r'^[A-Za-z][A-Za-z0-9_]{0,31}$')

    def __init__(self):
        self._lock = Lock()
        self._inputs = {name: False for name in self.INPUT_NAMES}
        self._outputs = {}
        self._gripper_closed = False

    def set_input(self, name, value):
        self._validate_name(name)
        if name not in self.INPUT_NAMES:
            raise ValueError(f'Unsupported simulated input: {name}')
        if not isinstance(value, bool):
            raise ValueError('Simulated input values must be boolean')
        with self._lock:
            self._inputs[name] = value

    def set_output(self, name, value):
        self._validate_name(name)
        if not isinstance(value, bool):
            raise ValueError('Simulated output values must be boolean')
        with self._lock:
            self._outputs[name] = value
            if name == 'gripper':
                self._gripper_closed = value

    def set_gripper(self, closed):
        self.set_output('gripper', closed)

    def input_value(self, name):
        with self._lock:
            if name not in self._inputs:
                raise ValueError(f'Unknown simulated input: {name}')
            return self._inputs[name]

    def snapshot(self):
        with self._lock:
            return {
                'inputs': dict(self._inputs),
                'outputs': dict(self._outputs),
                'gripper_closed': self._gripper_closed,
            }

    def wait_for_input(self, name, value, timeout, checkpoint):
        if name not in self.INPUT_NAMES:
            raise ProgramError(f'Unknown simulated input: {name}')
        deadline = monotonic() + timeout
        while True:
            checkpoint()
            if self.input_value(name) is value:
                return
            remaining = deadline - monotonic()
            if remaining <= 0.0:
                raise ProgramError(
                    f'Timed out waiting for simulated input {name}={value}'
                )
            sleep(min(0.05, remaining))

    @classmethod
    def _validate_name(cls, name):
        if not isinstance(name, str) or not cls.NAME_PATTERN.fullmatch(name):
            raise ValueError('I/O names must be 1-32 safe identifier characters')
