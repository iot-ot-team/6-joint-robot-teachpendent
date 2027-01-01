from copy import deepcopy
from math import isfinite
from threading import Event, Lock, Thread
from time import monotonic


class ProgramError(Exception):
    pass


class ProgramEngine:
    MOTION_NODES = {'MoveJ', 'MoveL', 'MoveC'}
    COMPARISON_OPERATORS = {'==', '!=', '>', '>=', '<', '<='}
    MAX_LOOP_COUNT = 1000
    MAX_WAIT_SECONDS = 3600.0

    def __init__(
        self,
        execute_motion,
        state_changed=None,
        set_output=None,
        cancel_motion=None,
        wait_for_input=None,
    ):
        self._execute_motion = execute_motion
        self._state_changed = state_changed or (lambda _state, _node, _error: None)
        self._set_output = set_output or (lambda _name, _value: None)
        self._cancel_motion = cancel_motion or (lambda: None)
        self._wait_for_input = wait_for_input
        self._lock = Lock()
        self._resume_event = Event()
        self._resume_event.set()
        self._stop_event = Event()
        self._thread = None
        self._state = 'idle'
        self._current_node = None
        self._error = None
        self.variables = {}
        self.outputs = {}

    @property
    def state(self):
        with self._lock:
            return self._state

    @property
    def current_node(self):
        with self._lock:
            return self._current_node

    @property
    def error(self):
        with self._lock:
            return self._error

    def start(self, nodes):
        validated = self.validate(nodes)
        with self._lock:
            if self._thread is not None and self._thread.is_alive():
                return False
            self._stop_event.clear()
            self._resume_event.set()
            self._current_node = None
            self._error = None
            self.variables.clear()
            self.outputs.clear()
            self._state = 'running'
            self._thread = Thread(
                target=self._run,
                args=(validated,),
                name='teach-pendant-program',
                daemon=True,
            )
            self._thread.start()
        self._state_changed('running', None, None)
        return True

    def pause(self):
        with self._lock:
            if self._state != 'running':
                return False
            self._state = 'paused'
            self._resume_event.clear()
            current_node = self._current_node
        self._state_changed('paused', current_node, None)
        return True

    def resume(self):
        with self._lock:
            if self._state != 'paused':
                return False
            self._state = 'running'
            self._resume_event.set()
            current_node = self._current_node
        self._state_changed('running', current_node, None)
        return True

    def stop(self):
        with self._lock:
            if self._state not in ('running', 'paused'):
                return False
            self._stop_event.set()
            self._resume_event.set()
            current_node = self._current_node
        self._cancel_motion()
        self._state_changed('stopping', current_node, None)
        return True

    def wait(self, timeout=None):
        with self._lock:
            thread = self._thread
        if thread is None:
            return True
        thread.join(timeout)
        return not thread.is_alive()

    def checkpoint(self):
        self._checkpoint()

    @classmethod
    def validate(cls, nodes):
        if not isinstance(nodes, list):
            raise ProgramError('A program must be a list of command nodes')
        return deepcopy(cls._validate_nodes(nodes))

    @classmethod
    def _validate_nodes(cls, nodes):
        validated = []
        for node in nodes:
            if not isinstance(node, dict):
                raise ProgramError('Program command nodes must be objects')
            command = node.get('type')
            if command in cls.MOTION_NODES:
                cls._require_name(node, 'waypoint')
                if command == 'MoveC':
                    cls._require_name(node, 'via')
            elif command == 'Wait':
                duration = node.get('duration')
                if (
                    not isinstance(duration, (int, float))
                    or isinstance(duration, bool)
                    or not isfinite(duration)
                    or not 0.0 <= duration <= cls.MAX_WAIT_SECONDS
                ):
                    raise ProgramError('Wait duration must be between 0 and 3600 seconds')
            elif command == 'WaitInput':
                cls._require_name(node, 'name')
                if not isinstance(node.get('value'), bool):
                    raise ProgramError('WaitInput value must be boolean')
                timeout = node.get('timeout')
                if (
                    not isinstance(timeout, (int, float))
                    or isinstance(timeout, bool)
                    or not isfinite(timeout)
                    or not 0.0 < timeout <= cls.MAX_WAIT_SECONDS
                ):
                    raise ProgramError(
                        'WaitInput timeout must be greater than zero and at most 3600 seconds'
                    )
            elif command == 'SetOutput':
                cls._require_name(node, 'name')
                if not isinstance(node.get('value'), bool):
                    raise ProgramError('SetOutput value must be boolean')
            elif command == 'SetVariable':
                cls._require_name(node, 'name')
                if not isinstance(node.get('value'), (str, int, float, bool, type(None))):
                    raise ProgramError('Variable value must be a JSON scalar')
                if isinstance(node.get('value'), float) and not isfinite(node['value']):
                    raise ProgramError('Variable value must be finite')
            elif command == 'Loop':
                count = node.get('count')
                if (
                    not isinstance(count, int)
                    or isinstance(count, bool)
                    or not 1 <= count <= cls.MAX_LOOP_COUNT
                ):
                    raise ProgramError('Loop count must be between 1 and 1000')
                node = dict(node, body=cls._validate_nodes(node.get('body')))
            elif command == 'If':
                cls._require_name(node, 'variable')
                if node.get('operator') not in cls.COMPARISON_OPERATORS:
                    raise ProgramError('If node has an unsupported comparison operator')
                if 'value' not in node:
                    raise ProgramError('If node requires a comparison value')
                node = dict(
                    node,
                    then=cls._validate_nodes(node.get('then')),
                    **{'else': cls._validate_nodes(node.get('else', []))},
                )
            else:
                raise ProgramError(f'Unsupported program command: {command}')
            validated.append(node)
        return validated

    @staticmethod
    def _require_name(node, field):
        value = node.get(field)
        if not isinstance(value, str) or not value.strip():
            raise ProgramError(f'{node.get("type")} requires a non-empty {field}')

    def _run(self, nodes):
        try:
            self._execute_nodes(nodes)
            self._set_state('stopped' if self._stop_event.is_set() else 'completed')
        except Exception as exc:
            if self._stop_event.is_set():
                self._set_state('stopped')
            else:
                self._set_state('fault', str(exc))

    def _execute_nodes(self, nodes, prefix=''):
        for index, node in enumerate(nodes):
            self._checkpoint()
            path = f'{prefix}{index}'
            self._set_current_node(path)
            command = node['type']
            if command in self.MOTION_NODES:
                if not self._execute_motion(node):
                    raise ProgramError(f'{command} failed at node {path}')
            elif command == 'Wait':
                self._wait(node['duration'])
            elif command == 'WaitInput':
                if self._wait_for_input is None:
                    raise ProgramError('WaitInput has no simulated I/O provider')
                self._wait_for_input(
                    node['name'], node['value'], node['timeout'], self._checkpoint
                )
            elif command == 'SetOutput':
                value = node['value']
                self._set_output(node['name'], value)
                self.outputs[node['name']] = value
            elif command == 'SetVariable':
                self.variables[node['name']] = node['value']
            elif command == 'Loop':
                for loop_index in range(node['count']):
                    self._execute_nodes(node['body'], f'{path}.{loop_index}.')
            elif command == 'If':
                branch_name = 'then' if self._condition(node) else 'else'
                self._execute_nodes(node[branch_name], f'{path}.{branch_name}.')
            self._checkpoint()

    def _condition(self, node):
        if node['variable'] not in self.variables:
            raise ProgramError(f'If references unknown variable: {node["variable"]}')
        left = self.variables[node['variable']]
        right = node['value']
        operators = {
            '==': lambda: left == right,
            '!=': lambda: left != right,
            '>': lambda: left > right,
            '>=': lambda: left >= right,
            '<': lambda: left < right,
            '<=': lambda: left <= right,
        }
        try:
            return operators[node['operator']]()
        except TypeError as exc:
            raise ProgramError('If comparison values are incompatible') from exc

    def _wait(self, duration):
        deadline = monotonic() + duration
        while True:
            self._checkpoint()
            remaining = deadline - monotonic()
            if remaining <= 0.0:
                return
            self._stop_event.wait(min(remaining, 0.05))

    def _checkpoint(self):
        while not self._resume_event.wait(0.05):
            if self._stop_event.is_set():
                raise ProgramError('Program stopped')
        if self._stop_event.is_set():
            raise ProgramError('Program stopped')

    def _set_current_node(self, node):
        with self._lock:
            self._current_node = node
            state = self._state
        self._state_changed(state, node, None)

    def _set_state(self, state, error=None):
        with self._lock:
            self._state = state
            self._current_node = None
            self._error = error
        self._state_changed(state, None, error)
