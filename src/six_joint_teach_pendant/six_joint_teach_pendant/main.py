import sys
from math import degrees, radians
from time import monotonic

from PySide6.QtCore import QEvent, Qt, QTimer
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDoubleSpinBox,
    QFileDialog,
    QGridLayout,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QListWidget,
    QMainWindow,
    QSlider,
    QTabWidget,
    QTextEdit,
    QVBoxLayout,
    QWidget,
    QPushButton,
)

from six_joint_teach_pendant.ros_worker import RosWorker
from six_joint_teach_pendant.waypoint_store import WaypointStore
from six_joint_teach_pendant.program_engine import ProgramEngine, ProgramError
from six_joint_teach_pendant.program_geometry import circular_arc
from six_joint_teach_pendant.program_editor import ProgramEditor
from six_joint_teach_pendant.simulated_io import SimulatedIo


class TeachPendant(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle('Six-Joint Virtual Teach Pendant')
        self.resize(1100, 720)

        self.ros_status = QLabel('ROS 2 starting...')
        self.ros_status.setObjectName('connectionStatus')
        self.robot_status = QLabel('Robot status: waiting for joint feedback')
        self._latest_joint_positions = {}
        self._latest_tcp_pose = None
        self._last_feedback_at = None
        self._motion_available = False
        self._motion_active = False
        self.motion_controls = []
        self.waypoint_edit_controls = []
        self.waypoint_store = WaypointStore()
        self._seed_pick_place_waypoints()
        self.program_nodes = []
        self.simulated_outputs = {}
        self.speed_slider = QSlider(Qt.Orientation.Horizontal)
        self.speed_slider.setRange(1, 100)
        self.speed_slider.setValue(20)
        self.speed_label = QLabel('20%')
        self.speed_slider.valueChanged.connect(
            lambda value: self.speed_label.setText(f'{value}%')
        )

        header = QHBoxLayout()
        header.addWidget(QLabel('Simulation'))
        header.addStretch()
        header.addWidget(QLabel('Speed'))
        header.addWidget(self.speed_slider, 1)
        header.addWidget(self.speed_label)
        header.addWidget(self.ros_status)

        self.tabs = QTabWidget()
        self.tabs.addTab(self._run_tab(), 'Run')
        self.tabs.addTab(self._program_tab(), 'Program')
        self.tabs.addTab(self._move_tab(), 'Move')
        self.tabs.addTab(self._installation_tab(), 'Installation')
        self.tabs.addTab(self._log_tab(), 'Log')

        central = QWidget()
        layout = QVBoxLayout(central)
        layout.addLayout(header)
        layout.addWidget(self.tabs)
        self.setCentralWidget(central)
        self.setStyleSheet(
            'QMainWindow { background: #20252b; color: #e7edf2; }'
            'QWidget { color: #e7edf2; }'
            'QTabWidget::pane { border: 1px solid #48515a; }'
            'QTabBar::tab { background: #303840; padding: 10px 18px; }'
            'QTabBar::tab:selected { background: #465563; }'
            'QPushButton { padding: 8px 16px; background: #3b4854; }'
            'QLabel#connectionStatus { padding: 6px; background: #34443a; }'
        )

        self.ros_worker = RosWorker()
        self.ros_worker.status_changed.connect(self.ros_status.setText)
        self.ros_worker.status_changed.connect(self._append_log)
        self.ros_worker.feedback_changed.connect(self._update_feedback)
        self.ros_worker.motion_available_changed.connect(
            self._set_motion_available
        )
        self.ros_worker.motion_state_changed.connect(self._set_motion_active)
        self.ros_worker.motion_finished.connect(self._motion_finished)
        self.ros_worker.start()
        self._program_speed_scale = 0.2
        self.program_engine = ProgramEngine(
            self._execute_program_motion,
            set_output=self._set_program_output,
            cancel_motion=self.ros_worker.cancel_motion,
            wait_for_input=self.ros_worker.wait_for_simulated_input,
        )
        QApplication.instance().installEventFilter(self)
        self._feedback_timer = QTimer(self)
        self._feedback_timer.timeout.connect(self._poll_worker_feedback)
        self._feedback_timer.timeout.connect(self._check_feedback_stale)
        self._feedback_timer.start(250)
        self._program_timer = QTimer(self)
        self._program_timer.timeout.connect(self._poll_program_state)
        self._program_timer.start(100)

    def _run_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.addWidget(self.robot_status)
        self.run_joint_feedback = QLabel('Joint angles: waiting for feedback')
        layout.addWidget(self.run_joint_feedback)
        self.program_state_label = QLabel('Program state: idle')
        layout.addWidget(self.program_state_label)

        controls = QHBoxLayout()
        self.play_button = QPushButton('Play')
        self.pause_button = QPushButton('Pause')
        self.stop_button = QPushButton('Stop')
        self.play_button.setEnabled(False)
        self.pause_button.setEnabled(False)
        self.stop_button.setEnabled(False)
        self.play_button.clicked.connect(self._play_program)
        self.pause_button.clicked.connect(self._pause_program)
        self.stop_button.clicked.connect(self._stop_program)
        for button in (self.play_button, self.pause_button, self.stop_button):
            controls.addWidget(button)
        controls.addStretch()
        layout.addLayout(controls)
        layout.addStretch()
        return page

    def _program_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        self.program_editor = ProgramEditor()
        self.program_editor.program_changed.connect(self._set_program_nodes)
        layout.addWidget(self.program_editor)
        return page

    def _set_program_nodes(self, nodes):
        self.program_nodes = nodes
        self._poll_program_state()

    def _move_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        self.move_subtabs = QTabWidget()
        self.move_subtabs.addTab(self._jog_page(), 'Jog')
        self.move_subtabs.addTab(self._planned_motion_page(), 'Plan')
        self.move_subtabs.addTab(self._waypoint_page(), 'Waypoints')
        layout.addWidget(self.move_subtabs)
        return page

    def _waypoint_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.addWidget(QLabel('Teach and manage robot waypoints'))
        self.waypoint_list = QListWidget()
        self.waypoint_list.currentItemChanged.connect(
            self._waypoint_selection_changed
        )
        layout.addWidget(self.waypoint_list)

        name_row = QHBoxLayout()
        name_row.addWidget(QLabel('Waypoint name'))
        self.waypoint_name = QLineEdit()
        name_row.addWidget(self.waypoint_name)
        layout.addLayout(name_row)

        edit_row = QHBoxLayout()
        self.teach_waypoint_button = QPushButton('Teach Current')
        self.teach_waypoint_button.clicked.connect(self._teach_waypoint)
        self.update_waypoint_button = QPushButton('Update from Current')
        self.update_waypoint_button.clicked.connect(self._update_waypoint)
        self.rename_waypoint_button = QPushButton('Rename')
        self.rename_waypoint_button.clicked.connect(self._rename_waypoint)
        self.delete_waypoint_button = QPushButton('Delete')
        self.delete_waypoint_button.clicked.connect(self._delete_waypoint)
        for button in (
            self.teach_waypoint_button,
            self.update_waypoint_button,
            self.rename_waypoint_button,
            self.delete_waypoint_button,
        ):
            edit_row.addWidget(button)
            self.waypoint_edit_controls.append(button)
        layout.addLayout(edit_row)

        motion_row = QHBoxLayout()
        self.movej_waypoint_button = QPushButton('MoveJ to Waypoint')
        self.movej_waypoint_button.clicked.connect(self._movej_waypoint)
        self.movel_waypoint_button = QPushButton('MoveL to Waypoint')
        self.movel_waypoint_button.clicked.connect(self._movel_waypoint)
        for button in (self.movej_waypoint_button, self.movel_waypoint_button):
            motion_row.addWidget(button)
            self.motion_controls.append(button)
        layout.addLayout(motion_row)

        file_row = QHBoxLayout()
        save_button = QPushButton('Save Waypoints')
        save_button.clicked.connect(self._save_waypoints)
        load_button = QPushButton('Load Waypoints')
        load_button.clicked.connect(self._load_waypoints)
        file_row.addWidget(save_button)
        file_row.addWidget(load_button)
        self.waypoint_edit_controls.append(load_button)
        layout.addLayout(file_row)
        self.waypoint_status = QLabel('No waypoints taught')
        layout.addWidget(self.waypoint_status)
        layout.addStretch()
        return page

    def _jog_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        self.move_joint_feedback = QLabel('Joint positions: awaiting feedback')
        self.move_tcp_feedback = QLabel('TCP pose: awaiting transform')
        layout.addWidget(self.move_joint_feedback)
        layout.addWidget(self.move_tcp_feedback)
        layout.addWidget(QLabel('Joint jog (hold a direction; release to stop)'))
        jog_grid = QGridLayout()
        self.jog_buttons = []
        for index, joint_name in enumerate(RosWorker.JOINT_NAMES):
            label = joint_name.removesuffix('_joint').replace('_', ' ')
            jog_grid.addWidget(QLabel(label), index, 0)
            for column, direction in ((1, -1), (2, 1)):
                button = QPushButton('-' if direction < 0 else '+')
                button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
                button.pressed.connect(
                    lambda name=joint_name, sign=direction: self._jog_pressed(name, sign)
                )
                button.released.connect(self._stop_jog)
                jog_grid.addWidget(button, index, column)
                self.jog_buttons.append(button)
        layout.addLayout(jog_grid)

        layout.addWidget(QLabel('Cartesian jog'))
        layout.addWidget(QLabel('Hold a direction to move; release to stop.'))
        frame_row = QHBoxLayout()
        frame_row.addWidget(QLabel('Command frame'))
        self.cartesian_frame_selector = QComboBox()
        self.cartesian_frame_selector.addItem('Base (base_link)', 'base_link')
        self.cartesian_frame_selector.addItem('Tool (tool0)', 'tool0')
        self.cartesian_frame_selector.currentIndexChanged.connect(
            lambda _index: self._stop_jog()
        )
        frame_row.addWidget(self.cartesian_frame_selector)
        frame_row.addStretch()
        layout.addLayout(frame_row)

        cartesian_grid = QGridLayout()
        self.cartesian_jog_buttons = []
        axes = (
            ('X', (1, 0, 0), (0, 0, 0)),
            ('Y', (0, 1, 0), (0, 0, 0)),
            ('Z', (0, 0, 1), (0, 0, 0)),
            ('Rx', (0, 0, 0), (1, 0, 0)),
            ('Ry', (0, 0, 0), (0, 1, 0)),
            ('Rz', (0, 0, 0), (0, 0, 1)),
        )
        for axis_index, (label, linear, angular) in enumerate(axes):
            column = axis_index * 3
            cartesian_grid.addWidget(QLabel(label), 0, column + 1)
            for offset, direction in ((0, -1), (2, 1)):
                button = QPushButton('-' if direction < 0 else '+')
                button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
                button.pressed.connect(
                    lambda linear=linear, angular=angular, sign=direction:
                    self._cartesian_jog_pressed(linear, angular, sign)
                )
                button.released.connect(self._stop_jog)
                cartesian_grid.addWidget(button, 1, column + offset)
                self.cartesian_jog_buttons.append(button)
        layout.addLayout(cartesian_grid)
        layout.addStretch()
        return page

    def _planned_motion_page(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.addWidget(QLabel('Planned motion'))

        self.home_button = QPushButton('Move to Home')
        self.home_button.clicked.connect(self._request_home_motion)
        layout.addWidget(self.home_button)
        self.motion_controls.append(self.home_button)

        layout.addWidget(QLabel('Absolute joint target'))
        joint_grid = QGridLayout()
        self.joint_target_boxes = []
        for index, joint_name in enumerate(RosWorker.JOINT_NAMES):
            row = index % 2
            column = index // 2
            joint_grid.addWidget(
                QLabel(joint_name.removesuffix('_joint').replace('_', ' ')),
                row,
                column * 2,
            )
            target = QDoubleSpinBox()
            target.setRange(-359.9, 359.9)
            target.setDecimals(1)
            target.setSingleStep(5.0)
            target.setSuffix('°')
            target.setToolTip('Absolute joint target in degrees')
            joint_grid.addWidget(target, row, column * 2 + 1)
            self.joint_target_boxes.append(target)
        layout.addLayout(joint_grid)

        self.joint_target_button = QPushButton('Plan & Move Joints')
        self.joint_target_button.clicked.connect(self._request_joint_motion)
        layout.addWidget(self.joint_target_button)
        self.motion_controls.append(self.joint_target_button)

        layout.addWidget(QLabel('Linear TCP offset from the current pose'))
        offset_grid = QGridLayout()
        self.cartesian_offset_boxes = []
        for index, axis in enumerate(('dX', 'dY', 'dZ')):
            offset_grid.addWidget(QLabel(axis), 0, index * 2)
            offset = QDoubleSpinBox()
            offset.setRange(-0.5, 0.5)
            offset.setDecimals(3)
            offset.setSingleStep(0.01)
            offset.setSuffix(' m')
            offset_grid.addWidget(offset, 0, index * 2 + 1)
            self.cartesian_offset_boxes.append(offset)
        layout.addLayout(offset_grid)

        self.cartesian_move_button = QPushButton('Plan Linear TCP Move')
        self.cartesian_move_button.clicked.connect(self._request_linear_motion)
        layout.addWidget(self.cartesian_move_button)
        self.motion_controls.append(self.cartesian_move_button)
        for button in self.motion_controls:
            button.setEnabled(False)
        layout.addStretch()
        return page

    def _installation_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        layout.addWidget(QLabel('Robot: six_joint_robot'))
        layout.addWidget(QLabel('Planning group: arm'))
        layout.addWidget(QLabel('Base frame: base_link    TCP frame: tool0'))
        layout.addWidget(QLabel('Simulation-only digital inputs'))
        self.simulated_input_boxes = {}
        for name in SimulatedIo.INPUT_NAMES:
            checkbox = QCheckBox(name)
            checkbox.toggled.connect(
                lambda value, input_name=name: self._set_simulated_input(
                    input_name, value
                )
            )
            self.simulated_input_boxes[name] = checkbox
            layout.addWidget(checkbox)
        self.gripper_button = QPushButton('Close simulated gripper')
        self.gripper_button.clicked.connect(self._toggle_simulated_gripper)
        layout.addWidget(self.gripper_button)
        self.io_feedback_label = QLabel('Simulated I/O: waiting for state')
        layout.addWidget(self.io_feedback_label)
        layout.addStretch()
        return page

    def _log_tab(self):
        page = QWidget()
        layout = QVBoxLayout(page)
        self.log_view = QTextEdit()
        self.log_view.setReadOnly(True)
        self.log_view.append('Virtual teach pendant started.')
        layout.addWidget(self.log_view)
        return page

    def _update_feedback(self, positions, pose):
        self._last_feedback_at = monotonic()
        self._latest_joint_positions = positions
        self._latest_tcp_pose = pose
        ordered_values = [
            f'{name.removesuffix("_joint")}: '
            f'{degrees(positions[name]):.1f}°'
            if name in positions else f'{name.removesuffix("_joint")}: --'
            for name in RosWorker.JOINT_NAMES
        ]
        joints = '    '.join(ordered_values)
        missing = [name for name in RosWorker.JOINT_NAMES if name not in positions]
        self.run_joint_feedback.setText(f'Joint angles: {joints}')
        self.move_joint_feedback.setText(f'Joint positions (deg): {joints}')
        if pose is None:
            self.move_tcp_feedback.setText('TCP pose: transform unavailable')
        else:
            x, y, z, roll, pitch, yaw = pose
            self.move_tcp_feedback.setText(
                f'TCP base_link -> tool0: X {x:.3f} m, Y {y:.3f} m, '
                f'Z {z:.3f} m, Rx {degrees(roll):.1f}°, '
                f'Ry {degrees(pitch):.1f}°, Rz {degrees(yaw):.1f}°'
            )
        self.robot_status.setText(
            'Robot status: incomplete joint feedback'
            if missing else 'Robot status: live'
        )

    def _set_motion_available(self, available):
        self._motion_available = available
        self._set_motion_active(False)

    def _set_motion_active(self, active):
        self._motion_active = active
        program_state = getattr(self, 'program_engine', None)
        program_busy = program_state is not None and program_state.state in (
            'running',
            'paused',
            'stopping',
        )
        enabled = self._motion_available and not active and not program_busy
        for button in self.motion_controls:
            button.setEnabled(enabled)

    def _motion_finished(self, _success, _message):
        self._set_motion_active(False)

    def _play_program(self):
        if not self.program_nodes:
            self.program_state_label.setText('Program state: no commands')
            return
        self.ros_worker.reset_pick_object()
        self.ros_worker.set_simulated_output('gripper', False)
        self._program_speed_scale = self.speed_slider.value() / 100.0
        try:
            if not self.program_engine.start(self.program_nodes):
                self.program_state_label.setText('Program state: already active')
        except ProgramError as exc:
            self.program_state_label.setText(f'Program state: invalid ({exc})')
        self._poll_program_state()

    def _pause_program(self):
        if self.program_engine.state == 'paused':
            self.program_engine.resume()
        else:
            self.program_engine.pause()
        self._poll_program_state()

    def _stop_program(self):
        self.program_engine.stop()
        self._poll_program_state()

    def _poll_program_state(self):
        state = self.program_engine.state
        current_node = self.program_engine.current_node
        detail = f' ({self.program_engine.error})' if self.program_engine.error else ''
        if current_node is not None:
            detail = f' — command {current_node}'
        active = state in ('running', 'paused', 'stopping')
        self.program_state_label.setText(f'Program state: {state}{detail}')
        self.program_editor.highlight(current_node)
        self.program_editor.setEnabled(not active)
        for button in self.waypoint_edit_controls:
            button.setEnabled(not active)
        self.gripper_button.setEnabled(not active)
        self._refresh_simulated_io()
        self.play_button.setEnabled(bool(self.program_nodes) and not active)
        self.pause_button.setEnabled(state in ('running', 'paused'))
        self.pause_button.setText('Resume' if state == 'paused' else 'Pause')
        self.stop_button.setEnabled(state in ('running', 'paused'))
        self._set_motion_active(self._motion_active)

    def _execute_program_motion(self, node):
        command = node['type']
        try:
            target = self.waypoint_store.get(node['waypoint'])
        except KeyError as exc:
            raise ProgramError(f'Unknown waypoint: {node["waypoint"]}') from exc

        if command == 'MoveC':
            try:
                via = self.waypoint_store.get(node['via'])
            except KeyError as exc:
                raise ProgramError(f'Unknown waypoint: {node["via"]}') from exc
            if (
                self._latest_tcp_pose is None
                or self._last_feedback_at is None
                or monotonic() - self._last_feedback_at > 1.0
                or self.ros_worker.tcp_quaternion is None
            ):
                raise ProgramError('MoveC requires fresh TCP feedback')
            points = circular_arc(
                self._latest_tcp_pose[:3],
                via.position,
                target.position,
                self.ros_worker.tcp_quaternion,
                via.quaternion,
                target.quaternion,
            )
            for position, quaternion in points:
                self.program_engine.checkpoint()
                if not self.ros_worker.move_linear(
                    position, quaternion, self._program_speed_scale
                ):
                    return False
                success, _message = self.ros_worker.wait_for_motion()
                if not success:
                    return False
            return True

        accepted = (
            self.ros_worker.move_to_joint_target(
                target.joint_positions, self._program_speed_scale
            )
            if command == 'MoveJ'
            else self.ros_worker.move_linear(
                target.position, target.quaternion, self._program_speed_scale
            )
        )
        if not accepted:
            return False
        success, _message = self.ros_worker.wait_for_motion()
        return success

    def _set_program_output(self, name, value):
        self.ros_worker.set_simulated_output(name, value)
        self.simulated_outputs[name] = value

    def _set_simulated_input(self, name, value):
        self.ros_worker.set_simulated_input(name, value)
        self._refresh_simulated_io()

    def _toggle_simulated_gripper(self):
        closed = not self.ros_worker.simulated_io_snapshot()['gripper_closed']
        self.ros_worker.set_simulated_output('gripper', closed)
        self.gripper_button.setText(
            'Open simulated gripper' if closed else 'Close simulated gripper'
        )
        self._refresh_simulated_io()

    def _refresh_simulated_io(self):
        if not hasattr(self, 'io_feedback_label'):
            return
        snapshot = self.ros_worker.simulated_io_snapshot()
        for name, value in snapshot['inputs'].items():
            checkbox = self.simulated_input_boxes[name]
            checkbox.blockSignals(True)
            checkbox.setChecked(value)
            checkbox.blockSignals(False)
        closed = snapshot['gripper_closed']
        self.gripper_button.setText(
            'Open simulated gripper' if closed else 'Close simulated gripper'
        )
        outputs = ', '.join(
            f'{name}={value}' for name, value in sorted(snapshot['outputs'].items())
        )
        self.io_feedback_label.setText(
            f"Simulated I/O | inputs: {snapshot['inputs']} | "
            f"gripper closed: {closed} | outputs: {outputs or 'none'}"
        )

    def _has_fresh_feedback(self):
        if self._last_feedback_at is None or monotonic() - self._last_feedback_at > 1.0:
            self.ros_status.setText('Motion rejected: robot feedback is stale')
            return False
        return True

    def _request_home_motion(self):
        if self._has_fresh_feedback():
            self.ros_worker.move_home(self.speed_slider.value() / 100.0)

    def _request_joint_motion(self):
        if not self._has_fresh_feedback():
            return
        positions = [radians(target.value()) for target in self.joint_target_boxes]
        self.ros_worker.move_to_joint_target(
            positions,
            self.speed_slider.value() / 100.0,
        )

    def _request_linear_motion(self):
        if not self._has_fresh_feedback() or self._latest_tcp_pose is None:
            self.ros_status.setText('Motion rejected: TCP feedback is unavailable')
            return
        quaternion = self.ros_worker.tcp_quaternion
        if quaternion is None:
            self.ros_status.setText('Motion rejected: TCP orientation is unavailable')
            return
        offsets = [box.value() for box in self.cartesian_offset_boxes]
        if not any(offsets):
            self.ros_status.setText('Enter a nonzero TCP offset before planning')
            return
        position = tuple(
            self._latest_tcp_pose[index] + offsets[index]
            for index in range(3)
        )
        self.ros_worker.move_linear(
            position,
            quaternion,
            self.speed_slider.value() / 100.0,
        )

    def _waypoint_selection_changed(self, current, _previous):
        if current is not None:
            self.waypoint_name.setText(current.text())

    def _seed_pick_place_waypoints(self):
        quaternion = (0.9108023242895531, 0.41284071937246847,
                      0.001155127305618173, -0.0005763485737203604)
        waypoints = (
            ('home', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
             (-0.5826923841204807, -0.41141493009656044, 0.20833254130629925),
             quaternion),
            ('approach_pick', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
             (-0.391, -0.411, 0.16), quaternion),
            ('pick', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
             (-0.391, -0.411, 0.09), quaternion),
            ('retreat_pick', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
             (-0.391, -0.411, 0.18), quaternion),
            ('approach_place', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
             (-0.25, -0.411, 0.16), quaternion),
            ('place', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
             (-0.25, -0.411, 0.09), quaternion),
            ('retreat_place', (0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
             (-0.25, -0.411, 0.18), quaternion),
        )
        for name, joints, position, orientation in waypoints:
            try:
                self.waypoint_store.add(name, joints, position, orientation)
            except ValueError:
                pass

    def _current_waypoint_feedback(self):
        if not self._has_fresh_feedback() or self._latest_tcp_pose is None:
            self.waypoint_status.setText('Fresh joint and TCP feedback is required')
            return None
        quaternion = self.ros_worker.tcp_quaternion
        if quaternion is None:
            self.waypoint_status.setText('TCP orientation is unavailable')
            return None
        if any(
            name not in self._latest_joint_positions
            for name in RosWorker.JOINT_NAMES
        ):
            self.waypoint_status.setText('Complete joint feedback is required')
            return None
        joint_positions = tuple(
            self._latest_joint_positions[name] for name in RosWorker.JOINT_NAMES
        )
        position = self._latest_tcp_pose[:3]
        return joint_positions, position, quaternion

    def _teach_waypoint(self):
        feedback = self._current_waypoint_feedback()
        if feedback is None:
            return
        try:
            waypoint = self.waypoint_store.add(
                self.waypoint_name.text(), *feedback
            )
        except ValueError as exc:
            self.waypoint_status.setText(str(exc))
            return
        self._refresh_waypoints(waypoint.name)
        self.waypoint_status.setText(f'Taught waypoint: {waypoint.name}')

    def _update_waypoint(self):
        name = self._selected_waypoint_name()
        feedback = self._current_waypoint_feedback()
        if name is None or feedback is None:
            return
        try:
            self.waypoint_store.update(name, *feedback)
        except ValueError as exc:
            self.waypoint_status.setText(str(exc))
            return
        self.waypoint_status.setText(f'Updated waypoint: {name}')

    def _rename_waypoint(self):
        name = self._selected_waypoint_name()
        if name is None:
            self.waypoint_status.setText('Select a waypoint to rename')
            return
        try:
            waypoint = self.waypoint_store.rename(name, self.waypoint_name.text())
        except ValueError as exc:
            self.waypoint_status.setText(str(exc))
            return
        self._refresh_waypoints(waypoint.name)
        self.waypoint_status.setText(f'Renamed waypoint to: {waypoint.name}')

    def _delete_waypoint(self):
        name = self._selected_waypoint_name()
        if name is None:
            self.waypoint_status.setText('Select a waypoint to delete')
            return
        self.waypoint_store.remove(name)
        self._refresh_waypoints()
        self.waypoint_status.setText(f'Deleted waypoint: {name}')

    def _movej_waypoint(self):
        waypoint = self._selected_waypoint()
        if waypoint is None or not self._has_fresh_feedback():
            return
        self.ros_worker.move_to_joint_target(
            waypoint.joint_positions,
            self.speed_slider.value() / 100.0,
        )

    def _movel_waypoint(self):
        waypoint = self._selected_waypoint()
        if waypoint is None or not self._has_fresh_feedback():
            return
        self.ros_worker.move_linear(
            waypoint.position,
            waypoint.quaternion,
            self.speed_slider.value() / 100.0,
        )

    def _selected_waypoint_name(self):
        item = self.waypoint_list.currentItem()
        return None if item is None else item.text()

    def _selected_waypoint(self):
        name = self._selected_waypoint_name()
        if name is None:
            self.waypoint_status.setText('Select a waypoint first')
            return None
        return self.waypoint_store.get(name)

    def _refresh_waypoints(self, selected_name=None):
        self.waypoint_list.clear()
        for waypoint in self.waypoint_store:
            self.waypoint_list.addItem(waypoint.name)
            if waypoint.name == selected_name:
                self.waypoint_list.setCurrentRow(self.waypoint_list.count() - 1)
        if selected_name is None and len(self.waypoint_store) == 0:
            self.waypoint_name.clear()

    def _save_waypoints(self):
        path, _ = QFileDialog.getSaveFileName(
            self, 'Save waypoints', '', 'JSON files (*.json)'
        )
        if not path:
            return
        try:
            self.waypoint_store.save(path)
        except OSError as exc:
            self.waypoint_status.setText(f'Could not save waypoints: {exc}')
            return
        self.waypoint_status.setText(f'Saved waypoints to {path}')

    def _load_waypoints(self):
        path, _ = QFileDialog.getOpenFileName(
            self, 'Load waypoints', '', 'JSON files (*.json)'
        )
        if not path:
            return
        try:
            self.waypoint_store = WaypointStore.load(path)
        except (OSError, ValueError) as exc:
            self.waypoint_status.setText(f'Could not load waypoints: {exc}')
            return
        self._refresh_waypoints()
        self.waypoint_status.setText(
            f'Loaded {len(self.waypoint_store)} waypoints from {path}'
        )

    def _check_feedback_stale(self):
        if self._last_feedback_at is None:
            return
        if monotonic() - self._last_feedback_at > 1.0:
            self.robot_status.setText('Robot status: STALE feedback')

    def _poll_worker_feedback(self):
        positions = dict(getattr(self.ros_worker, '_joint_positions', {}))
        pose = self.ros_worker.tcp_pose
        if positions or pose is not None:
            self._update_feedback(positions, pose)

    def _append_log(self, message):
        self.log_view.append(message)

    def _jog_pressed(self, joint_name, direction):
        velocity = direction * self.speed_slider.value() / 100.0
        self.ros_status.setText('Starting MoveIt Servo...')
        self.ros_worker.set_joint_jog(joint_name, velocity)

    def _cartesian_jog_pressed(self, linear, angular, direction):
        scale = direction * self.speed_slider.value() / 100.0
        linear_command = tuple(scale * component for component in linear)
        angular_command = tuple(scale * component for component in angular)
        self.ros_status.setText('Starting MoveIt Servo...')
        self.ros_worker.set_cartesian_jog(
            linear_command,
            angular_command,
            self.cartesian_frame_selector.currentData(),
        )

    def _stop_jog(self):
        if hasattr(self, 'ros_worker'):
            self.ros_worker.stop_jog()

    def eventFilter(self, watched, event):
        if event.type() == QEvent.Type.ApplicationDeactivate:
            self._stop_jog()
        return super().eventFilter(watched, event)

    def closeEvent(self, event):
        self._stop_jog()
        if self.ros_worker.stop():
            event.accept()
        else:
            event.ignore()


def main(args=None):
    app = QApplication(sys.argv if args is None else args)
    window = TeachPendant()
    window.show()
    return app.exec()
