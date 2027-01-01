from math import asin, atan2, isfinite
import subprocess
from threading import Event, Lock, Thread
from time import monotonic

from PySide6.QtCore import QThread, Signal

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from control_msgs.msg import JointJog
from controller_manager_msgs.srv import SwitchController
from geometry_msgs.msg import TwistStamped
from pymoveit2 import MoveIt2
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from six_joint_teach_pendant.simulated_io import SimulatedIo


class RosWorker(QThread):
    status_changed = Signal(str)
    feedback_changed = Signal(object, object)
    motion_available_changed = Signal(bool)
    motion_state_changed = Signal(bool)
    motion_finished = Signal(bool, str)

    JOINT_NAMES = (
        'shoulder_pan_joint',
        'shoulder_lift_joint',
        'elbow_joint',
        'wrist_1_joint',
        'wrist_2_joint',
        'wrist_3_joint',
    )

    def __init__(self):
        super().__init__()
        self._executor = None
        self._stop_requested = Event()
        self._joint_positions = {}
        self._tcp_quaternion = None
        self._tcp_pose = None
        self._last_transform_error = None
        self._jog_lock = Lock()
        self._motion_lock = Lock()
        self._motion_done = Event()
        self._motion_done.set()
        self._motion_cancel_requested = Event()
        self._motion_result = (False, 'No planned motion has completed')
        self._simulated_io = SimulatedIo()
        self._moveit = None
        self._motion_active = False
        self._motion_thread = None
        self._joint_jog_publisher = None
        self._twist_publisher = None
        self._velocity_command_publisher = None
        self._servo_start_client = None
        self._gripper_state_publisher = None
        self._gripper_attach_publisher = None
        self._gripper_detach_publisher = None
        self._switch_controller_client = None
        self._requested_jog = None
        self._requested_cartesian_jog = None
        self._last_jog_joint = None
        self._last_jog_kind = None
        self._last_cartesian_frame = 'base_link'
        self._halt_messages_remaining = 0
        self._servo_active = False
        self._servo_start_pending = False
        self._servo_unavailable_reported = False
        self._jog_controller_active = False
        self._controller_switch_pending = False
        self._controller_switch_retry_after = 0.0
        self._controller_switch_unavailable_reported = False

    def run(self):
        try:
            if not rclpy.ok():
                rclpy.init()

            node = rclpy.create_node(
                'six_joint_teach_pendant',
                parameter_overrides=[
                    Parameter('use_sim_time', Parameter.Type.BOOL, True)
                ],
            )
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(
                self._tf_buffer, node, spin_thread=False
            )
            node.create_subscription(
                JointState,
                '/joint_states',
                self._joint_state_callback,
                qos_profile_sensor_data,
            )
            node.create_timer(0.1, lambda: self._publish_feedback(node))
            self._joint_jog_publisher = node.create_publisher(
                JointJog, '/servo_node/delta_joint_cmds', 10
            )
            self._twist_publisher = node.create_publisher(
                TwistStamped, '/servo_node/delta_twist_cmds', 10
            )
            self._velocity_command_publisher = node.create_publisher(
                Float64MultiArray,
                '/joint_velocity_controller/commands',
                10,
            )
            self._servo_start_client = node.create_client(
                Trigger, '/servo_node/start_servo'
            )
            self._gripper_state_publisher = node.create_publisher(
                Bool, '/teach_pendant/simulated_io/gripper_state', 10
            )
            self._gripper_attach_publisher = node.create_publisher(
                Empty, '/pick_object/attach', 10
            )
            self._gripper_detach_publisher = node.create_publisher(
                Empty, '/pick_object/detach', 10
            )
            node.create_service(
                SetBool,
                '/teach_pendant/simulated_io/gripper_command',
                self._simulated_gripper_callback,
            )
            node.create_timer(0.1, self._publish_gripper_state)
            node.create_subscription(
                String,
                '/pick_object/state',
                self._gazebo_gripper_state_callback,
                10,
            )
            node.create_timer(0.25, lambda: self._follow_gazebo_gripper())
            self._switch_controller_client = node.create_client(
                SwitchController, '/controller_manager/switch_controller'
            )
            self._moveit = MoveIt2(
                node=node,
                joint_names=list(self.JOINT_NAMES),
                base_link_name='base_link',
                end_effector_name='tool0',
                group_name='arm',
                ignore_new_calls_while_executing=True,
            )
            node.create_timer(0.01, lambda: self._publish_joint_jog(node))
            self._executor = SingleThreadedExecutor()
            self._executor.add_node(node)
            self.motion_available_changed.emit(True)
            self.status_changed.emit('ROS 2 connected')
            if not self._stop_requested.is_set():
                self._executor.spin()
            self._executor.remove_node(node)
            if self._moveit is not None:
                self._moveit.destroy()
                self._moveit = None
            node.destroy_node()
        except Exception as exc:
            self.status_changed.emit(f'ROS 2 error: {exc}')
        finally:
            if self._moveit is not None:
                self._moveit.destroy()
                self._moveit = None
            self.motion_available_changed.emit(False)
            self._executor = None
            if rclpy.ok():
                rclpy.shutdown()

    def _joint_state_callback(self, message):
        self._joint_positions = dict(zip(message.name, message.position))

    def set_joint_jog(self, joint_name, velocity):
        if joint_name not in self.JOINT_NAMES:
            raise ValueError(f'Unknown joint for jog: {joint_name}')
        if not -1.0 <= velocity <= 1.0:
            raise ValueError('Unitless joint jog velocity must be within [-1, 1]')
        with self._jog_lock:
            self._requested_jog = (joint_name, velocity)
            self._requested_cartesian_jog = None
            self._last_jog_joint = joint_name
            self._last_jog_kind = 'joint'
            self._halt_messages_remaining = 0

    def set_cartesian_jog(self, linear, angular, frame_id):
        linear = tuple(linear)
        angular = tuple(angular)
        if frame_id not in ('base_link', 'tool0'):
            raise ValueError(f'Unsupported Cartesian jog frame: {frame_id}')
        if len(linear) != 3 or len(angular) != 3:
            raise ValueError('Cartesian linear and angular commands must have 3 axes')
        if any(
            not isfinite(value) or abs(value) > 1.0
            for value in linear + angular
        ):
            raise ValueError('Unitless Cartesian jog values must be within [-1, 1]')

        with self._jog_lock:
            self._requested_jog = None
            self._requested_cartesian_jog = (linear, angular, frame_id)
            self._last_jog_joint = None
            self._last_jog_kind = 'cartesian'
            self._last_cartesian_frame = frame_id
            self._halt_messages_remaining = 0

    @property
    def tcp_quaternion(self):
        return self._tcp_quaternion

    @property
    def tcp_pose(self):
        return self._tcp_pose

    def move_to_joint_target(self, joint_positions, speed_scale):
        joint_positions = tuple(joint_positions)
        if len(joint_positions) != len(self.JOINT_NAMES):
            raise ValueError('A joint target must contain all six joint positions')
        if any(
            not isfinite(value) or not -6.283185 <= value <= 6.283185
            for value in joint_positions
        ):
            raise ValueError('Joint targets must be finite and within +/-360 degrees')
        self._validate_speed_scale(speed_scale)
        return self._submit_motion('joint target', joint_positions, speed_scale)

    def move_home(self, speed_scale):
        self._validate_speed_scale(speed_scale)
        return self._submit_motion(
            'home', (0.0,) * len(self.JOINT_NAMES), speed_scale
        )

    def move_linear(self, position, quaternion, speed_scale):
        position = tuple(position)
        quaternion = tuple(quaternion)
        if len(position) != 3 or len(quaternion) != 4:
            raise ValueError('A Cartesian target requires XYZ and XYZW values')
        if any(not isfinite(value) for value in position + quaternion):
            raise ValueError('Cartesian target values must be finite')
        norm = sum(value * value for value in quaternion) ** 0.5
        if norm < 1e-6:
            raise ValueError('Cartesian target orientation must be a valid quaternion')
        quaternion = tuple(value / norm for value in quaternion)
        self._validate_speed_scale(speed_scale)
        return self._submit_motion(
            'linear TCP target', (position, quaternion), speed_scale
        )

    @staticmethod
    def _validate_speed_scale(speed_scale):
        if not isfinite(speed_scale) or not 0.01 <= speed_scale <= 1.0:
            raise ValueError('Motion speed scale must be within [0.01, 1.0]')

    def _submit_motion(self, kind, target, speed_scale):
        with self._motion_lock:
            if self._moveit is None:
                self.status_changed.emit('MoveIt planning is unavailable')
                return False
            if self._motion_active:
                self.status_changed.emit('Motion already active; new request rejected')
                return False
            self._motion_active = True
            self._motion_result = (False, 'Planned motion is still running')
            self._motion_done.clear()
            self._motion_cancel_requested.clear()
            self.motion_state_changed.emit(True)
            self._motion_thread = Thread(
                target=self._execute_planned_motion,
                args=(kind, target, speed_scale),
                name='teach-pendant-motion',
                daemon=True,
            )
            self._motion_thread.start()
        return True

    def _execute_planned_motion(self, kind, target, speed_scale):
        success = False
        label = kind.capitalize()
        try:
            self.status_changed.emit(f'Planning {kind}...')
            self._moveit.max_velocity = speed_scale
            self._moveit.max_acceleration = speed_scale
            if kind in ('joint target', 'home'):
                accepted = self._moveit.move_to_configuration(
                    joint_positions=list(target),
                    joint_names=list(self.JOINT_NAMES),
                    tolerance=0.01,
                    timeout_sec=20.0,
                )
            else:
                position, quaternion = target
                accepted = self._moveit.move_to_pose(
                    position=position,
                    quat_xyzw=quaternion,
                    target_link='tool0',
                    frame_id='base_link',
                    cartesian=True,
                    cartesian_max_step=0.005,
                    cartesian_fraction_threshold=0.99,
                    timeout_sec=20.0,
                )

            if self._motion_cancel_requested.is_set():
                self._moveit.cancel_execution()
                success = False
                message = f'{label} canceled'
            elif not accepted:
                failure = self._moveit.last_failure()
                message = f'{label} was rejected'
                if failure:
                    message = f'{message}: {failure}'
            else:
                self.status_changed.emit(f'Executing {kind}...')
                success = self._moveit.wait_until_executed(
                    timeout_sec=60.0,
                    cancel_on_timeout=True,
                )
                failure = self._moveit.last_failure()
                message = f'{label} completed' if success else f'{label} failed'
                if not success and failure:
                    message = f'{message}: {failure}'
        except Exception as exc:
            message = f'{label} failed: {exc}'
        finally:
            with self._motion_lock:
                self._motion_active = False
                self._motion_thread = None
                self._motion_result = (success, message)
                self._motion_done.set()
            self.motion_state_changed.emit(False)
            self.motion_finished.emit(success, message)
            self.status_changed.emit(message)

    def cancel_motion(self):
        with self._motion_lock:
            if not self._motion_active or self._moveit is None:
                return False
            self._motion_cancel_requested.set()
            self._moveit.cancel_execution()
            return True

    def wait_for_motion(self, timeout=65.0):
        if not self._motion_done.wait(timeout):
            self.cancel_motion()
            return False, 'Planned motion wait timed out'
        with self._motion_lock:
            return self._motion_result

    def set_simulated_output(self, name, value):
        self._simulated_io.set_output(name, value)
        if name == 'gripper':
            self._publish_gripper_state()
            self._publish_gazebo_gripper_command(value)

    def reset_pick_object(self):
        self._set_pick_object_pose(
            (-0.391, -0.411, 0.030),
            (0.0, 0.0, 0.0, 1.0),
        )

    def _set_pick_object_pose(self, position, orientation):
        x, y, z = position
        qx, qy, qz, qw = orientation
        request = (
            'name: "pick_object" '
            f'position: {{x: {x:.4f} y: {y:.4f} z: {z:.4f}}} '
            f'orientation: {{x: {qx:.6f} y: {qy:.6f} '
            f'z: {qz:.6f} w: {qw:.6f}}}'
        )
        try:
            subprocess.run(
                [
                    'ign',
                    'service',
                    '-s',
                    '/world/empty/set_pose',
                    '--reqtype',
                    'ignition.msgs.Pose',
                    '--reptype',
                    'ignition.msgs.Boolean',
                    '--timeout',
                    '1000',
                    '--req',
                    request,
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=2.0,
                check=False,
            )
        except (FileNotFoundError, subprocess.TimeoutExpired):
            pass

    def set_simulated_input(self, name, value):
        self._simulated_io.set_input(name, value)

    def wait_for_simulated_input(self, name, value, timeout, checkpoint):
        self._simulated_io.wait_for_input(name, value, timeout, checkpoint)

    def simulated_io_snapshot(self):
        return self._simulated_io.snapshot()

    def _simulated_gripper_callback(self, request, response):
        try:
            self._simulated_io.set_gripper(request.data)
        except ValueError as exc:
            response.success = False
            response.message = str(exc)
            return response
        response.success = True
        response.message = 'Simulated gripper state updated'
        self._publish_gripper_state()
        self._publish_gazebo_gripper_command(request.data)
        return response

    def _publish_gazebo_gripper_command(self, closed):
        publisher = (
            self._gripper_attach_publisher
            if closed
            else self._gripper_detach_publisher
        )
        if publisher is None:
            return
        try:
            publisher.publish(Empty())
        except RCLError:
            pass
        if not closed:
            self._set_pick_object_pose(
                (-0.25, -0.411, 0.030),
                (0.0, 0.0, 0.0, 1.0),
            )

    def _gazebo_gripper_state_callback(self, message):
        _gazebo_state = message.data.strip().lower()

    def _follow_gazebo_gripper(self):
        if not self._simulated_io.snapshot()['gripper_closed']:
            return
        try:
            transform = self._tf_buffer.lookup_transform(
                'base_link', 'gripper_link', Time()
            )
        except TransformException:
            return
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        self._set_pick_object_pose(
            (translation.x, translation.y, translation.z),
            (rotation.x, rotation.y, rotation.z, rotation.w),
        )

    def _publish_gripper_state(self):
        if self._gripper_state_publisher is None:
            return
        message = Bool()
        message.data = self._simulated_io.snapshot()['gripper_closed']
        self._gripper_state_publisher.publish(message)

    def stop_jog(self):
        with self._jog_lock:
            self._requested_jog = None
            self._requested_cartesian_jog = None
            self._halt_messages_remaining = (
                1 if self._last_jog_kind is not None else 0
            )
        if self._velocity_command_publisher is not None:
            self._publish_zero_velocity()

    def _publish_joint_jog(self, node):
        with self._jog_lock:
            jog = self._requested_jog
            cartesian_jog = self._requested_cartesian_jog
            halt_remaining = self._halt_messages_remaining
            last_jog_kind = self._last_jog_kind
            last_jog_joint = self._last_jog_joint
            last_cartesian_frame = self._last_cartesian_frame
            if jog is None and halt_remaining:
                self._halt_messages_remaining -= 1

        if jog is not None or cartesian_jog is not None:
            if self._controller_switch_pending:
                return
            if not self._jog_controller_active:
                self._switch_to_jog_controller()
                return
            if not self._servo_active:
                self._start_servo()
                return

            if jog is not None:
                message = JointJog()
                message.header.stamp = node.get_clock().now().to_msg()
                message.header.frame_id = 'base_link'
                message.joint_names = [jog[0]]
                message.velocities = [jog[1]]
                message.duration = 0.1
                with self._jog_lock:
                    if self._requested_jog != jog:
                        return
                    self._joint_jog_publisher.publish(message)
            else:
                linear, angular, frame_id = cartesian_jog
                message = TwistStamped()
                message.header.stamp = node.get_clock().now().to_msg()
                message.header.frame_id = frame_id
                message.twist.linear.x = linear[0]
                message.twist.linear.y = linear[1]
                message.twist.linear.z = linear[2]
                message.twist.angular.x = angular[0]
                message.twist.angular.y = angular[1]
                message.twist.angular.z = angular[2]
                with self._jog_lock:
                    if self._requested_cartesian_jog != cartesian_jog:
                        return
                    self._twist_publisher.publish(message)
            return

        if halt_remaining:
            if self._jog_controller_active:
                self._publish_zero_velocity()
                if self._servo_active and last_jog_kind == 'joint':
                    message = JointJog()
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.header.frame_id = 'base_link'
                    message.joint_names = [last_jog_joint]
                    message.velocities = [0.0]
                    message.duration = 0.1
                    self._joint_jog_publisher.publish(message)
                elif self._servo_active and last_jog_kind == 'cartesian':
                    message = TwistStamped()
                    message.header.stamp = node.get_clock().now().to_msg()
                    message.header.frame_id = last_cartesian_frame
                    self._twist_publisher.publish(message)
            return

        if self._jog_controller_active:
            self._publish_zero_velocity()
            self._switch_to_arm_controller()

    def _start_servo(self):
        if self._servo_start_client.service_is_ready():
            if not self._servo_start_pending:
                self._servo_start_pending = True
                future = self._servo_start_client.call_async(Trigger.Request())
                future.add_done_callback(self._servo_start_finished)
        elif not self._servo_unavailable_reported:
            self.status_changed.emit(
                'MoveIt Servo unavailable; start servo.launch.py to enable jogging'
            )
            self._servo_unavailable_reported = True

    def _publish_zero_velocity(self):
        message = Float64MultiArray()
        message.data = [0.0] * len(self.JOINT_NAMES)
        try:
            self._velocity_command_publisher.publish(message)
        except RCLError:
            pass

    def _switch_to_jog_controller(self):
        self._switch_controller(enable_jog=True)

    def _switch_to_arm_controller(self):
        self._switch_controller(enable_jog=False)

    def _switch_controller(self, enable_jog):
        if self._controller_switch_pending:
            return
        if monotonic() < self._controller_switch_retry_after:
            return
        if not self._switch_controller_client.service_is_ready():
            if not self._controller_switch_unavailable_reported:
                self.status_changed.emit(
                    'ros2_control switch service unavailable; jogging is disabled'
                )
                self._controller_switch_unavailable_reported = True
            self._controller_switch_retry_after = monotonic() + 1.0
            return

        request = SwitchController.Request()
        if enable_jog:
            request.activate_controllers = ['joint_velocity_controller']
            request.deactivate_controllers = ['arm_controller']
        else:
            request.activate_controllers = ['arm_controller']
            request.deactivate_controllers = ['joint_velocity_controller']
        request.strictness = SwitchController.Request.STRICT
        request.activate_asap = True
        request.timeout.sec = 2
        self._controller_switch_pending = True
        future = self._switch_controller_client.call_async(request)
        future.add_done_callback(
            lambda result: self._controller_switch_finished(result, enable_jog)
        )

    def _controller_switch_finished(self, future, enable_jog):
        self._controller_switch_pending = False
        try:
            response = future.result()
        except Exception as exc:
            self._controller_switch_failed(
                enable_jog, f'Controller switch failed: {exc}'
            )
            return

        if not response.ok:
            self._controller_switch_failed(
                enable_jog, 'Controller switch request was rejected'
            )
            return

        self._jog_controller_active = enable_jog
        self._controller_switch_retry_after = 0.0
        self._controller_switch_unavailable_reported = False
        if enable_jog:
            self.status_changed.emit('Jog controller active')
        else:
            with self._jog_lock:
                self._last_jog_joint = None
                self._last_jog_kind = None
                self._halt_messages_remaining = 0
            self.status_changed.emit('Arm trajectory controller active')

    def _controller_switch_failed(self, enable_jog, error):
        self._controller_switch_retry_after = monotonic() + 1.0
        if enable_jog:
            with self._jog_lock:
                self._requested_jog = None
                self._requested_cartesian_jog = None
                self._last_jog_joint = None
                self._last_jog_kind = None
                self._halt_messages_remaining = 0
        self.status_changed.emit(error)

    def _servo_start_finished(self, future):
        self._servo_start_pending = False
        try:
            response = future.result()
        except Exception as exc:
            self.status_changed.emit(f'MoveIt Servo start failed: {exc}')
            return
        if response.success:
            self._servo_active = True
            self._servo_unavailable_reported = False
            self.status_changed.emit('MoveIt Servo active')
        else:
            self.status_changed.emit(f'MoveIt Servo start failed: {response.message}')

    def _publish_feedback(self, node):
        pose = None
        try:
            transform = self._tf_buffer.lookup_transform(
                'base_link', 'tool0', Time()
            )
            translation = transform.transform.translation
            rotation = transform.transform.rotation
            sin_pitch = 2.0 * (
                rotation.w * rotation.y - rotation.z * rotation.x
            )
            pitch = asin(max(-1.0, min(1.0, sin_pitch)))
            roll = atan2(
                2.0 * (rotation.w * rotation.x + rotation.y * rotation.z),
                1.0 - 2.0 * (rotation.x ** 2 + rotation.y ** 2),
            )
            yaw = atan2(
                2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
                1.0 - 2.0 * (rotation.y ** 2 + rotation.z ** 2),
            )
            pose = (
                translation.x,
                translation.y,
                translation.z,
                roll,
                pitch,
                yaw,
            )
            self._tcp_pose = pose
            self._tcp_quaternion = (
                rotation.x,
                rotation.y,
                rotation.z,
                rotation.w,
            )
            if self._last_transform_error is not None:
                self.status_changed.emit('ROS 2 connected')
                self._last_transform_error = None
        except TransformException as exc:
            error = str(exc)
            self._tcp_quaternion = None
            self._tcp_pose = None
            if error != self._last_transform_error:
                self.status_changed.emit(f'TCP feedback unavailable: {error}')
                self._last_transform_error = error

        self.feedback_changed.emit(dict(self._joint_positions), pose)

    def stop(self):
        self.stop_jog()
        deadline = monotonic() + 3.0
        while (
            self.isRunning()
            and (self._jog_controller_active or self._controller_switch_pending)
            and monotonic() < deadline
        ):
            self.msleep(25)
        if self._jog_controller_active:
            self._publish_zero_velocity()
            self.status_changed.emit(
                'Joint jog stopped; arm controller could not be restored before shutdown'
            )
        with self._motion_lock:
            motion_thread = self._motion_thread
            motion_active = self._motion_active
        if motion_active:
            self.cancel_motion()
            if motion_thread is not None:
                motion_thread.join(timeout=3.0)
                if motion_thread.is_alive():
                    self.status_changed.emit(
                        'Planned motion is still stopping; close was not completed'
                    )
                    return False
        self._stop_requested.set()
        if self._executor is not None:
            self._executor.shutdown(timeout_sec=2.0)
        stopped = self.wait(5000)
        if not stopped:
            self.status_changed.emit('ROS 2 worker shutdown timed out')
        return stopped
