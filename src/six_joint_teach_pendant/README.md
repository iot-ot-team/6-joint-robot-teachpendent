# Six-Joint Virtual Teach Pendant

This project provides a **simulation-only** PolyScope-style teach pendant for
the existing six-axis ROS 2, Gazebo, and MoveIt 2 robot.

It does not control physical hardware. The robot model has six arm joints,
`tool0`, a CAD gripper visual/collision, a green simulated pick object, and a
Gazebo detachable-joint service. Gripper close commands move the object with
the gripper frame; open commands release it. The implementation is simulation
only.

## 1. Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Harmonic / Gazebo Sim 6
- Colcon
- MoveIt 2
- PySide6
- Packages `six_joint_description`, `six_joint_bringup`,
  `six_joint_moveit_config`, and `six_joint_teach_pendant`

Confirm ROS 2:

```bash
source /opt/ros/humble/setup.bash
ros2 --version
```

Confirm Gazebo:

```bash
gz sim --version
```

## 2. Open the workspace

Open a terminal and run:

```bash
cd "/home/lgbot/6-joint-robot (copy)"
```

All commands below use this directory unless another directory is shown.

## 3. Install PySide6

```bash
sudo apt update
sudo apt install -y python3-pyside6
```

## 4. Source ROS 2

Source ROS 2 in every terminal used for Gazebo, MoveIt, or the pendant:

```bash
source /opt/ros/humble/setup.bash
```

## 5. Build the workspace

From the workspace root:

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

To rebuild only the pendant:

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select six_joint_teach_pendant
```

Wait for `Finished <<< six_joint_teach_pendant` before starting the pendant.

## 6. Source the workspace build

Run this in every terminal after a successful build:

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## 7. Set an isolated ROS/Gazebo session

Run these commands in every Gazebo, MoveIt, Servo, and pendant terminal:

```bash
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
```

Use the same values in all terminals. A partition number or name may be changed,
but all launch terminals must use the exact new values.

## 8. Run unit tests

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
source install/setup.bash
PYTHONPATH="$PWD/src/six_joint_teach_pendant:${PYTHONPATH:-}" \
QT_QPA_PLATFORM=offscreen \
python3 -m unittest discover \
  -s src/six_joint_teach_pendant/test \
  -v
```

The expected result is `OK` with no test failures.

## 9. Start Gazebo

Open **Terminal 1** and run:

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib

ros2 launch six_joint_bringup gazebo.launch.py
```

Wait until the terminal reports:

- `joint_state_broadcaster` configured and activated
- `arm_controller` configured and activated
- `joint_velocity_controller` loaded as inactive
- `six_joint_robot` spawned

Verify clock and joint state from another terminal:

```bash
source /opt/ros/humble/setup.bash
source "/home/lgbot/6-joint-robot (copy)/install/setup.bash"
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo

ros2 topic echo /clock --once
ros2 topic echo /joint_states --once
```

The clock and joint state timestamps must represent the same moving simulation
time. Do not launch MoveIt with stale or disconnected state.

## 10. Start MoveIt 2

Open **Terminal 2** and run:

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export QT_QPA_PLATFORM=wayland

ros2 launch six_joint_moveit_config moveit.launch.py
```

MoveGroup is started without RViz by default for stability. To opt in to RViz:

```bash
ros2 launch six_joint_moveit_config moveit.launch.py rviz_enabled:=true
```

RViz may still be unstable when the workspace path contains spaces or the host
uses llvmpipe. MoveIt should report planning
group `arm`, base frame `base_link`, TCP frame `tool0`, and
`arm_controller`.

Inspect runtime interfaces from another terminal:

```bash
source /opt/ros/humble/setup.bash
source "/home/lgbot/6-joint-robot (copy)/install/setup.bash"
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo

ros2 control list_controllers
ros2 topic list
ros2 action list
```

## 11. Start MoveIt Servo for jogging

Open **Terminal 3**:

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib

ros2 launch six_joint_moveit_config servo.launch.py
```

If a local Servo overlay is used:

```bash
source /tmp/6-joint-servo-overlay/opt/ros/humble/share/moveit_servo/local_setup.bash
```

Source the overlay after the ROS 2 and workspace setup commands.

## 12. Start the teach pendant

Open **Terminal 4**:

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export QT_QPA_PLATFORM=wayland

ros2 run six_joint_teach_pendant six-joint-teach-pendant
```

For a headless unit test or screenshot environment, use:

```bash
export QT_QPA_PLATFORM=offscreen
```

The GUI should show live joint feedback and `base_link -> tool0` TCP feedback.
It will display stale feedback if `/joint_states` or TF stops updating.

## 13. Use the Run tab

The **Run** tab shows:

- robot feedback status
- six joint angles
- program state
- Play, Pause/Resume, and Stop controls

**Play** starts the current Program editor contents. **Pause** waits at command
boundaries or during a wait. **Stop** cancels active motion and changes the
program state to stopped.

## 14. Use the Move tab

### Joint jogging

1. Open **Move → Jog**.
2. Hold a `+` or `-` joint button.
3. Release it to stop.

The speed slider controls the jog speed scale.

### Cartesian jogging

1. Select `Base (base_link)` or `Tool (tool0)`.
2. Hold X, Y, Z, Rx, Ry, or Rz.
3. Release to publish a zero twist.

### Planned joint motion

1. Open **Move → Plan**.
2. Enter all six absolute joint angles.
3. Set the speed.
4. Press **Plan & Move Joints**.

### Move to home

Press **Move to Home**. The SRDF named state `home` is used.

### Linear TCP motion

1. Enter X, Y, and Z offsets in metres.
2. Press **Plan Linear TCP Move**.

The offsets are added to the latest TCP position. An incomplete Cartesian path
is rejected instead of executing a partial move.

## 15. Teach and recall waypoints

Open **Move → Waypoints**.

### Teach a waypoint

1. Enter a name.
2. Move the robot using jogging or a planned move.
3. Press **Teach Current**.

The waypoint stores all six joint positions and the XYZW TCP pose.

### Update, rename, or delete

- Select a waypoint, move the robot, then press **Update from Current**.
- Change the name field and press **Rename**.
- Select a waypoint and press **Delete**.

### Recall a waypoint

- **MoveJ to Waypoint** recalls joint positions.
- **MoveL to Waypoint** recalls the TCP position and orientation.

### Save and load

- **Save Waypoints** writes JSON.
- **Load Waypoints** replaces the current list from JSON.

## 16. Create a visual program

Open **Program**.

### Add commands

1. Select a command in the command palette.
2. Press **Add**.
3. Select the command in the tree.
4. Edit parameters.
5. Press **Apply parameters**.

Supported commands:

- `MoveJ`: move to a named waypoint with joint positions
- `MoveL`: linearly move to a named waypoint pose
- `MoveC`: move through a named `via` point to a waypoint
- `Wait`: wait a duration in seconds
- `WaitInput`: wait for a simulated digital input or timeout
- `SetOutput`: set a simulated boolean output
- `SetVariable`: set a program variable
- `Loop`: repeat nested commands
- `If`: execute a `Then` or `Else` branch

### Build nested commands

1. Select a `Loop` or `If`.
2. For `If`, select `Then branch` or `Else branch`.
3. Select another command in the palette.
4. Press **Add Child**.

### Edit the program tree

The editor supports:

- reorder with **Up** and **Down**
- copy with **Duplicate**
- remove with **Delete**
- restore edits with **Undo**
- save and load JSON programs

Invalid parameters are rejected with a status message.

## 17. Use simulated digital I/O

Open **Installation**.

The available simulated inputs are:

- `plc_ready`
- `part_present`
- `cycle_permit`

Checking an input sets it to `true`; unchecking sets it to `false`.

The gripper command service is:

```text
/teach_pendant/simulated_io/gripper_command
Type: std_srvs/srv/SetBool
```

Close the simulated gripper:

```bash
source /opt/ros/humble/setup.bash
source "/home/lgbot/6-joint-robot (copy)/install/setup.bash"
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo

ros2 service call /teach_pendant/simulated_io/gripper_command \
  std_srvs/srv/SetBool "{data: true}"
```

Open it:

```bash
ros2 service call /teach_pendant/simulated_io/gripper_command \
  std_srvs/srv/SetBool "{data: false}"
```

Read feedback:

```bash
ros2 topic echo /teach_pendant/simulated_io/gripper_state
```

These values do not attach objects or model gripper mechanics.

## 18. Test a simple program

Add these commands in **Program**:

```text
MoveJ waypoint=home
Wait duration=1
SetOutput name=gripper value=true
WaitInput name=plc_ready value=true timeout=5
SetOutput name=gripper value=false
```

Then:

1. Open **Installation**.
2. Check `plc_ready`.
3. Open **Run**.
4. Press **Play**.

The program should run in sequence and complete in the Run state display.

## 19. Check topics and services

From a sourced terminal:

```bash
source /opt/ros/humble/setup.bash
source "/home/lgbot/6-joint-robot (copy)/install/setup.bash"
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo

ros2 topic echo /joint_states --once
ros2 topic echo /teach_pendant/simulated_io/gripper_state --once
ros2 service list | grep teach_pendant
ros2 action list | grep -E "move_action|execute_trajectory"
```

MoveIt Servo jogging topics are:

```text
/servo_node/delta_joint_cmds
/servo_node/delta_twist_cmds
/servo_node/start_servo
```

## 20. Stop the simulation

Stop processes in this order:

1. Close the teach pendant.
2. Press `Ctrl+C` in the MoveIt and Servo terminals.
3. Press `Ctrl+C` in the Gazebo terminal.

Do not broadly kill unrelated ROS or Gazebo processes.

## Troubleshooting

### No live joint feedback

- Confirm Gazebo is running.
- Confirm `/joint_states` is visible.
- Confirm all terminals use the same `ROS_DOMAIN_ID`.
- Confirm all terminals use the same Gazebo partition.
- Restart Gazebo and MoveIt if simulation state becomes stale.

### MoveIt reports stale state or `CONTROL_FAILED`

- Confirm `/clock` and `/joint_states` use the same simulation time.
- Keep Gazebo partitions isolated.
- Restart Gazebo, MoveIt, and the pendant together.
- Do not mix a new MoveIt process with an old Gazebo process.

### Launch says `package 'two_joint_bringup'` or another old robot package is missing

This is usually caused by a stale or mixed Colcon overlay. Start a clean
terminal and remove inherited overlay variables before building:

```bash
unset AMENT_PREFIX_PATH
unset COLCON_PREFIX_PATH
unset PYTHONPATH
unset GZ_PARTITION
unset IGN_PARTITION

cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-clean-cache
source install/setup.bash
```

Do not source `/home/lgbot/install/setup.bash` or any other robot workspace in
the same terminal. The Gazebo launch also sets its AMENT prefix to the
six-joint workspace and ROS 2 packages, preventing old robot overlays from
being scanned.

### A Cartesian path is rejected

- The target may be outside reach.
- The straight path may collide or leave the workspace.
- The path may not reach at least 99 percent of the requested distance.
- Try a shorter offset or a closer waypoint.

### Servo is unavailable

- Source the local Servo overlay before launching:

  ```bash
  source /tmp/6-joint-servo-overlay/opt/ros/humble/share/moveit_servo/local_setup.bash
  ```
- Start `servo.launch.py`.
- Confirm `/servo_node/start_servo` exists.
- Confirm `joint_velocity_controller` can be loaded and activated.
- Confirm all terminals use the same domain and partition.

### Qt will not open

Use:

```bash
export QT_QPA_PLATFORM=wayland
```

Use `offscreen` only for unit or headless testing.

## Operator SOP

For a separate, operation-only procedure without installation commands, use
[SOP.md](SOP.md).

## Verification and acceptance

Use [VERIFICATION_WBS.md](VERIFICATION_WBS.md) for the phase-by-phase acceptance
checklist. It is an evidence template: all checklist items remain `NOT TESTED`
until a tester records a result and supporting evidence.

## Sample pick-and-place program

The included `sample_pick_place.json` is loaded from **Program → Load**. Teach
the listed waypoints first, as described in [SOP.md](SOP.md). The sample uses
the `gripper` I/O. Starting Play resets `pick_object` and opens the gripper.
Gripper close moves the object with the gripper frame; open releases it.
