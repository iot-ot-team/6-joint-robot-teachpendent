# Standard Operating Procedure: Six-Joint Virtual Teach Pendant

## Purpose

This procedure starts and operates the six-axis robot teach pendant in Gazebo
simulation. It does not provide physical-hardware operation or commissioning
instructions.

## 1. Prerequisites

Before starting, confirm that:

- ROS 2 Humble is available.
- The workspace has already been built.
- Gazebo, MoveIt 2, RViz, and MoveIt Servo are available.
- The Gazebo scene is clear.
- No old Gazebo or MoveIt process will be mixed into this session.

## 2. Session settings

Use the same values in every terminal:

```bash
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
```

Do not change the values between Gazebo, MoveIt, Servo, and pendant terminals
during one run.

## 3. Start Gazebo

Open Terminal 1.

Before starting, stop only previously started Gazebo launch terminals for the
same domain/partition. Do not launch Gazebo twice in the same session. The
controller spawners load the joint-state broadcaster, arm controller, and
velocity controller sequentially.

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

Keep Terminal 1 open. Wait for:

- `six_joint_robot` to spawn.
- `joint_state_broadcaster` to become active.
- `arm_controller` to become active.
- `joint_velocity_controller` to load inactive.

From another terminal, check clock and joint feedback:

```bash
source /opt/ros/humble/setup.bash
source "/home/lgbot/6-joint-robot (copy)/install/setup.bash"
export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo

ros2 topic echo /clock --once
ros2 topic echo /joint_states --once
```

Do not continue if `/clock` and `/joint_states` use different or frozen
simulation times.

## 4. Start MoveIt

Open Terminal 2.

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

This launch starts MoveGroup only by default for stability. To opt in to RViz:

```bash
ros2 launch six_joint_moveit_config moveit.launch.py rviz_enabled:=false
```

Wait for RViz to open and MoveIt to report:

- planning group `arm`
- base frame `base_link`
- TCP frame `tool0`
- `arm_controller`

Keep Terminal 2 open.

## 5. Start MoveIt Servo

Open Terminal 3.

```bash
cd "/home/lgbot/6-joint-robot (copy)"
source /opt/ros/humble/setup.bash
source install/setup.bash

export ROS_DOMAIN_ID=50
export GZ_PARTITION=six_joint_demo
export IGN_PARTITION=six_joint_demo
export GZ_SIM_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=/opt/ros/humble/lib
if test -f /tmp/6-joint-servo-overlay/opt/ros/humble/share/moveit_servo/local_setup.bash; then
  source /tmp/6-joint-servo-overlay/opt/ros/humble/share/moveit_servo/local_setup.bash
fi

ros2 launch six_joint_moveit_config servo.launch.py
```

Keep Terminal 3 open only if joint or Cartesian jogging is required.

## 6. Start the pendant GUI

Open Terminal 4.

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

Confirm that:

- the connection status indicates ROS 2 is connected
- six joint values are current
- the TCP pose is visible
- the robot status is not stale

Stop before proceeding if feedback is stale or incomplete.

## 7. Normal operation

### Set speed

Use the speed slider at the top of the GUI.

Start testing at a low speed. Increase speed only after the selected motion,
direction, and frame are confirmed.

### Joint jogging

1. Open **Move**.
2. Open **Jog**.
3. Hold a `+` or `-` joint button.
4. Release the button to stop.
5. Use only one axis until the direction is confirmed.

Release the button immediately after any limit, collision, or unexpected
movement warning.

### Cartesian jogging

1. Open **Move > Jog**.
2. Select `Base (base_link)` or `Tool (tool0)`.
3. Hold X, Y, Z, Rx, Ry, or Rz.
4. Release the button to stop.

Verify direction again after selecting a rotated tool frame.

### Move to home

1. Open **Move > Plan**.
2. Set the speed to a low value.
3. Press **Move to Home**.
4. Wait until the motion finished status is displayed.

### Plan a joint target

1. Open **Move > Plan**.
2. Enter all six joint angles.
3. Set the speed.
4. Press **Plan & Move Joints**.
5. Wait for completion before starting another motion.

### Plan a linear TCP move

1. Open **Move > Plan**.
2. Enter X, Y, and Z offsets in metres.
3. Set the speed.
4. Press **Plan Linear TCP Move**.
5. Wait for completion.

An incomplete or unreachable Cartesian path is rejected.

## 8. Teach waypoints

1. Open **Move > Waypoints**.
2. Move the robot to a safe pose.
3. Enter a waypoint name.
4. Press **Teach Current**.

A waypoint stores six joint positions and the TCP position/quaternion.

### Manage waypoints

- **Update from Current**: update the selected waypoint.
- **Rename**: change the selected waypoint name.
- **Delete**: remove the selected waypoint.
- **Save Waypoints**: save the waypoint list to JSON.
- **Load Waypoints**: replace the current waypoint list from JSON.

### Recall waypoints

- **MoveJ to Waypoint**: move using joint positions.
- **MoveL to Waypoint**: move using the recorded TCP pose.

Do not recall a waypoint until it has been selected and its name is confirmed.

## 9. Create a program

1. Open **Program**.
2. Select a command in the command palette.
3. Press **Add**.
4. Select the command in the tree.
5. Edit parameters.
6. Press **Apply parameters**.

Supported commands:

- `MoveJ`
- `MoveL`
- `MoveC`
- `Wait`
- `WaitInput`
- `SetOutput`
- `SetVariable`
- `Loop`
- `If`

For a nested `Loop` or `If`:

1. Select the container.
2. For `If`, select **Then branch** or **Else branch**.
3. Select the child command.
4. Press **Add Child**.

Use **Duplicate**, **Delete**, **Up**, **Down**, and **Undo** to edit the tree.
Use **Save** or **Load** for program JSON files.

### Load the sample pick-and-place program

A sample one-cycle program is included at:

```text
/home/lgbot/6-joint-robot (copy)/install/six_joint_teach_pendant/share/six_joint_teach_pendant/sample_pick_place.json
```

Before loading it:

1. Teach and save these waypoints:
   - `home`
   - `approach_pick`
   - `pick`
   - `retreat_pick`
   - `approach_place`
   - `place`
   - `retreat_place`
2. Open **Program**.
3. Press **Load**.
4. Select `sample_pick_place.json`.
5. Inspect every command and waypoint in the tree.

The sample sequence is:

```text
MoveJ home
MoveL approach_pick
MoveL pick
SetOutput gripper=true
Wait 1 s
MoveL retreat_pick
MoveJ approach_place
MoveL place
SetOutput gripper=false
Wait 1 s
MoveL retreat_place
MoveJ home
```

Before running:

1. Set a reduced speed.
2. Start with the robot at `home`.
3. Confirm every waypoint is reachable and collision-free.
4. Press **Play** only after the scene is clear.

When Play starts, the pendant automatically opens the gripper and resets
`pick_object` to `(-0.391, -0.411, 0.030) m`.

The gripper close command moves `pick_object` with the gripper frame and
open releases it in place.

## 10. Run a program

1. Start with the robot in the named `home` position.
2. Confirm every waypoint exists.
3. Set a reduced speed.
4. Open **Run**.
5. Press **Play**.
6. Watch joint feedback, TCP feedback, program state, and MoveIt progress.

### Pause

Press **Pause** to pause at command boundaries or during a wait. Press
**Pause** again to resume.

### Stop

Press **Stop** to stop program execution and cancel active planned motion.
Restart from the beginning only after confirming the robot is in a safe state.

Do not press Play again while the program state is running or stopping.

## 11. Simulated I/O and gripper

Open **Installation**.

The available simulated inputs are:

- `plc_ready`
- `part_present`
- `cycle_permit`

Use the checkboxes to set input state for `WaitInput`.

The gripper button closes/opens the Gazebo gripper simulation. When closed,
the `pick_object` model follows `gripper_link` with the Gazebo pose service.
When opened, the object is left at its last position.

The ROS service is:

```text
/teach_pendant/simulated_io/gripper_command
std_srvs/srv/SetBool
```

The feedback topic is:

```text
/teach_pendant/simulated_io/gripper_state
std_msgs/msg/Bool
```

## 12. Pre-run inspection

Before every automated or repeat run:

1. Confirm `/clock` and `/joint_states` are fresh.
2. Confirm the TCP transform is available.
3. Confirm no joint is near a limit.
4. Confirm the scene has no unexpected collision object.
5. Confirm the program waypoint names exist.
6. Confirm MoveIt is in `arm_controller`.
7. Set a reduced speed.

## 13. Stop and shutdown

1. Stop jogging and planned motion.
2. Press **Stop** if a program is running.
3. Close the teach pendant window.
4. Press `Ctrl+C` in the Servo terminal.
5. Press `Ctrl+C` in the MoveIt/RViz terminal.
6. Press `Ctrl+C` in the Gazebo terminal.

Do not use broad process-kill commands. Stop only the terminals used for this
session.

## 14. Troubleshooting

### No feedback

Stop motion and restart Gazebo and MoveIt using the same ROS domain and Gazebo
partition. Do not mix an old Gazebo process with a new MoveIt process.

### Stale clock or state

Confirm `/clock` and `/joint_states` use the same moving simulation time.
Restart the complete stack if they diverge.

### Planned motion rejected

Check for:

- unreachable target
- incomplete Cartesian path
- collision
- stale feedback
- controller error

Use a shorter offset or a closer waypoint.

### Robot does not move from Home or MoveJ

- Confirm `arm_controller` is active.
- Restart MoveGroup after changing the Xacro or SRDF gripper/collision model.
- Check MoveGroup logs for `gripper_link` collisions with the wrist links.
- The end-effector collision exclusions are in
  `six_joint_robot.srdf`.
- Rebuild `six_joint_description` and `six_joint_moveit_config`, then retest
  Home from the reduced-speed setting.

### Servo unavailable

Confirm the Servo launch is running and that
`/servo_node/start_servo` is available.

### Qt GUI unavailable

Use:

```bash
export QT_QPA_PLATFORM=wayland
```

Use `offscreen` only for headless testing.

## 15. Limitations

The Gazebo model includes a CAD gripper mesh and a `pick_object` box. Closing
the simulated gripper follows the gripper frame, while opening releases the
box. Physical hardware commissioning remains out of scope.
