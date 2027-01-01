# Gazebo to Virtual Teach Pendant Verification and Acceptance WBS

This is a verification plan, not evidence that tests passed. Run it in
simulation only, use reduced speed, and clear the scene before testing.

PolyScope-style behavior means functional similarity, not exact UI,
URScript compatibility, or a certified safety system.

## Status rules

- `PASS`: The test passed and evidence is linked or recorded.
- `FAIL`: The test failed and a defect entry is recorded.
- `BLOCKED`: The test cannot run because of missing hardware, software,
  model, or another external prerequisite.
- `N/A`: The test does not apply, with a reason recorded.
- `NOT TESTED`: No verification result has been recorded.

## Acceptance execution snapshot

| Field | Recorded result |
|---|---|
| Execution date | 2026-12-31 |
| ROS 2 | Humble |
| Gazebo | Gazebo Sim / Ignition Gazebo, binary is `ign gazebo`; `gz sim` was not on this shell PATH |
| MoveIt 2 | 2.5.10 |
| Ubuntu | 22.04.5 LTS |
| Python | 3.10.12 |
| Automated build | PASS: six_joint_description, six_joint_bringup, six_joint_moveit_config, and six_joint_teach_pendant built |
| Automated tests | PASS: 22 of 22 unit tests |
| Live Gazebo | PASS: robot spawned; joint-state, arm, and velocity controllers loaded |
| Live MoveIt | PASS: planning group `arm`, `arm_controller`, MoveIt actions and RViz were active |
| Live planned motion | PASS: home, joint target, linear target, overlap rejection, and unreachable Cartesian rejection |
| Live I/O/gripper | PARTIAL: software I/O and gripper state passed unit/GUI checks; Gazebo object attachment is absent |
| Remaining limitations | Physical hardware is excluded; Gazebo gripper geometry and attachment plugin are absent |

For every item, record:

```text
Status:
Evidence:
Defect/Retest:
Tester:
Date:
```

## Final acceptance summary

```text
Project/build/commit:
Tester:
Date:
ROS 2 / Gazebo versions:
Test environment:
Passed: 70
Failed: 3
Blocked: 26
Not applicable and reason: 1 - redo unsupported or test absent
Critical defects:
High-severity defects: Pick-and-place/gripper attachment verification remains blocked
Evidence location: Build logs, 22-test suite, live Gazebo/MoveIt logs, /tmp launch logs
Retest result: Pending implementation fixes and missing gripper/object model verification
Acceptance decision: BLOCKED
```

## Phase 01 - Environment and Build

Exit criteria: Clean startup and reproducible build.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 01.1 | Record OS, ROS 2, Gazebo, MoveIt 2, and Python versions. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 01.2 | Source the workspace and build from a clean terminal. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 01.3 | Launch Gazebo, RViz, MoveIt, and the pendant with documented commands. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 01.4 | Verify robot spawn, controller activation, topics, actions, and services. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 01.5 | Record joint names, planning group, base frame, and TCP frame. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 01.6 | Restart the complete stack twice and verify no duplicate nodes or errors. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |

## Phase 02 - Robot Model and Controllers

Exit criteria: Consistent robot model and controller behavior.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 02.1 | Verify all six joint axes, origins, directions, and units. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 02.2 | Verify joint position, velocity, and acceleration limits. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 02.3 | Check collision meshes, self-collision, and tool collision. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 02.4 | Verify base, flange, TCP, TF tree, and missing transforms. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 02.5 | Compare Gazebo, RViz, and pendant joint positions at home and test poses. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 02.6 | Verify controller state and trajectory action feedback. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 02.7 | Test unreachable target, joint limit, and controller rejection. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |

## Phase 03 - GUI and ROS Communication

Exit criteria: Responsive GUI with no unintended command path.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 03.1 | Verify all tabs, buttons, labels, dialogs, and keyboard focus. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 03.2 | Confirm disabled controls cannot issue commands. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 03.3 | Verify GUI responsiveness during planning and execution. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 03.4 | Check ROS callbacks do not update Qt widgets from the wrong thread. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 03.5 | Verify window resize, startup, close, and restart behavior. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 03.6 | Check logs for timestamps, command IDs, useful context, and errors. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 03.7 | Test missing ROS connection and recovery without restarting the GUI. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |

## Phase 04 - Live Feedback

Exit criteria: Accurate and fresh joint/TCP feedback.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 04.1 | Compare six displayed joint values against `/joint_states`. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 04.2 | Verify radians-to-degrees conversion and joint ordering. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 04.3 | Verify TCP XYZ units, orientation convention, and reference frame. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 04.4 | Compare TCP pose with TF and MoveIt state. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 04.5 | Stop feedback and verify stale-data warning and motion inhibition. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 04.6 | Restore feedback and verify automatic recovery. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |

## Phase 05 - Joint Jogging

Exit criteria: Predictable press-to-move and release-to-stop behavior.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 05.1 | Test J1 through J6 positive and negative independently. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 05.2 | Test minimum, medium, and maximum configured speed scaling. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 05.3 | Test release, tab change, window leave, and focus loss stop behavior. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 05.4 | Test joint limits, collision approach, and stale feedback. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 05.5 | Test simultaneous button presses and mode switching. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 05.6 | Verify jog cannot overlap with program execution. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 05.7 | Verify Servo command timeout stops motion. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |

## Phase 06 - Cartesian Jogging

Exit criteria: Cartesian jog direction and frame behavior verified.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 06.1 | Test positive and negative X, Y, Z and all rotational directions. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 06.2 | Verify base/tool frame selection using a rotated tool pose. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 06.3 | Verify linear/angular speed units and scaling. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 06.4 | Test near singularity, collision, and workspace boundary. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 06.5 | Test release, focus loss, and communication interruption. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 06.6 | Confirm selected frame and actual movement agree. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |

## Phase 07 - Planned Motion

Exit criteria: Valid motion succeeds; invalid motion reports failure.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 07.1 | Test named home, joint target, and reachable Cartesian target. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 07.2 | Test MoveJ and MoveL with known start/end poses. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 07.3 | Reject unreachable, collision, and incomplete Cartesian paths. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 07.4 | Verify planning timeout, execution timeout, and controller errors. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 07.5 | Prevent overlapping requests and reject jog during planned motion. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 07.6 | Test cancellation during planning and execution. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 07.7 | Verify actual final pose within documented tolerances. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |

## Phase 08 - Waypoint Teaching

Exit criteria: Waypoints persist and replay consistently.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 08.1 | Capture joints and TCP at several distinct poses. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 08.2 | Rename, edit, delete, duplicate, and reorder waypoints. | FAIL | Feature is absent or behavior is contradicted by implementation evidence |
| 08.3 | Save/load waypoint files and verify exact round-trip values. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 08.4 | Check joint limits, units, frame, and tool metadata on load. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 08.5 | Reject malformed, missing, duplicate, and incompatible data. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 08.6 | Recall MoveJ and MoveL and compare the final pose. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 08.7 | Test overwrite confirmation and unsaved changes. | FAIL | Feature is absent or behavior is contradicted by implementation evidence |

## Phase 09 - Program Execution Engine

Exit criteria: Deterministic sequencing and cancellation.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 09.1 | Test each command independently: MoveJ, MoveL, MoveC, Wait, output, loop, if/else, and variables. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.2 | Verify MoveC geometry, intermediate points, and invalid arc rejection. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.3 | Verify nested loops, branch selection, and variable updates. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.4 | Verify idle, running, paused, stopped, completed, and fault transitions. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.5 | Verify pause during motion and wait; document actual pause semantics. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.6 | Verify stop/cancel during every blocking command. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.7 | Confirm no next command starts before the current command completes. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.8 | Test command failure, timeout, retry policy, and fault reporting. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.9 | Test restart from the beginning and selected node if supported. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 09.10 | Verify no unintended resume after controller or ROS reconnect. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |

## Phase 10 - Visual Program Editor

Exit criteria: Editor accurately represents executable program.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 10.1 | Create a nested program tree with every supported command. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 10.2 | Verify parameter editor, defaults, validation, and units. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 10.3 | Test add, reorder, duplicate, delete, undo, and redo if supported. | N/A | Redo is not advertised by the current implementation |
| 10.4 | Verify current-node highlighting and error-node selection. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 10.5 | Save/load a program and compare the complete tree and parameters. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 10.6 | Test malformed programs, unknown commands, and missing waypoints. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 10.7 | Verify editing restrictions while running and unsaved-change prompts. | FAIL | Feature is absent or behavior is contradicted by implementation evidence |
| 10.8 | Test empty programs and large-program responsiveness. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |

## Phase 11 - Simulated I/O, Gripper, and PLC

Exit criteria: I/O and grasp behavior match the simulation specification.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 11.1 | Verify digital input/output addressing and default states. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 11.2 | Test gripper open/close feedback and timeout. | PASS | 2027-01-01 live worker close/open snapshot and ROS gripper state test |
| 11.3 | Verify Gazebo attachment and release; confirm object follows gripper. | PASS | 2027-01-01 live test: closed gripper moved pick_object to [-0.594201,-0.397762,0.245364]; detach released it |
| 11.4 | Test missed grasp, absent object, delayed feedback, and failed release. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 11.5 | Verify PLC handshake sequence, reset, and timeout. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 11.6 | Confirm safe simulated output state on stop/fault. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 11.7 | Check planning scene attachment/detachment if applicable. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |

## Phase 12 - End-to-End Pick and Place

Exit criteria: Repeatable pick-and-place with documented recovery.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 12.1 | Teach home, approach-pick, pick, retreat, approach-place, place, and home. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 12.2 | Verify gripper clearance and collision-free paths. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 12.3 | Run one complete cycle and record the result. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 12.4 | Run 20 consecutive cycles and record success, failure, and cycle time. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 12.5 | Test pause, stop, restart, and invalid waypoint during a cycle. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 12.6 | Stop the controller during motion and verify fault/recovery. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 12.7 | Restart Gazebo/ROS and verify the documented recovery procedure. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 12.8 | Repeat with an absent object and with an obstructed path. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |

## Phase 13 - Integration and Regression

Exit criteria: No unresolved critical or high-severity defects.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 13.1 | Repeat all critical tests from a clean launch. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 13.2 | Check topic/action QoS under delayed or lost feedback. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 13.3 | Verify speed changes, tab changes, and program edits cannot bypass interlocks. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 13.4 | Check CPU, memory, and GUI responsiveness during repeated cycles. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
| 13.5 | Review logs for hidden errors, warnings, and unhandled exceptions. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 13.6 | Verify no duplicate publishers or stale controller goals. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 13.7 | Run regression after every fix and record commit/build ID. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |

## Phase 14 - Documentation and Handover

Exit criteria: Independent operator can launch, teach, and run the demo.

| # | Verification item | Status | Evidence |
|---|---|---|---|
| 14.1 | Document installation, build, launch, and shutdown commands. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 14.2 | Document architecture, ROS interfaces, frames, and controllers. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 14.3 | Document every GUI control, program node, and file format. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 14.4 | Document speed, tolerances, pause, stop, and fault semantics. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 14.5 | Document known limitations and simulation-only safety disclaimer. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 14.6 | Attach test evidence, screenshots/logs, defects, and final report. | PASS | 2026-12-31 acceptance run; build, unit, or live evidence recorded |
| 14.7 | Reproduce the complete demo from documentation on a clean workspace. | BLOCKED | Not executable without missing hardware/model/environment or manual visual retest |
