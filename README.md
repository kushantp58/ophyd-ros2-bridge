# ur-ophyd-bridge

A bidirectional bridge between a **Universal Robots** arm driven by the
[UR ROS2 Driver](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/)
on **ROS2 Jazzy** ([ros2_control](https://control.ros.org/jazzy/index.html))
and **[Bluesky/ophyd](https://blueskyproject.io/ophyd/architecture.html)**.

- **Ophyd → UR** — the UR arm is exposed as classic ophyd `Device`s so a Bluesky
  `RunEngine` can move joints, read the TCP pose, toggle IO, and issue dashboard
  commands as ordinary plan steps. **MoveIt2** pose planning and Cartesian-path
  planning are wired at the node level (see below).
- **UR → Ophyd** — a ROS2 node (`OphydRosServer`) exposes ophyd device
  `read()`/`set()` as ROS2 topics/services so other ROS2 nodes can observe and
  command ophyd devices.

## Architecture

```
 Bluesky RunEngine (thread)                      ROS2 Jazzy graph
        │  set()/read()  ┌────────────────┐         │
   ┌────▼─────┐  Status  │  status.py     │  Future │  scaled_joint_trajectory_controller
   │ URRobot  │◄────────►│ ros_future_... │◄───────►│    /follow_joint_trajectory (action)
   │  .arm    │          └────────────────┘         │  /joint_states           (sub, cached)
   │  .tcp    │                 ▲                    │  tf2: base → tool0       (TCP pose)
   │  .io     │                 │ shared node        │  io_and_status_controller/set_io + io_states
   │  .dash   │        ┌────────┴─────────┐          │  /dashboard_client/*     (Trigger srvs)
   └──────────┘        │  RosBridgeNode   │          │
                       │  (bg executor    ├──────────┘
                       │   thread)        │
                       └──────────────────┘
```

The single tricky part is that classic ophyd is **threaded** and returns
`Status` objects, while rclpy owns its own **executor**. `ros_node.py` runs one
rclpy node in a background `MultiThreadedExecutor` thread; `status.py` bridges
rclpy `Future`s to ophyd `StatusBase` so the two concurrency models cooperate
without either blocking the other.

## Robot interfaces used (UR ROS2 Driver defaults)

| Concern          | ROS2 interface                                                        | Type |
|------------------|-----------------------------------------------------------------------|------|
| Joint motion     | `scaled_joint_trajectory_controller/follow_joint_trajectory`          | `control_msgs/action/FollowJointTrajectory` |
| Joint readback   | `/joint_states`                                                       | `sensor_msgs/msg/JointState` |
| TCP pose         | tf2 `base` → `tool0`                                                  | `geometry_msgs/TransformStamped` |
| Digital/analog IO| `io_and_status_controller/set_io`, `io_and_status_controller/io_states` | `ur_msgs/srv/SetIO`, `ur_msgs/msg/IOStates` |
| Dashboard        | `/dashboard_client/{power_on,power_off,brake_release,play,stop}`      | `std_srvs/srv/Trigger` |
| MoveIt2 pose plan | `/move_action`                                                       | `moveit_msgs/action/MoveGroup` |
| MoveIt2 execute  | `/execute_trajectory`                                                 | `moveit_msgs/action/ExecuteTrajectory` |
| MoveIt2 Cartesian| `/compute_cartesian_path`                                             | `moveit_msgs/srv/GetCartesianPath` |

MoveIt2 messages are imported defensively (`_HAVE_MOVEIT`), so the joint/IO/
dashboard bridge still runs on a ROS install without `moveit`. The MoveIt2
clients target the UR MoveIt config defaults: planning group `ur_manipulator`,
end-effector link `tool0`, planning frame `base_link`. Pose planning requires
`ur_moveit.launch.py` (a running `move_group`).

## Quick start (Docker + URSim)

```bash
cd docker
docker compose up --build          # bridge container + URSim + ur_robot_driver
```

Then, inside the bridge container:

```bash
python examples/bluesky_move_joints.py     # ophyd -> UR
python examples/reverse_expose_sim.py       # UR -> ophyd (reverse)
```

## Ophyd → UR usage

```python
from bluesky import RunEngine
from bluesky.plans import scan
import bluesky.plan_stubs as bps
from ur_ophyd_bridge import URRobot

RE = RunEngine({})
ur = URRobot(name="ur")
ur.wait_for_connection()

# Coordinated 6-joint move (correct primitive for the arm):
RE(bps.mv(ur.arm, [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]))

# Read TCP pose:
print(ur.tcp.read())

# Toggle a digital output and read it back:
RE(bps.mv(ur.io.do0, 1))
```

## Cartesian / pose planning (MoveIt2)

Pose and Cartesian-path planning are exposed on the shared `RosBridgeNode`
(reachable via `get_bridge_node()`). Each command returns an rclpy future that
`status.py` bridges to an ophyd `Status`:

```python
from ur_ophyd_bridge.ros_node import get_bridge_node

node = get_bridge_node()
node.wait_for_move_group(timeout=10.0)        # requires move_group running

# Plan + execute a full 6-DoF pose goal (position + quaternion):
fut = node.send_pose_goal(
    position=(0.4, 0.1, 0.3),
    quaternion=(0.0, 1.0, 0.0, 0.0),
    velocity_scaling=0.1,
    plan_only=False,                          # True to plan without executing
)

# Straight-line Cartesian path through waypoints, then execute the solution:
cart = node.compute_cartesian_path(waypoints, max_step=0.01)
# feed the returned `solution` trajectory to node.execute_trajectory(...)
```

> **Note:** MoveIt2 is currently wired at the **node level only**. The ophyd
> `URTCPPose` device (`ur.tcp`) remains **read-only** — `URTCPPose.set()` raises
> `NotImplementedError`. Wrapping `send_pose_goal()` in a movable ophyd device
> (so `RE(bps.mv(...))` can command a pose) is the remaining follow-up.

## Development / tests (no ROS required)

```bash
pip install -e ".[dev]"
pytest                              # status + node-logic unit tests use injected fakes
```

## Scope

Fully wired: **joint trajectory motion**, **TCP pose readback**, **digital/analog IO**,
**dashboard commands**, and the **reverse bridge**.

**MoveIt2** pose planning, Cartesian-path planning, and trajectory execution are
wired at the **node level** (`send_pose_goal`, `compute_cartesian_path`,
`execute_trajectory`) but are **not yet exposed as a movable ophyd device** —
`ur.tcp` (`URTCPPose`) stays read-only. Follow-ups: a movable Cartesian ophyd
device on top of `send_pose_goal`, fly-scan capture, and a custom-message
reverse API.
