# ur-ophyd-bridge

A bidirectional bridge between a **Universal Robots** arm driven by the
[UR ROS2 Driver](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/)
on **ROS2 Jazzy** ([ros2_control](https://control.ros.org/jazzy/index.html))
and **[Bluesky/ophyd](https://blueskyproject.io/ophyd/architecture.html)**.

- **Ophyd → UR** — the UR arm is exposed as classic ophyd `Device`s so a Bluesky
  `RunEngine` can move joints, read the TCP pose, toggle IO, and issue dashboard
  commands as ordinary plan steps.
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

## Development / tests (no ROS required)

```bash
pip install -e ".[dev]"
pytest                              # status + node-logic unit tests use injected fakes
```

## Scope (phase 1)

Fully wired: **joint trajectory motion**, **TCP pose readback**, **digital/analog IO**,
**dashboard commands**, and the **reverse bridge**. Cartesian *motion*, fly-scan
capture, and a custom-message reverse API are documented follow-ups — see the
bottom of `docs`/the plan.
