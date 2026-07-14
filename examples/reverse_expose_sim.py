"""UR -> Ophyd (reverse): expose an ophyd device on the ROS2 graph.

Run inside the bridge container:

    python examples/reverse_expose_sim.py

Then, from another sourced ROS2 shell in the same container/graph:

    ros2 topic echo /ophyd_ros_server/sim_axis/state
    ros2 topic pub --once /ophyd_ros_server/sim_axis/setpoint std_msgs/msg/Float64 "{data: 3.0}"
    ros2 service call /ophyd_ros_server/sim_axis/read std_srvs/srv/Trigger

You should see the SynAxis state JSON update to reflect the new setpoint.
"""

import rclpy
from ophyd.sim import SynAxis

from ur_ophyd_bridge.reverse import OphydRosServer


def main() -> None:
    rclpy.init()
    axis = SynAxis(name="sim_axis")
    devices = {"sim_axis": axis}

    # Optionally also expose a real UR arm if the driver is up:
    try:
        from ur_ophyd_bridge import URRobot

        ur = URRobot(name="ur")
        devices["ur_arm"] = ur.arm
        print("UR arm detected — also exposing 'ur_arm'.")
    except Exception as e:  # noqa: BLE001
        print(f"(UR arm not exposed: {e})")

    node = OphydRosServer(devices)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
