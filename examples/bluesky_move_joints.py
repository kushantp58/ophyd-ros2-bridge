"""Ophyd -> UR: drive the arm from a Bluesky RunEngine.

Run inside the bridge container (ROS sourced, ur_robot_driver connected to
URSim or a real robot):

    python examples/bluesky_move_joints.py
"""

import time

from bluesky import RunEngine
import bluesky.plan_stubs as bps

from ur_ophyd_bridge import URRobot


def main() -> None:
    RE = RunEngine({})
    ur = URRobot(name="ur")

    print("Waiting for trajectory action server...")
    if not ur.wait_for_connection(timeout=15.0):
        raise SystemExit(
            "No trajectory action server. Is ur_robot_driver running and the "
            "controller active?"
        )

    # Let /joint_states populate.
    for _ in range(50):
        if ur._node.has_joint_data():
            break
        time.sleep(0.1)
    print("Current joint positions:", ur.arm.position)

    # 1) Coordinated whole-arm move (the correct primitive).
    home = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
    print(f"Moving arm to {home} ...")
    RE(bps.mv(ur.arm, home))
    print("Arm reading:", ur.arm.read())

    # 2) Record the TCP pose.
    print("TCP pose:", ur.tcp.read())

    # 3) Step a single joint through a small 1-D scan, reading TCP each step.
    print("Scanning shoulder_pan_joint...")
    for target in (-0.2, 0.0, 0.2):
        pose = list(home)
        pose[0] = target
        RE(bps.mv(ur.arm, pose))
        print(f"  q0={target:+.2f} -> tcp={ur.tcp.read()}")

    print("Done.")


if __name__ == "__main__":
    main()
