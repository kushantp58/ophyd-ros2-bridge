"""Logic tests for RosBridgeNode caching and trajectory-goal building.

Requires rclpy (and control_msgs / sensor_msgs / trajectory_msgs), so these are
skipped automatically off a sourced ROS2 Jazzy environment (e.g. the Windows
host); they run inside the bridge container.
"""

import types

import pytest

rclpy = pytest.importorskip("rclpy")
pytest.importorskip("control_msgs")


@pytest.fixture(scope="module")
def rclpy_ctx():
    if not rclpy.ok():
        rclpy.init()
    yield
    # Leave rclpy up for other tests in the session; explicit shutdown is fine
    # here because this is the only rclpy-using module.
    if rclpy.ok():
        rclpy.shutdown()


@pytest.fixture
def node(rclpy_ctx):
    from ur_ophyd_bridge.ros_node import RosBridgeNode

    n = RosBridgeNode(node_name="test_bridge")
    yield n
    n.destroy_node()


def _make_joint_state(names, positions):
    from sensor_msgs.msg import JointState
    from builtin_interfaces.msg import Time

    msg = JointState()
    msg.header.stamp = Time(sec=42, nanosec=0)
    msg.name = list(names)
    msg.position = list(positions)
    msg.velocity = [0.0] * len(names)
    return msg


def test_joint_state_caching(node):
    from ur_ophyd_bridge.ros_node import UR_JOINT_NAMES

    positions = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    node._on_joint_states(_make_joint_state(UR_JOINT_NAMES, positions))

    assert node.has_joint_data()
    assert node.get_all_positions() == pytest.approx(positions)
    pos, vel, stamp = node.get_joint_state("elbow_joint")
    assert pos == pytest.approx(0.3)
    assert stamp == pytest.approx(42.0)


def test_send_trajectory_validates_length(node):
    with pytest.raises(ValueError):
        node.send_trajectory([0.0, 0.0])  # too few for 6 joints


def test_send_trajectory_builds_goal(node, monkeypatch):
    captured = {}

    def fake_send_goal_async(goal):
        captured["goal"] = goal
        return types.SimpleNamespace(add_done_callback=lambda cb: None)

    monkeypatch.setattr(node._traj_client, "send_goal_async", fake_send_goal_async)

    targets = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
    node.send_trajectory(targets, time_from_start=3.0)

    goal = captured["goal"]
    traj = goal.trajectory
    assert list(traj.joint_names) == list(node.joint_names)
    assert len(traj.points) == 1
    assert list(traj.points[0].positions) == pytest.approx(targets)
    assert traj.points[0].time_from_start.sec == 3


def test_unknown_dashboard_command(node):
    with pytest.raises(ValueError):
        node.call_dashboard("self_destruct")
