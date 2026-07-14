"""The single, shared rclpy node that every ophyd device talks to.

Design
------
One :class:`RosBridgeNode` is created per process and spun by a
``MultiThreadedExecutor`` running in a **daemon background thread**. Ophyd
devices never spin the executor themselves; they only:

* read thread-safe caches (``get_joint_state``, ``lookup_tcp``, ``get_io``), or
* submit commands that return rclpy futures (``send_trajectory``,
  ``set_io``, ``call_dashboard``), which are handed to
  :mod:`ur_ophyd_bridge.status` to become ophyd ``Status`` objects.

All rclpy imports are local to this module and to call sites, so the rest of the
package (and the unit tests) can be imported without a sourced ROS environment.
"""

from __future__ import annotations

import threading
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_srvs.srv import Trigger

import tf2_ros

# ur_msgs is only present when the UR driver is installed. Import defensively so
# joint/pose/dashboard features still work on a minimal ROS install.
try:
    from ur_msgs.srv import SetIO
    from ur_msgs.msg import IOStates

    _HAVE_UR_MSGS = True
except ImportError:  # pragma: no cover - depends on ROS env
    SetIO = None
    IOStates = None
    _HAVE_UR_MSGS = False


# UR e-series / CB3 canonical joint order.
UR_JOINT_NAMES: Tuple[str, ...] = (
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
)

DEFAULT_TRAJECTORY_ACTION = (
    "/scaled_joint_trajectory_controller/follow_joint_trajectory"
)
DEFAULT_JOINT_STATES_TOPIC = "/joint_states"
DEFAULT_IO_STATES_TOPIC = "/io_and_status_controller/io_states"
DEFAULT_SET_IO_SERVICE = "/io_and_status_controller/set_io"
DEFAULT_BASE_FRAME = "base"
DEFAULT_TOOL_FRAME = "tool0"

# UR SetIO function-code constants (from ur_msgs/srv/SetIO).
FUN_SET_DIGITAL_OUT = 1
FUN_SET_ANALOG_OUT = 3
FUN_SET_TOOL_VOLTAGE = 4


class RosBridgeNode(Node):
    """A single rclpy node aggregating every UR interface the bridge needs."""

    def __init__(
        self,
        *,
        node_name: str = "ur_ophyd_bridge",
        joint_names: Tuple[str, ...] = UR_JOINT_NAMES,
        trajectory_action: str = DEFAULT_TRAJECTORY_ACTION,
        joint_states_topic: str = DEFAULT_JOINT_STATES_TOPIC,
        io_states_topic: str = DEFAULT_IO_STATES_TOPIC,
        set_io_service: str = DEFAULT_SET_IO_SERVICE,
        dashboard_ns: str = "/dashboard_client",
        base_frame: str = DEFAULT_BASE_FRAME,
        tool_frame: str = DEFAULT_TOOL_FRAME,
    ) -> None:
        super().__init__(node_name)
        self.joint_names = tuple(joint_names)
        self.base_frame = base_frame
        self.tool_frame = tool_frame
        self._cb = ReentrantCallbackGroup()

        # ---- caches (guarded by _lock) ----
        self._lock = threading.Lock()
        self._joint_positions: Dict[str, float] = {}
        self._joint_velocities: Dict[str, float] = {}
        self._joint_stamp: Optional[float] = None
        self._digital_out: Dict[int, int] = {}
        self._digital_in: Dict[int, int] = {}
        self._analog_out: Dict[int, float] = {}
        self._analog_in: Dict[int, float] = {}

        # ---- joint states (BEST_EFFORT matches ros2_control broadcasters) ----
        js_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(
            JointState,
            joint_states_topic,
            self._on_joint_states,
            js_qos,
            callback_group=self._cb,
        )

        # ---- trajectory action client ----
        self._traj_client = ActionClient(
            self,
            FollowJointTrajectory,
            trajectory_action,
            callback_group=self._cb,
        )

        # ---- tf2 for TCP pose ----
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(
            self._tf_buffer, self, spin_thread=False
        )

        # ---- IO ----
        self._set_io_client = None
        if _HAVE_UR_MSGS:
            self.create_subscription(
                IOStates,
                io_states_topic,
                self._on_io_states,
                10,
                callback_group=self._cb,
            )
            self._set_io_client = self.create_client(
                SetIO, set_io_service, callback_group=self._cb
            )

        # ---- dashboard Trigger services ----
        self._dashboard_ns = dashboard_ns.rstrip("/")
        self._dashboard_clients: Dict[str, "rclpy.client.Client"] = {}
        for cmd in ("power_on", "power_off", "brake_release", "play", "stop"):
            self._dashboard_clients[cmd] = self.create_client(
                Trigger, f"{self._dashboard_ns}/{cmd}", callback_group=self._cb
            )

    # ------------------------------------------------------------------ #
    # Subscription callbacks (run on the executor thread)                #
    # ------------------------------------------------------------------ #
    def _on_joint_states(self, msg: JointState) -> None:
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        with self._lock:
            for i, name in enumerate(msg.name):
                if i < len(msg.position):
                    self._joint_positions[name] = msg.position[i]
                if i < len(msg.velocity):
                    self._joint_velocities[name] = msg.velocity[i]
            self._joint_stamp = stamp

    def _on_io_states(self, msg: "IOStates") -> None:
        with self._lock:
            for pin in msg.digital_out_states:
                self._digital_out[pin.pin] = int(pin.state)
            for pin in msg.digital_in_states:
                self._digital_in[pin.pin] = int(pin.state)
            for pin in msg.analog_out_states:
                self._analog_out[pin.pin] = float(pin.state)
            for pin in msg.analog_in_states:
                self._analog_in[pin.pin] = float(pin.state)

    # ------------------------------------------------------------------ #
    # Thread-safe getters (called from ophyd/RunEngine threads)          #
    # ------------------------------------------------------------------ #
    def get_joint_state(self, name: str) -> Tuple[float, float, Optional[float]]:
        """Return ``(position, velocity, timestamp)`` for a joint."""
        with self._lock:
            return (
                self._joint_positions.get(name, float("nan")),
                self._joint_velocities.get(name, 0.0),
                self._joint_stamp,
            )

    def get_all_positions(self) -> List[float]:
        with self._lock:
            return [
                self._joint_positions.get(n, float("nan"))
                for n in self.joint_names
            ]

    def get_digital_out(self, pin: int) -> Optional[int]:
        with self._lock:
            return self._digital_out.get(pin)

    def get_digital_in(self, pin: int) -> Optional[int]:
        with self._lock:
            return self._digital_in.get(pin)

    def get_analog_out(self, pin: int) -> Optional[float]:
        with self._lock:
            return self._analog_out.get(pin)

    def get_analog_in(self, pin: int) -> Optional[float]:
        with self._lock:
            return self._analog_in.get(pin)

    def lookup_tcp(self) -> Dict[str, float]:
        """Return the TCP pose (base -> tool) as x/y/z + quaternion.

        Raises ``tf2_ros.TransformException`` if the transform is unavailable.
        """
        from rclpy.time import Time

        tf = self._tf_buffer.lookup_transform(
            self.base_frame, self.tool_frame, Time()
        )
        t = tf.transform.translation
        q = tf.transform.rotation
        return {
            "x": t.x, "y": t.y, "z": t.z,
            "qx": q.x, "qy": q.y, "qz": q.z, "qw": q.w,
        }

    # ------------------------------------------------------------------ #
    # Command methods (return rclpy futures for status.py to bridge)     #
    # ------------------------------------------------------------------ #
    def send_trajectory(
        self,
        positions: List[float],
        *,
        time_from_start: float = 5.0,
        joint_names: Optional[Tuple[str, ...]] = None,
    ):
        """Send a single-point ``FollowJointTrajectory`` goal.

        Returns the ``send_goal_async`` future (a goal-handle future). Pair it
        with :func:`ur_ophyd_bridge.status.action_goal_status`.
        """
        names = tuple(joint_names) if joint_names else self.joint_names
        if len(positions) != len(names):
            raise ValueError(
                f"expected {len(names)} positions, got {len(positions)}"
            )

        point = JointTrajectoryPoint()
        point.positions = [float(p) for p in positions]
        sec = int(time_from_start)
        point.time_from_start = Duration(
            sec=sec, nanosec=int((time_from_start - sec) * 1e9)
        )

        traj = JointTrajectory()
        traj.joint_names = list(names)
        traj.points = [point]

        goal = FollowJointTrajectory.Goal()
        goal.trajectory = traj

        return self._traj_client.send_goal_async(goal)

    def cancel_trajectory(self):
        """Best-effort cancel of all trajectory goals; returns a future or None."""
        try:
            return self._traj_client._cancel_all_goals_async()  # noqa: SLF001
        except Exception:
            return None

    def set_io(self, fun: int, pin: int, state: float):
        """Call ``io_and_status_controller/set_io``; returns a service future."""
        if self._set_io_client is None:
            raise RuntimeError(
                "ur_msgs not available — SetIO service unsupported on this ROS "
                "install"
            )
        req = SetIO.Request()
        req.fun = int(fun)
        req.pin = int(pin)
        req.state = float(state)
        return self._set_io_client.call_async(req)

    def call_dashboard(self, command: str):
        """Call a ``std_srvs/Trigger`` dashboard service; returns its future."""
        client = self._dashboard_clients.get(command)
        if client is None:
            raise ValueError(f"unknown dashboard command: {command!r}")
        return client.call_async(Trigger.Request())

    # ------------------------------------------------------------------ #
    # Readiness helpers                                                   #
    # ------------------------------------------------------------------ #
    def wait_for_trajectory_server(self, timeout: float = 10.0) -> bool:
        return self._traj_client.wait_for_server(timeout_sec=timeout)

    def has_joint_data(self) -> bool:
        with self._lock:
            return self._joint_stamp is not None


# ====================================================================== #
# Process-wide singleton + background executor                           #
# ====================================================================== #
_node: Optional[RosBridgeNode] = None
_executor: Optional[MultiThreadedExecutor] = None
_spin_thread: Optional[threading.Thread] = None
_singleton_lock = threading.Lock()


def get_bridge_node(**kwargs) -> RosBridgeNode:
    """Return the shared :class:`RosBridgeNode`, creating & spinning it once.

    ``kwargs`` are forwarded to the constructor on first call and ignored
    thereafter. Safe to call from any thread and any number of ophyd devices.
    """
    global _node, _executor, _spin_thread
    with _singleton_lock:
        if _node is not None:
            return _node

        if not rclpy.ok():
            rclpy.init()

        _node = RosBridgeNode(**kwargs)
        _executor = MultiThreadedExecutor()
        _executor.add_node(_node)

        def _spin() -> None:
            try:
                _executor.spin()
            except Exception:
                # rclpy shutdown races raise here; nothing to do on teardown.
                pass

        _spin_thread = threading.Thread(
            target=_spin, name="ur-ophyd-ros-executor", daemon=True
        )
        _spin_thread.start()
        return _node


def shutdown_bridge_node() -> None:
    """Tear down the shared node/executor. Idempotent."""
    global _node, _executor, _spin_thread
    with _singleton_lock:
        if _executor is not None:
            try:
                _executor.shutdown()
            except Exception:
                pass
        if _node is not None:
            try:
                _node.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:
                pass
        _node = None
        _executor = None
        _spin_thread = None
