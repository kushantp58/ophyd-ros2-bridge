"""Expose ophyd devices to the ROS2 graph (the "vice versa" direction).

For each registered ophyd device the server:

* publishes the device's ``read()`` values as JSON on ``~/<key>/state``
  (``std_msgs/String``) on a timer, and
* offers a ``~/<key>/set`` service (``example_interfaces/SetBool`` for on/off, or
  a JSON-payload ``example_interfaces/Trigger``-style call) — but to stay
  dependency-light and generic we use ``std_srvs/srv/Trigger`` for "do the
  configured action" and a JSON ``std_msgs``-based set via a parameter.

To keep phase 1 free of custom ``.srv`` files, the settable interface uses
``example_interfaces/srv/SetBool``-like semantics through
``rcl_interfaces``-independent ``std_srvs``. Concretely: a float setpoint is
delivered on ``~/<key>/setpoint`` (``std_msgs/Float64``) and applied via
``dev.set(value)``; the result is republished on the state topic. This is the
simplest robust generic path; a richer typed API is a documented follow-up.
"""

from __future__ import annotations

import json
from typing import Dict, Mapping

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float64
from std_srvs.srv import Trigger


def _json_default(o):
    try:
        return float(o)
    except Exception:
        return str(o)


class OphydRosServer(Node):
    """Publish ophyd reads and accept setpoints for a set of ophyd devices.

    Parameters
    ----------
    devices:
        Mapping of ``key -> ophyd device``. ``key`` becomes the topic namespace
        segment (must be a valid ROS name token). Each device must expose
        ``read()``; settable devices must expose ``set(value)`` returning an
        ophyd ``Status``.
    publish_period:
        Seconds between state publications.
    """

    def __init__(
        self,
        devices: Mapping[str, object],
        *,
        node_name: str = "ophyd_ros_server",
        publish_period: float = 0.2,
    ) -> None:
        super().__init__(node_name)
        self._devices = dict(devices)
        self._state_pubs: Dict[str, "rclpy.publisher.Publisher"] = {}

        for key, dev in self._devices.items():
            self._state_pubs[key] = self.create_publisher(
                String, f"~/{key}/state", 10
            )
            # Setpoint subscriber (only meaningful for settable devices).
            self.create_subscription(
                Float64,
                f"~/{key}/setpoint",
                self._make_setpoint_cb(key),
                10,
            )
            # Trigger service to force an immediate re-read/publish.
            self.create_service(
                Trigger,
                f"~/{key}/read",
                self._make_read_srv(key),
            )

        self.create_timer(publish_period, self._publish_all)
        self.get_logger().info(
            f"OphydRosServer exposing {len(self._devices)} device(s): "
            f"{', '.join(self._devices)}"
        )

    # ------------------------------------------------------------------ #
    def _read_json(self, key: str) -> str:
        dev = self._devices[key]
        try:
            reading = dev.read()
        except Exception as e:  # keep the node alive on a bad read
            return json.dumps({"error": str(e)})
        return json.dumps(reading, default=_json_default)

    def _publish_all(self) -> None:
        for key, pub in self._state_pubs.items():
            msg = String()
            msg.data = self._read_json(key)
            pub.publish(msg)

    def _make_setpoint_cb(self, key: str):
        dev = self._devices[key]

        def _cb(msg: Float64) -> None:
            if not hasattr(dev, "set"):
                self.get_logger().warn(f"device '{key}' is not settable")
                return
            try:
                status = dev.set(msg.data)
                # Don't block the executor waiting; log completion async.
                if hasattr(status, "add_callback"):
                    status.add_callback(
                        lambda *a, **k: self.get_logger().info(
                            f"'{key}' set to {msg.data} "
                            f"(success={getattr(status, 'success', '?')})"
                        )
                    )
            except Exception as e:
                self.get_logger().error(f"set '{key}'={msg.data} failed: {e}")

        return _cb

    def _make_read_srv(self, key: str):
        def _srv(request, response):
            response.success = True
            response.message = self._read_json(key)
            return response

        return _srv


def _build_demo_devices() -> Dict[str, object]:
    """A dependency-light demo: a simulated axis + the UR arm if reachable."""
    from ophyd.sim import SynAxis

    devices: Dict[str, object] = {"sim_axis": SynAxis(name="sim_axis")}
    try:
        from ..devices import URRobot

        ur = URRobot(name="ur")
        devices["ur_arm"] = ur.arm
    except Exception:
        pass
    return devices


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OphydRosServer(_build_demo_devices())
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
