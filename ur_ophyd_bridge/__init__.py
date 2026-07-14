"""ur_ophyd_bridge: bidirectional bridge between a Universal Robots arm
(ROS2 Jazzy / ros2_control) and Bluesky/ophyd.

Ophyd -> UR:
    from ur_ophyd_bridge import URRobot
    ur = URRobot(name="ur")           # use directly in Bluesky plans

UR -> Ophyd (reverse):
    from ur_ophyd_bridge.reverse import OphydRosServer

The ROS-dependent names below are imported lazily (PEP 562) so that pure
submodules such as ``ur_ophyd_bridge.status`` can be imported and unit-tested
without a sourced ROS2 environment (no rclpy required).
"""

__version__ = "0.1.0"

# name -> submodule providing it. Resolved on first attribute access.
_LAZY = {
    "RosBridgeNode": "ros_node",
    "get_bridge_node": "ros_node",
    "shutdown_bridge_node": "ros_node",
    "URArm": "devices",
    "URJoint": "devices",
    "URTCPPose": "devices",
    "URDigitalIO": "devices",
    "URAnalogIO": "devices",
    "URIOBank": "devices",
    "URDashboard": "devices",
    "URRobot": "devices",
}

__all__ = ["__version__", *_LAZY.keys()]


def __getattr__(name):
    """Lazily import ROS-dependent symbols (needs rclpy at access time)."""
    module = _LAZY.get(name)
    if module is None:
        raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
    import importlib

    mod = importlib.import_module(f".{module}", __name__)
    return getattr(mod, name)


def __dir__():
    return sorted(__all__)
