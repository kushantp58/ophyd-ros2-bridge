"""TCP (tool center point) pose as an ophyd device.

Phase 1 is **read-only**: the pose is looked up from tf2 (``base`` -> ``tool0``)
and surfaced as position + quaternion signals so Bluesky can record where the
tool is. Cartesian *motion* needs MoveIt2 or a UR Cartesian controller and is a
documented follow-up — :meth:`URTCPPose.set` raises ``NotImplementedError``.
"""

from __future__ import annotations

from typing import Dict

from ophyd.status import Status

from ..ros_node import get_bridge_node


class URTCPPose:
    """Read-only ophyd-compatible device reporting the TCP pose via tf2."""

    _FIELDS = ("x", "y", "z", "qx", "qy", "qz", "qw")
    _UNITS = {
        "x": "m", "y": "m", "z": "m",
        "qx": "", "qy": "", "qz": "", "qw": "",
    }

    def __init__(self, *, name: str, parent=None) -> None:
        self.name = name
        self.parent = parent
        self._node = get_bridge_node()

    @property
    def root(self):
        return self.parent.root if self.parent is not None else self

    def _pose(self) -> Dict[str, float]:
        try:
            return self._node.lookup_tcp()
        except Exception:
            # tf not ready yet — report NaNs rather than raising during a scan.
            return {f: float("nan") for f in self._FIELDS}

    def trigger(self) -> Status:
        st = Status(obj=self)
        st.set_finished()
        return st

    def read(self):
        pose = self._pose()
        return {
            f"{self.name}_{f}": {"value": pose[f], "timestamp": 0.0}
            for f in self._FIELDS
        }

    def describe(self):
        return {
            f"{self.name}_{f}": {
                "source": f"ros:tf:{self._node.base_frame}->{self._node.tool_frame}:{f}",
                "dtype": "number",
                "shape": [],
                "units": self._UNITS[f],
            }
            for f in self._FIELDS
        }

    def read_configuration(self):
        return {}

    def describe_configuration(self):
        return {}

    @property
    def hints(self):
        return {"fields": [f"{self.name}_{f}" for f in ("x", "y", "z")]}

    def set(self, value):
        raise NotImplementedError(
            "Cartesian motion is not implemented in phase 1. Command joint space "
            "via URArm, or add a MoveIt2 / UR Cartesian-controller backend."
        )
