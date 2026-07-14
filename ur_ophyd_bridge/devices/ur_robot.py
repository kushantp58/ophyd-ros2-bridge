"""Top-level UR robot device composing arm, TCP pose, IO, and dashboard.

    from ur_ophyd_bridge import URRobot
    ur = URRobot(name="ur")
    ur.wait_for_connection()

    RE(bps.mv(ur.arm, [0, -1.57, 1.57, -1.57, -1.57, 0]))
    ur.tcp.read()
    RE(bps.mv(ur.io.do0, 1))
    ur.dashboard.brake_release().wait()

``URRobot`` is deliberately a plain container (not an ophyd ``Device`` subclass
with ``Component``s) because its children have heterogeneous, hand-rolled
interfaces (a positioner, a tf reader, an IO bank, a service wrapper). It still
presents ``read``/``describe``/``trigger`` so it can be used as a Bluesky
detector/readable.
"""

from __future__ import annotations

from ophyd.status import Status

from ..ros_node import get_bridge_node, UR_JOINT_NAMES
from .joint import URArm
from .cartesian import URTCPPose
from .io import URIOBank
from .dashboard import URDashboard


class URRobot:
    def __init__(
        self,
        *,
        name: str = "ur",
        move_time: float = 5.0,
        joint_names=UR_JOINT_NAMES,
        with_io: bool = True,
        with_dashboard: bool = True,
    ) -> None:
        self.name = name
        self.parent = None
        self._node = get_bridge_node()

        self.arm = URArm(
            name=f"{name}_arm", move_time=move_time, joint_names=joint_names
        )
        self.tcp = URTCPPose(name=f"{name}_tcp", parent=self)
        self.io = URIOBank(name=f"{name}_io", parent=self) if with_io else None
        self.dashboard = (
            URDashboard(name=f"{name}_dashboard", parent=self)
            if with_dashboard
            else None
        )

    @property
    def root(self):
        return self

    def _children(self):
        for child in (self.arm, self.tcp, self.io):
            if child is not None:
                yield child

    def wait_for_connection(self, timeout: float = 10.0) -> bool:
        return self.arm.wait_for_connection(timeout=timeout)

    def read(self):
        out = {}
        for child in self._children():
            out.update(child.read())
        return out

    def describe(self):
        out = {}
        for child in self._children():
            out.update(child.describe())
        return out

    def read_configuration(self):
        return {}

    def describe_configuration(self):
        return {}

    def trigger(self):
        st = Status(obj=self)
        st.set_finished()
        return st

    @property
    def hints(self):
        fields = []
        for child in self._children():
            fields.extend(getattr(child, "hints", {}).get("fields", []))
        return {"fields": fields}
