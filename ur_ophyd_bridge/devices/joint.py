"""Joint-space ophyd devices for the UR arm.

* :class:`URJoint` — a single joint as a movable ophyd positioner. Moving one
  joint still sends a full 6-joint trajectory (other joints held at their
  current position), because ``FollowJointTrajectory`` commands the whole group.
* :class:`URArm` — the coordinated 6-joint device; ``set([...])`` sends one
  multi-joint trajectory. This is the correct primitive for arm motion.
"""

from __future__ import annotations

from typing import List, Optional

from ophyd import Component as Cpt
from ophyd import Device, Signal
from ophyd.positioner import PositionerBase
from ophyd.status import Status

from ..ros_node import get_bridge_node, UR_JOINT_NAMES
from ..status import action_goal_status


def _trajectory_result_ok(result) -> bool:
    """FollowJointTrajectory.Result.error_code == 0 (SUCCESSFUL)."""
    return getattr(result, "error_code", 0) == 0


class URJoint(PositionerBase):
    """A single UR joint exposed as an ophyd positioner.

    ``set(target)`` builds a full-group trajectory with every *other* joint held
    at its currently-reported position. This is safe for interactive/stepwise
    motion but for coordinated moves prefer :class:`URArm`.
    """

    def __init__(
        self,
        joint_name: str,
        *,
        name: str,
        move_time: float = 5.0,
        settle_time: Optional[float] = None,
        **kwargs,
    ) -> None:
        super().__init__(name=name, settle_time=settle_time, **kwargs)
        self._joint_name = joint_name
        self._move_time = move_time
        self._node = get_bridge_node()
        self._last_status: Optional[Status] = None

    @property
    def joint_name(self) -> str:
        return self._joint_name

    @property
    def position(self) -> float:
        pos, _vel, _stamp = self._node.get_joint_state(self._joint_name)
        return pos

    def set(self, value: float, *, moved_cb=None, timeout=None) -> Status:
        return self.move(value, moved_cb=moved_cb, timeout=timeout, wait=False)

    def move(self, position, *, wait=False, moved_cb=None, timeout=None):
        # Hold all other joints at their current position.
        targets: List[float] = list(self._node.get_all_positions())
        try:
            idx = self._node.joint_names.index(self._joint_name)
        except ValueError as e:  # pragma: no cover - misconfiguration
            st = Status(obj=self)
            st.set_exception(e)
            return st
        targets[idx] = float(position)

        self._run_subs(sub_type=self.SUB_START, timestamp=None)
        goal_future = self._node.send_trajectory(
            targets,
            time_from_start=self._move_time,
            joint_names=self._node.joint_names,
        )
        status = action_goal_status(
            goal_future,
            timeout=timeout or (self._move_time + 10.0),
            result_ok=_trajectory_result_ok,
        )
        self._last_status = status

        def _finished(*args, **kwargs):
            self._done_moving(success=status.success)

        status.add_callback(_finished)
        if moved_cb is not None:
            status.add_callback(lambda *a, **k: moved_cb(obj=self))
        if wait:
            from ophyd.status import wait as status_wait

            status_wait(status)
        return status

    def stop(self, *, success=False):
        self._node.cancel_trajectory()
        super().stop(success=success)

    def read(self):
        pos, _vel, stamp = self._node.get_joint_state(self._joint_name)
        return {self.name: {"value": pos, "timestamp": stamp or 0.0}}

    def describe(self):
        return {
            self.name: {
                "source": f"ros:joint:{self._joint_name}",
                "dtype": "number",
                "shape": [],
                "units": "rad",
            }
        }

    @property
    def hints(self):
        return {"fields": [self.name]}


class URArm(Device, PositionerBase):
    """The coordinated 6-joint UR arm.

    ``set([q0..q5])`` sends a single ``FollowJointTrajectory`` goal for all
    joints — the correct way to command whole-arm motion. ``read()`` reports
    every joint position.
    """

    def __init__(
        self,
        *,
        name: str,
        move_time: float = 5.0,
        joint_names=UR_JOINT_NAMES,
        **kwargs,
    ) -> None:
        # PositionerBase.__init__ needs name; Device handles components.
        super().__init__(name=name, **kwargs)
        self._move_time = move_time
        self._joint_names = tuple(joint_names)
        self._node = get_bridge_node()

    @property
    def position(self) -> List[float]:
        return self._node.get_all_positions()

    def set(self, value, *, timeout=None) -> Status:
        return self.move(value, wait=False, timeout=timeout)

    def move(self, positions, *, wait=False, timeout=None, moved_cb=None):
        positions = list(positions)
        if len(positions) != len(self._joint_names):
            st = Status(obj=self)
            st.set_exception(
                ValueError(
                    f"URArm.move expects {len(self._joint_names)} joint targets, "
                    f"got {len(positions)}"
                )
            )
            return st

        self._run_subs(sub_type=self.SUB_START, timestamp=None)
        goal_future = self._node.send_trajectory(
            positions,
            time_from_start=self._move_time,
            joint_names=self._joint_names,
        )
        status = action_goal_status(
            goal_future,
            timeout=timeout or (self._move_time + 10.0),
            result_ok=_trajectory_result_ok,
        )

        def _finished(*a, **k):
            self._done_moving(success=status.success)

        status.add_callback(_finished)
        if moved_cb is not None:
            status.add_callback(lambda *a, **k: moved_cb(obj=self))
        if wait:
            from ophyd.status import wait as status_wait

            status_wait(status)
        return status

    def stop(self, *, success=False):
        self._node.cancel_trajectory()
        super().stop(success=success)

    def read(self):
        out = {}
        for jn in self._joint_names:
            pos, _vel, stamp = self._node.get_joint_state(jn)
            out[f"{self.name}_{jn}"] = {"value": pos, "timestamp": stamp or 0.0}
        return out

    def describe(self):
        return {
            f"{self.name}_{jn}": {
                "source": f"ros:joint:{jn}",
                "dtype": "number",
                "shape": [],
                "units": "rad",
            }
            for jn in self._joint_names
        }

    @property
    def hints(self):
        return {"fields": [f"{self.name}_{jn}" for jn in self._joint_names]}

    def wait_for_connection(self, timeout: float = 10.0) -> bool:
        return self._node.wait_for_trajectory_server(timeout=timeout)
