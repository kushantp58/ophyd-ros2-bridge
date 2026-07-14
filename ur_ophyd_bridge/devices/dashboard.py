"""UR dashboard commands (power/brake/program) as Status-returning methods.

Each method calls a ``std_srvs/Trigger`` service under ``/dashboard_client`` and
returns an ophyd ``Status`` that completes when the service responds. These are
intended for use in Bluesky plans via ``bps.wait`` on the returned status, e.g.::

    yield from bps.mv(...)                 # not applicable — these are actions
    st = ur.dashboard.brake_release(); st.wait()
"""

from __future__ import annotations

from ophyd.status import Status

from ..ros_node import get_bridge_node
from ..status import ros_future_status


def _trigger_ok(response) -> None:
    if response is not None and hasattr(response, "success") and not response.success:
        msg = getattr(response, "message", "")
        raise RuntimeError(f"dashboard command failed: {msg}")


class URDashboard:
    """Thin wrapper over the UR dashboard Trigger services."""

    def __init__(self, *, name: str, parent=None, timeout: float = 10.0) -> None:
        self.name = name
        self.parent = parent
        self._timeout = timeout
        self._node = get_bridge_node()

    @property
    def root(self):
        return self.parent.root if self.parent is not None else self

    def _call(self, command: str) -> Status:
        future = self._node.call_dashboard(command)
        return ros_future_status(
            future, timeout=self._timeout, on_result=_trigger_ok
        )

    def power_on(self) -> Status:
        return self._call("power_on")

    def power_off(self) -> Status:
        return self._call("power_off")

    def brake_release(self) -> Status:
        return self._call("brake_release")

    def play(self) -> Status:
        return self._call("play")

    def stop(self) -> Status:
        return self._call("stop")

    # ophyd-compatible no-op read surface so it can live inside a Device tree.
    def read(self):
        return {}

    def describe(self):
        return {}

    def read_configuration(self):
        return {}

    def describe_configuration(self):
        return {}

    def trigger(self):
        st = Status(obj=self)
        st.set_finished()
        return st
