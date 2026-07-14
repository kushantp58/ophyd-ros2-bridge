"""Unit tests for the rclpy-future -> ophyd-Status bridge.

These use plain fakes for the rclpy ``Future`` surface, so they run without a
ROS environment (only ophyd is required).
"""

import pytest

from ur_ophyd_bridge.status import (
    ros_future_status,
    action_goal_status,
    ActionRejected,
    ActionFailed,
)


class FakeFuture:
    """Minimal stand-in for an rclpy Future."""

    def __init__(self):
        self._cbs = []
        self._result = None
        self._exc = None
        self._done = False

    def add_done_callback(self, cb):
        if self._done:
            cb(self)
        else:
            self._cbs.append(cb)

    def done(self):
        return self._done

    def result(self):
        return self._result

    def exception(self):
        return self._exc

    # test helpers
    def resolve(self, result):
        self._result = result
        self._done = True
        for cb in self._cbs:
            cb(self)

    def fail(self, exc):
        self._exc = exc
        self._done = True
        for cb in self._cbs:
            cb(self)


def test_future_success():
    fut = FakeFuture()
    st = ros_future_status(fut)
    assert not st.done
    fut.resolve("ok")
    st.wait(timeout=1)
    assert st.success


def test_future_exception_propagates():
    fut = FakeFuture()
    st = ros_future_status(fut)
    fut.fail(RuntimeError("boom"))
    with pytest.raises(RuntimeError):
        st.wait(timeout=1)
    assert not st.success


def test_on_result_can_reject():
    fut = FakeFuture()

    def check(res):
        if not res["success"]:
            raise ValueError("service said no")

    st = ros_future_status(fut, on_result=check)
    fut.resolve({"success": False})
    with pytest.raises(ValueError):
        st.wait(timeout=1)


def test_already_resolved_future():
    fut = FakeFuture()
    fut.resolve("done")  # resolves before status attaches
    st = ros_future_status(fut)
    st.wait(timeout=1)
    assert st.success


class FakeGoalHandle:
    def __init__(self, accepted, result_future):
        self.accepted = accepted
        self._rf = result_future

    def get_result_async(self):
        return self._rf


class FakeResult:
    def __init__(self, error_code):
        self.error_code = error_code


class FakeWrappedResult:
    def __init__(self, result):
        self.result = result


def test_action_accepted_and_succeeds():
    result_future = FakeFuture()
    goal_future = FakeFuture()
    st = action_goal_status(
        goal_future, result_ok=lambda r: r.error_code == 0
    )

    goal_future.resolve(FakeGoalHandle(accepted=True, result_future=result_future))
    result_future.resolve(FakeWrappedResult(FakeResult(error_code=0)))
    st.wait(timeout=1)
    assert st.success


def test_action_rejected():
    result_future = FakeFuture()
    goal_future = FakeFuture()
    st = action_goal_status(goal_future)
    goal_future.resolve(FakeGoalHandle(accepted=False, result_future=result_future))
    with pytest.raises(ActionRejected):
        st.wait(timeout=1)


def test_action_result_failure_code():
    result_future = FakeFuture()
    goal_future = FakeFuture()
    st = action_goal_status(goal_future, result_ok=lambda r: r.error_code == 0)
    goal_future.resolve(FakeGoalHandle(accepted=True, result_future=result_future))
    result_future.resolve(FakeWrappedResult(FakeResult(error_code=-1)))
    with pytest.raises(ActionFailed):
        st.wait(timeout=1)
