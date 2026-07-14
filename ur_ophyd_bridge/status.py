"""Bridge rclpy ``Future`` objects to ophyd ``Status`` objects.

Classic ophyd is threaded: ``set()``/``trigger()`` return a :class:`Status`
immediately and the caller (the RunEngine) waits on it. rclpy, meanwhile, owns
its own executor thread where futures resolve. These helpers connect the two by
attaching a done-callback to the rclpy future that marks the ophyd status
finished/failed from whatever thread the executor happens to be running on.

Nothing here imports rclpy: the functions are duck-typed against the small
``Future`` surface we use (``add_done_callback``, ``done``, ``result``,
``exception``, ``cancelled``). That keeps the module unit-testable with plain
fakes and avoids a hard ROS dependency at import time.
"""

from __future__ import annotations

from typing import Any, Callable, Optional

from ophyd.status import StatusBase


class ActionRejected(RuntimeError):
    """Raised into a status when an action server rejects the goal."""


class ActionFailed(RuntimeError):
    """Raised into a status when an action finishes with a non-success code."""


def _settle(status: StatusBase, exc: Optional[BaseException]) -> None:
    """Mark ``status`` finished or failed, tolerating ophyd API differences."""
    try:
        if exc is None:
            status.set_finished()
        else:
            status.set_exception(exc)
    except Exception:
        # Status may already be finished (e.g. timed out). Never let a callback
        # raise on the executor thread — that would take down the ROS node.
        pass


def ros_future_status(
    future: Any,
    *,
    timeout: Optional[float] = None,
    settle_time: Optional[float] = None,
    on_result: Optional[Callable[[Any], None]] = None,
) -> StatusBase:
    """Return an ophyd ``Status`` that finishes when ``future`` resolves.

    Parameters
    ----------
    future:
        Any object exposing ``add_done_callback(cb)`` where ``cb`` receives the
        future, plus ``result()`` / ``exception()`` — i.e. an rclpy future or a
        test fake.
    timeout, settle_time:
        Forwarded to the ophyd status.
    on_result:
        Optional callback invoked with ``future.result()`` on success, *before*
        the status is marked finished. Use it to inspect a service response and
        raise if the response indicates failure.
    """
    status = StatusBase(timeout=timeout, settle_time=settle_time)

    def _done(fut: Any) -> None:
        try:
            exc = fut.exception()
        except Exception as e:  # pragma: no cover - defensive
            _settle(status, e)
            return
        if exc is not None:
            _settle(status, exc)
            return
        try:
            result = fut.result()
            if on_result is not None:
                on_result(result)
        except BaseException as e:  # on_result may raise to signal failure
            _settle(status, e)
            return
        _settle(status, None)

    future.add_done_callback(_done)
    # Guard against a future that resolved before the callback was attached.
    if getattr(future, "done", lambda: False)():
        _done(future)
    return status


def action_goal_status(
    send_goal_future: Any,
    *,
    timeout: Optional[float] = None,
    result_ok: Optional[Callable[[Any], bool]] = None,
) -> StatusBase:
    """Bridge a ``FollowJointTrajectory`` (or any action) goal to a Status.

    The rclpy action flow is two-stage: ``send_goal_future`` resolves to a goal
    *handle* (which tells us if the goal was accepted), and the handle exposes a
    ``get_result_async()`` future that resolves to the final result. This helper
    chains both stages onto a single ophyd status.

    ``result_ok`` receives the action result message and should return ``True``
    on success; if omitted, any non-exception result counts as success.
    """
    status = StatusBase(timeout=timeout)

    def _goal_response(goal_fut: Any) -> None:
        try:
            exc = goal_fut.exception()
            if exc is not None:
                _settle(status, exc)
                return
            goal_handle = goal_fut.result()
        except BaseException as e:  # pragma: no cover - defensive
            _settle(status, e)
            return

        if goal_handle is None or not getattr(goal_handle, "accepted", False):
            _settle(status, ActionRejected("goal rejected by action server"))
            return

        result_future = goal_handle.get_result_async()

        def _result_response(res_fut: Any) -> None:
            try:
                exc = res_fut.exception()
                if exc is not None:
                    _settle(status, exc)
                    return
                wrapped = res_fut.result()
            except BaseException as e:  # pragma: no cover - defensive
                _settle(status, e)
                return
            result = getattr(wrapped, "result", wrapped)
            if result_ok is not None and not result_ok(result):
                _settle(status, ActionFailed(f"action failed: {result}"))
            else:
                _settle(status, None)

        result_future.add_done_callback(_result_response)

    send_goal_future.add_done_callback(_goal_response)
    return status
