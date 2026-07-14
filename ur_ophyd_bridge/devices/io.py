"""Digital and analog IO exposed as ophyd Signals.

Values are read from the cached ``io_and_status_controller/io_states`` topic;
``put`` calls the ``set_io`` service and returns a Status that completes when the
service responds.
"""

from __future__ import annotations

from typing import Iterable, Optional

from ophyd import Signal
from ophyd.status import Status

from ..ros_node import (
    get_bridge_node,
    FUN_SET_DIGITAL_OUT,
    FUN_SET_ANALOG_OUT,
)
from ..status import ros_future_status


def _set_io_ok(response) -> None:
    """Raise if the SetIO response reports failure."""
    if response is not None and hasattr(response, "success") and not response.success:
        raise RuntimeError("set_io service returned success=False")


class URDigitalIO(Signal):
    """A single digital output pin (settable) / input pin (read-only)."""

    def __init__(self, pin: int, *, name: str, kind_input: bool = False, **kwargs):
        super().__init__(name=name, **kwargs)
        self._pin = int(pin)
        self._input = kind_input
        self._node = get_bridge_node()

    def get(self):
        if self._input:
            val = self._node.get_digital_in(self._pin)
        else:
            val = self._node.get_digital_out(self._pin)
        return -1 if val is None else int(val)

    def put(self, value, **kwargs):
        if self._input:
            raise RuntimeError(f"{self.name} is a digital *input* — not settable")
        self.set(value).wait()

    def set(self, value, **kwargs) -> Status:
        if self._input:
            st = Status(obj=self)
            st.set_exception(RuntimeError(f"{self.name} is read-only (input)"))
            return st
        future = self._node.set_io(FUN_SET_DIGITAL_OUT, self._pin, float(bool(value)))
        return ros_future_status(future, timeout=5.0, on_result=_set_io_ok)

    def describe(self):
        return {
            self.name: {
                "source": f"ros:ur_io:digital_{'in' if self._input else 'out'}:{self._pin}",
                "dtype": "integer",
                "shape": [],
            }
        }


class URAnalogIO(Signal):
    """A single analog output pin (settable) / input pin (read-only)."""

    def __init__(self, pin: int, *, name: str, kind_input: bool = False, **kwargs):
        super().__init__(name=name, **kwargs)
        self._pin = int(pin)
        self._input = kind_input
        self._node = get_bridge_node()

    def get(self):
        if self._input:
            val = self._node.get_analog_in(self._pin)
        else:
            val = self._node.get_analog_out(self._pin)
        return float("nan") if val is None else float(val)

    def put(self, value, **kwargs):
        if self._input:
            raise RuntimeError(f"{self.name} is an analog *input* — not settable")
        self.set(value).wait()

    def set(self, value, **kwargs) -> Status:
        if self._input:
            st = Status(obj=self)
            st.set_exception(RuntimeError(f"{self.name} is read-only (input)"))
            return st
        future = self._node.set_io(FUN_SET_ANALOG_OUT, self._pin, float(value))
        return ros_future_status(future, timeout=5.0, on_result=_set_io_ok)

    def describe(self):
        return {
            self.name: {
                "source": f"ros:ur_io:analog_{'in' if self._input else 'out'}:{self._pin}",
                "dtype": "number",
                "shape": [],
            }
        }


class URIOBank:
    """Groups a configurable set of digital/analog IO signals.

    By default exposes digital outputs ``do0..do7``, digital inputs ``di0..di7``,
    and analog in/out ``ai0..ai1`` / ``ao0..ao1`` — matching a typical UR
    controller. Pass explicit pin lists to trim/extend.
    """

    def __init__(
        self,
        *,
        name: str,
        parent=None,
        digital_out: Iterable[int] = range(8),
        digital_in: Iterable[int] = range(8),
        analog_out: Iterable[int] = range(2),
        analog_in: Iterable[int] = range(2),
    ) -> None:
        self.name = name
        self.parent = parent
        self._signals = {}

        for p in digital_out:
            self._add(f"do{p}", URDigitalIO(p, name=f"{name}_do{p}", parent=self))
        for p in digital_in:
            self._add(
                f"di{p}",
                URDigitalIO(p, name=f"{name}_di{p}", kind_input=True, parent=self),
            )
        for p in analog_out:
            self._add(f"ao{p}", URAnalogIO(p, name=f"{name}_ao{p}", parent=self))
        for p in analog_in:
            self._add(
                f"ai{p}",
                URAnalogIO(p, name=f"{name}_ai{p}", kind_input=True, parent=self),
            )

    def _add(self, attr: str, sig):
        self._signals[attr] = sig
        setattr(self, attr, sig)

    @property
    def root(self):
        return self.parent.root if self.parent is not None else self

    def read(self):
        out = {}
        for sig in self._signals.values():
            out[sig.name] = {"value": sig.get(), "timestamp": 0.0}
        return out

    def describe(self):
        out = {}
        for sig in self._signals.values():
            out.update(sig.describe())
        return out

    def read_configuration(self):
        return {}

    def describe_configuration(self):
        return {}

    def trigger(self):
        st = Status(obj=self)
        st.set_finished()
        return st
