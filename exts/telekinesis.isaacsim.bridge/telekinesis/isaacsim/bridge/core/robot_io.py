# SPDX-License-Identifier: Apache-2.0
"""The IOs of a robot's simulated control box.

A real robot's digital outputs are terminals on its control box: the robot program
switches them, and whatever is wired to them (a CNC's PLC, a valve, a lamp) reacts.
:class:`RobotIO` is that terminal strip for a robot in simulation. It holds the
current value of each IO and tells subscribers when one changes, which is how the
On IO Change Action Graph node learns of a change.

The values live in memory only, as a control box's state does: they are not
written to USD, and a stage that is saved and reopened starts from the defaults.
"""

from collections.abc import Callable

# Every robot's control box has these IOs: name -> (direction, value type, default).
# The direction is seen from the robot program: it writes its outputs. The names are
# the ones Synapse's robot.io uses on every robot brand and on hardware. The set is generic,
# not a model of any controller: it is large enough to hold any supported controller's IOs,
# so it accepts IOs a given real controller does not have.
ROBOT_IOS = {
    **{f"DI{index}": ("input", bool, False) for index in range(24)},
    **{f"DO{index}": ("output", bool, False) for index in range(24)},
}

IOValue = bool | int | float


class RobotIO:
    """The IOs of one robot's simulated control box, with change notification.

    Each IO starts at its default value. Writing a value that differs from the
    current one calls every subscriber of that IO; writing the same value again
    calls none.

    Example:
        robot_io = RobotIO()
        unsubscribe = robot_io.subscribe("DO0", lambda io, value: print(io, value))
        robot_io.write("DO0", True)  # prints "DO0 True"
        unsubscribe()
    """

    def __init__(self):
        self._values: dict[str, IOValue] = {
            io: default for io, (_, _, default) in ROBOT_IOS.items()
        }
        self._subscribers: dict[str, list[Callable[[str, IOValue], None]]] = {
            io: [] for io in ROBOT_IOS
        }

    def description(self) -> list[dict]:
        """Every IO as ``{"io", "direction", "value_type"}``, with ``value_type``
        one of ``"bool"``, ``"int"`` or ``"float"``."""
        return [
            {"io": io, "direction": direction, "value_type": value_type.__name__}
            for io, (direction, value_type, _) in ROBOT_IOS.items()
        ]

    def read(self, io: str) -> IOValue:
        """Return the current value of ``io``.

        Raises:
            KeyError: If the control box has no IO named ``io``.
        """
        self._require_io(io)
        return self._values[io]

    def check_value(self, io: str, value: IOValue) -> IOValue:
        """Return ``value`` as ``io``'s value type, without writing it.

        Raises:
            KeyError: If the control box has no IO named ``io``.
            TypeError: If ``value`` does not have the IO's value type. An int is
                accepted for a float IO; a bool is accepted only for a bool IO.
        """
        self._require_io(io)
        value_type = ROBOT_IOS[io][1]
        # bool is a subclass of int, so it is checked by exact type.
        accepted = (int, float) if value_type is float else (value_type,)
        if type(value) not in accepted:
            raise TypeError(
                f"IO '{io}' takes a {value_type.__name__}, got {type(value).__name__} {value!r}"
            )
        return value_type(value)

    def write(self, io: str, value: IOValue) -> None:
        """Set ``io`` to ``value`` and, if that changes it, call its subscribers.

        Raises:
            KeyError: If the control box has no IO named ``io``.
            TypeError: If ``value`` does not have the IO's value type (see
                :meth:`check_value`).
        """
        value = self.check_value(io, value)
        if value == self._values[io]:
            return
        self._values[io] = value
        # A copy, so a subscriber may unsubscribe while being called.
        for on_change in list(self._subscribers[io]):
            on_change(io, value)

    def subscribe(self, io: str, on_change: Callable[[str, IOValue], None]) -> Callable[[], None]:
        """Call ``on_change(io, value)`` each time ``io`` changes, until unsubscribed.

        Returns:
            A function that ends the subscription. Calling it again does nothing.

        Raises:
            KeyError: If the control box has no IO named ``io``.
        """
        self._require_io(io)
        self._subscribers[io].append(on_change)

        def unsubscribe():
            if on_change in self._subscribers[io]:
                self._subscribers[io].remove(on_change)

        return unsubscribe

    def _require_io(self, io: str) -> None:
        """Raise ``KeyError`` naming the available IOs if ``io`` is not one of them."""
        if io not in ROBOT_IOS:
            raise KeyError(f"no IO named '{io}'; the robot has {', '.join(ROBOT_IOS)}")
