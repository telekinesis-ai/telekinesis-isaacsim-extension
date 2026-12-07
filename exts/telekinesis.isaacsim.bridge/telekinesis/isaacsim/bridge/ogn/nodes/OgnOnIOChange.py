# SPDX-License-Identifier: Apache-2.0
# pylint: disable=invalid-name  # OmniGraph names a node's module after its .ogn file.
"""The On IO Change node: fires when an IO of a robot's simulated control box changes.

The node watches one IO of one robot, as the bridge's ``RobotIOService`` holds it. Each
change the IO goes through is output once, on its own evaluation: the new value on the
output of the IO's value type, and an execution pulse on Change.
"""

from collections import deque
from collections.abc import Callable

import omni.graph.core as og

from ... import extension
from ...core.robot_io import IOValue, RobotIO

# Generated from OgnOnIOChange.ogn by OmniGraph when the extension loads.
from ..OgnOnIOChangeDatabase import OgnOnIOChangeDatabase  # pylint: disable=import-error


class OnIOChangeState:
    """One node's subscription to the IO it watches, and the changes not yet output."""

    def __init__(self):
        self.robot_path: str | None = None
        self.io: str | None = None
        self.robot_io: RobotIO | None = None
        self.unsubscribe: Callable[[], None] | None = None
        self.changes: deque[IOValue] = deque()
        self.reported_problem: str | None = None

    def watch(self, robot_path: str, io: str) -> None:
        """Subscribe to ``io`` of the robot registered for ``robot_path``.

        The previous subscription ends first. The robot and IO are remembered even if
        subscribing fails, so a failure is not retried until they change or the robot
        is registered again.

        Raises:
            LookupError: If no robot is registered for ``robot_path``, or it has no
                IO named ``io``.
            RuntimeError: If the bridge extension is not loaded.
        """
        self.stop_watching()
        self.robot_path = robot_path
        self.io = io
        self.robot_io = extension.get_bridge_server().robot_io_service.find_robot_io(robot_path)
        self.unsubscribe = self.robot_io.subscribe(io, lambda _, value: self.changes.append(value))

    def stop_watching(self) -> None:
        """End the subscription and drop the changes not yet output."""
        if self.unsubscribe is not None:
            self.unsubscribe()
        self.robot_path = None
        self.io = None
        self.robot_io = None
        self.unsubscribe = None
        self.changes.clear()

    def is_watching(self, robot_path: str, io: str) -> bool:
        """Whether the subscription is to ``io`` of the robot now registered for ``robot_path``.

        A robot registered again since subscribing, for example after its stage was
        reopened, has new IOs, so the old subscription no longer counts.
        """
        if (self.robot_path, self.io) != (robot_path, io):
            return False
        try:
            current = extension.get_bridge_server().robot_io_service.find_robot_io(robot_path)
        except (LookupError, RuntimeError):
            # Still unregistered: a subscription that failed for that reason stands.
            return self.robot_io is None
        return current is self.robot_io


class OgnOnIOChange:
    """Triggers once the selected IO of a robot's control box changes."""

    @staticmethod
    def internal_state():
        """Return the per-node state."""
        return OnIOChangeState()

    @staticmethod
    def release(node):
        """End the node's subscription when the node is removed."""
        OgnOnIOChangeDatabase.per_instance_internal_state(node).stop_watching()

    @staticmethod
    def compute(db: OgnOnIOChangeDatabase) -> bool:
        """Output the oldest change of the watched IO that is not yet output, if any."""
        state: OnIOChangeState = db.per_instance_state
        if len(db.inputs.robot) == 0 or not db.inputs.io:
            state.stop_watching()
            return True

        robot_path = db.inputs.robot[0].pathString
        io = db.inputs.io
        if not state.is_watching(robot_path, io):
            try:
                state.watch(robot_path, io)
                state.reported_problem = None
            except (LookupError, RuntimeError) as error:
                # KeyError, a LookupError, quotes its message; args[0] is the message itself.
                problem = str(error.args[0])
                # Reported once, not on every evaluation.
                if problem != state.reported_problem:
                    db.log_warning(problem)
                    state.reported_problem = problem
                return True

        if not state.changes:
            return True
        value = state.changes.popleft()
        # bool before int: a bool is also an int.
        if isinstance(value, bool):
            db.outputs.value_bool = value
        elif isinstance(value, int):
            db.outputs.value_int = value
        else:
            db.outputs.value_float = value
        db.outputs.change = og.ExecutionAttributeState.ENABLED
        return True
