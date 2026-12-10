# SPDX-License-Identifier: Apache-2.0
# pylint: disable=invalid-name  # OmniGraph names a node's module after its .ogn file.
"""The Read IO node: reads one IO of a robot's simulated control box.

The node reads the IO as the bridge's ``RobotIOService`` holds it, each time Exec In
executes, and outputs its value on the output of the IO's value type.
"""

import omni.graph.core as og

from ... import extension

# Generated from OgnReadIO.ogn by OmniGraph when the extension loads.
from ..OgnReadIODatabase import OgnReadIODatabase  # pylint: disable=import-error


class OgnReadIO:  # pylint: disable=too-few-public-methods  # OmniGraph needs only compute.
    """Reads the current value of the selected IO of a robot's control box."""

    @staticmethod
    def compute(db: OgnReadIODatabase) -> bool:
        """Output the IO's current value and execute Exec Out.

        A Robot or IO that is not set, a robot that is not registered, or an IO it does
        not have logs a warning and leaves Exec Out unexecuted.
        """
        if len(db.inputs.robot) == 0 or not db.inputs.io:
            db.log_warning("Set Robot and IO to read an IO")
            return True

        try:
            robot_io = extension.get_bridge_server().robot_io_service.find_robot_io(
                db.inputs.robot[0].pathString
            )
            value = robot_io.read(db.inputs.io)
        except (LookupError, RuntimeError) as error:
            # KeyError, a LookupError, quotes its message; args[0] is the message itself.
            db.log_warning(str(error.args[0]))
            return True

        # bool before int: a bool is also an int.
        if isinstance(value, bool):
            db.outputs.value_bool = value
        elif isinstance(value, int):
            db.outputs.value_int = value
        else:
            db.outputs.value_float = value
        db.outputs.exec_out = og.ExecutionAttributeState.ENABLED
        return True
