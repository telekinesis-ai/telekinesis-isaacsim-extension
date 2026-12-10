# SPDX-License-Identifier: Apache-2.0
# pylint: disable=invalid-name  # OmniGraph names a node's module after its .ogn file.
"""The Write IO node: writes one IO of a robot's simulated control box.

The node writes the IO as the bridge's ``RobotIOService`` holds it, each time Exec In
executes, taking the value from the input of the IO's value type. The write is the one
``PUT /articulations/{id}/ios/values`` makes, so On IO Change nodes watching the IO fire
and every client reading it sees the new value.
"""

import omni.graph.core as og

from ... import extension
from ...core.robot_io import ROBOT_IOS

# Generated from OgnWriteIO.ogn by OmniGraph when the extension loads.
from ..OgnWriteIODatabase import OgnWriteIODatabase  # pylint: disable=import-error


class OgnWriteIO:  # pylint: disable=too-few-public-methods  # OmniGraph needs only compute.
    """Writes a value to the selected IO of a robot's control box."""

    @staticmethod
    def compute(db: OgnWriteIODatabase) -> bool:
        """Write the input of the IO's value type to the IO, output its value and execute Exec Out.

        A Robot or IO that is not set, a robot that is not registered, or an IO it does
        not have logs a warning, writes nothing and leaves Exec Out unexecuted.
        """
        if len(db.inputs.robot) == 0 or not db.inputs.io:
            db.log_warning("Set Robot and IO to write an IO")
            return True

        io = db.inputs.io
        try:
            robot_io = extension.get_bridge_server().robot_io_service.find_robot_io(
                db.inputs.robot[0].pathString
            )
            # Raises KeyError for an IO the robot does not have, before the value type is looked up.
            robot_io.read(io)
            value_type = ROBOT_IOS[io][1]
            value = {
                bool: db.inputs.value_bool,
                int: db.inputs.value_int,
                float: db.inputs.value_float,
            }[value_type]
            robot_io.write(io, value)
        except (LookupError, RuntimeError) as error:
            # KeyError, a LookupError, quotes its message; args[0] is the message itself.
            db.log_warning(str(error.args[0]))
            return True

        value = robot_io.read(io)
        # bool before int: a bool is also an int.
        if isinstance(value, bool):
            db.outputs.value_bool = value
        elif isinstance(value, int):
            db.outputs.value_int = value
        else:
            db.outputs.value_float = value
        db.outputs.exec_out = og.ExecutionAttributeState.ENABLED
        return True
