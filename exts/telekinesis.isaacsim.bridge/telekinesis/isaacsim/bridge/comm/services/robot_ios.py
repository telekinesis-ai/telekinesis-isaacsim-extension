# SPDX-License-Identifier: Apache-2.0
"""The robots' IOs: the orchestration layer behind the ``/articulations/{id}/ios`` routes.

``RobotIOService`` gives every registered articulation its own
:class:`..core.robot_io.RobotIO`, the IOs of its simulated control box, made the
first time it is asked for. The routes reach a robot's IOs by articulation id; the
On IO Change Action Graph node reaches them by the robot's prim, the prim the
articulation was registered for.

It owns mutable state, so exactly one instance is shared by the routes and the
nodes: :class:`BridgeServer` builds it and clears it whenever it clears the device
registries, since a robot's IOs belong to its registration.
"""

from fastapi import HTTPException

from ...core.robot_io import IOValue, RobotIO
from .articulations import ArticulationService


class RobotIOService:
    """The IOs of every registered articulation, keyed by articulation id."""

    def __init__(self, articulation_service: ArticulationService):
        self._articulation_service = articulation_service
        self._robot_ios: dict[str, RobotIO] = {}

    def clear(self) -> None:
        """Forget every robot's IOs; each starts again from its defaults."""
        self._robot_ios = {}

    def get_robot_io(self, articulation_id: str) -> RobotIO:
        """Return the IOs of the articulation registered as ``articulation_id``.

        Raises:
            HTTPException: 404 if no articulation has that id.
        """
        self._articulation_service.get_device(articulation_id)
        return self._robot_ios.setdefault(articulation_id, RobotIO())

    def find_robot_io(self, prim_path: str) -> RobotIO:
        """Return the IOs of the articulation registered for ``prim_path``.

        Raises:
            LookupError: If no articulation is registered for that prim.
        """
        articulation_id = self._articulation_service.find_device_id(prim_path.rstrip("/") or "/")
        if articulation_id is None:
            raise LookupError(
                f"{prim_path} is not a registered robot; "
                "add it with Add Robot or PUT /articulations"
            )
        return self.get_robot_io(articulation_id)

    def describe_ios(self, articulation_id: str) -> list[dict]:
        """Every IO of the articulation, as ``RobotIO.description`` lists it."""
        return self.get_robot_io(articulation_id).description()

    def read_ios(self, articulation_id: str, ios: list[str] | None) -> list[dict]:
        """The current values of ``ios``, or of every IO when ``ios`` is ``None``,
        as ``{"io", "value"}``.

        Raises:
            HTTPException: 404 for an unknown articulation or IO.
        """
        robot_io = self.get_robot_io(articulation_id)
        if ios is None:
            ios = [entry["io"] for entry in robot_io.description()]
        try:
            return [{"io": io, "value": robot_io.read(io)} for io in ios]
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=exc.args[0]) from exc

    def write_ios(self, articulation_id: str, values: list[tuple[str, IOValue]]) -> list[dict]:
        """Set each ``(io, value)`` in order and return the written IOs' values.

        Every IO and value is checked before any is written, so a rejected request
        changes nothing.

        Raises:
            HTTPException: 404 for an unknown articulation or IO, 422 for a value of
                the wrong type.
        """
        robot_io = self.get_robot_io(articulation_id)
        try:
            for io, value in values:
                robot_io.check_value(io, value)
        except KeyError as exc:
            raise HTTPException(status_code=404, detail=exc.args[0]) from exc
        except TypeError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        for io, value in values:
            robot_io.write(io, value)
        return [{"io": io, "value": robot_io.read(io)} for io, _ in values]
