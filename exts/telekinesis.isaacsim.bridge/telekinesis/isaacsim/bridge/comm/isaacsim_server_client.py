# SPDX-License-Identifier: Apache-2.0
"""Client of the Telekinesis Isaac Sim Server, which loads robots for kinematics."""

import asyncio
import json
import urllib.error
import urllib.request
from collections.abc import Callable

from ..global_variables import ISAACSIM_SERVER_URL

# Seconds to wait for an answer. Generous because the first robot of a class makes the server
# download that class's URDF before it answers.
REQUEST_TIMEOUT_SECONDS = 60


class IsaacSimServerError(Exception):
    """Raised when the Telekinesis Isaac Sim Server cannot be reached or answers with an error.

    The message is meant for the user. ``status_code`` is the server's HTTP status, or ``None``
    when the server was not reached.
    """

    def __init__(self, message: str, status_code: int | None = None) -> None:
        self.status_code = status_code
        super().__init__(message)


class IsaacSimServerClient:
    """Client of the Telekinesis Isaac Sim Server's HTTP API.

    Every method sends one request and returns the server's answer; nothing runs in the
    background. Requests are sent with the standard library on a worker thread, so they never
    block Isaac Sim's event loop.

    The client is :attr:`connected` while the server answered its latest request and the user
    has not disconnected; an error answer counts as connected, only a server that cannot be
    reached does not. Every callable in :attr:`connection_listeners` is called whenever
    :attr:`connected` changes. After :meth:`disconnect`, every request fails without reaching
    the server until :meth:`connect`.

    Example:
        client = IsaacSimServerClient()
        await client.connect()
        robot = await client.create_robot("UniversalRobotsUR10E")
        robot["id"]  # "6f1c2b0e-8d3a-4c5e-9f7b-2a1d0c9e8b7a"
    """

    def __init__(self, base_url: str = ISAACSIM_SERVER_URL):
        self._base_url = base_url
        # Whether the server answered the latest request and the user has not disconnected.
        self.connected = False
        # Whether the user disconnected with disconnect() and has not connected again since.
        self.disconnected_by_user = False
        # Called on Isaac Sim's loop with the new value of connected whenever it changes, so a
        # window can show the connection or lock the controls that need the server.
        self.connection_listeners: list[Callable[[bool], None]] = []

    async def connect(self):
        """Let requests reach the server again after :meth:`disconnect`, and ask the server for
        its robots, which makes the client :attr:`connected` when it answers.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error.
        """
        self.disconnected_by_user = False
        await self.list_robots()

    def disconnect(self):
        """Stop sending requests to the server until :meth:`connect`; every request fails
        meanwhile. The server's robots are left loaded."""
        self.disconnected_by_user = True
        self._record_connected(False)

    async def list_robots(self) -> list[dict]:
        """Return the description of every robot loaded on the server.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error.
        """
        return await self._request("GET", "/robots")

    async def create_robot(self, class_name: str) -> dict:
        """Load a new robot of ``class_name`` on the server and return its description.

        ``class_name`` is a Synapse robot class in any case, such as ``universalrobotsur10e``.
        The description holds the ``id`` the server assigned and the exactly cased
        ``class_name``, as in the server's ``POST /robots`` answer.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                422 for an unknown class name.
        """
        return await self._request("POST", "/robots", {"class_name": class_name})

    async def describe_robot(self, robot_id: str) -> dict:
        """Return the description of the server's robot ``robot_id``: its ``base_frame``,
        ``default_tcp`` and the other fields of the server's ``GET /robots/{robot_id}`` answer.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                404 when it has no robot of that id.
        """
        return await self._request("GET", f"/robots/{robot_id}")

    async def inverse_kinematics(
        self,
        robot_id: str,
        poses: list[list[float]],
        seed: dict | None = None,
        tcp: str | None = None,
    ) -> dict:
        """Solve the joint positions that bring the robot's TCP ``tcp`` to each pose.

        Args:
            robot_id: Id of the server's robot.
            poses: Poses ``[x, y, z, rx, ry, rz]`` of the TCP in the robot's base frame:
                metres, then extrinsic XYZ Euler angles in degrees.
            seed: ``{"joint_names": [...], "joint_positions": [...]}`` in radians to start the
                search from, or ``None``.
            tcp: Name of a TCP set with :meth:`set_tcps`, or ``None`` for the default TCP.

        Returns:
            ``{"joint_names": [...], "joint_positions": [...]}`` with one solution in radians
            per pose, ``None`` for a pose that has no solution.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                404 when it has no robot of that id, 422 when it has no TCP ``tcp``.
        """
        body = {"poses": poses, "seed": seed, "tcp": tcp}
        return await self._request("POST", f"/robots/{robot_id}/inverse_kinematics", body)

    async def plan_joint_trajectory(
        self, robot_id: str, start: dict, target: dict, speed: float | None = None
    ) -> dict:
        """Plan the joint-space motion of the server's robot from ``start`` to ``target``,
        without moving any robot.

        Args:
            robot_id: Id of the server's robot.
            start: ``{"joint_names": [...], "joint_positions": [...]}`` in radians the motion
                starts from, usually the robot's current joints.
            target: Joint positions in radians the motion ends at, the same way.
            speed: Speed in rad/s of the joint that moves furthest, or ``None`` for the server
                robot's default.

        Returns:
            ``{"joint_names": [...], "times": [...], "joint_positions": [[...], ...]}``: the
            sample times in seconds from the start of the motion, and the joint positions in
            radians at each time.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                404 when it has no robot of that id, 422 when ``target`` is outside the joint
                limits.
        """
        body = {"start": start, "target": target, "speed": speed}
        return await self._request("POST", f"/robots/{robot_id}/plan_joint_trajectory", body)

    async def plan_cartesian_trajectory_in_joint_space(
        self,
        robot_id: str,
        start: dict,
        pose: list[float],
        tcp: str | None = None,
        speed: float | None = None,
    ) -> dict:
        """Solve the joints that bring the server robot's TCP ``tcp`` to ``pose``, searching from
        ``start``, and plan the joint-space motion there from ``start``, without moving any
        robot.

        Args:
            robot_id: Id of the server's robot.
            start: ``{"joint_names": [...], "joint_positions": [...]}`` in radians the motion
                and the search start from, usually the robot's current joints.
            pose: Pose ``[x, y, z, rx, ry, rz]`` of the TCP in the robot's base frame: metres,
                then extrinsic XYZ Euler angles in degrees.
            tcp: Name of the default TCP or a TCP set with :meth:`set_tcps`, or ``None`` for the
                default TCP.
            speed: Speed in rad/s of the joint that moves furthest, or ``None`` for the server
                robot's default.

        Returns:
            ``{"joint_names": [...], "times": [...], "joint_positions": [[...], ...]}``: the
            sample times in seconds from the start of the motion, and the joint positions in
            radians at each time.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                404 when it has no robot of that id, 422 when it has no TCP ``tcp`` or no joint
                configuration reaches ``pose``.
        """
        body = {"start": start, "pose": pose, "tcp": tcp, "speed": speed}
        return await self._request(
            "POST", f"/robots/{robot_id}/plan_cartesian_trajectory_in_joint_space", body
        )

    async def plan_cartesian_trajectory(
        self,
        robot_id: str,
        start: dict,
        pose: list[float],
        tcp: str | None = None,
        speed: float | None = None,
    ) -> dict:
        """Plan the motion of the server robot from ``start`` that moves its TCP ``tcp`` along a
        straight line to ``pose``, without moving any robot.

        Args:
            robot_id: Id of the server's robot.
            start: ``{"joint_names": [...], "joint_positions": [...]}`` in radians the motion
                starts from, usually the robot's current joints.
            pose: Pose ``[x, y, z, rx, ry, rz]`` of the TCP in the robot's base frame at the end
                of the line: metres, then extrinsic XYZ Euler angles in degrees.
            tcp: Name of the default TCP or a TCP set with :meth:`set_tcps`, or ``None`` for the
                default TCP.
            speed: Speed of the TCP along the line in m/s, or ``None`` for the server robot's
                default.

        Returns:
            ``{"joint_names": [...], "times": [...], "joint_positions": [[...], ...]}``: the
            sample times in seconds from the start of the motion, and the joint positions in
            radians at each time.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                404 when it has no robot of that id, 422 when it has no TCP ``tcp``, ``start`` is
                past a joint limit, or the line has no continuous joint solution.
        """
        body = {"start": start, "pose": pose, "tcp": tcp, "speed": speed}
        return await self._request("POST", f"/robots/{robot_id}/plan_cartesian_trajectory", body)

    async def set_tcps(self, robot_id: str, tcps: dict[str, list[float]]) -> dict:
        """Make ``tcps`` the server robot's TCPs besides its default TCP, deleting those set
        before that ``tcps`` leaves out, and return the robot's description.

        Args:
            robot_id: Id of the server's robot.
            tcps: Each TCP's pose ``[x, y, z, rx, ry, rz]`` in the default TCP's frame, by name:
                metres, then extrinsic XYZ Euler angles in degrees.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                404 when it has no robot of that id, 422 when a name is a frame of the robot.
        """
        return await self._request("PUT", f"/robots/{robot_id}/tcps", {"tcps": tcps})

    async def link_poses(self, robot_id: str, joints: dict) -> dict:
        """Return the pose of every link of the robot's URDF for the given joints.

        Args:
            robot_id: Id of the server's robot.
            joints: ``{"joint_names": [...], "joint_positions": [...]}`` in radians.

        Returns:
            ``{"link_poses": {link_name: [x, y, z, rx, ry, rz]}}``, each pose in the robot's base
            frame, metres and extrinsic XYZ Euler degrees.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                404 when it has no robot of that id.
        """
        return await self._request("POST", f"/robots/{robot_id}/link_poses", joints)

    async def delete_robot(self, robot_id: str) -> None:
        """Shut the server's robot ``robot_id`` down and forget it.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error, e.g.
                404 when it has no robot of that id.
        """
        await self._request("DELETE", f"/robots/{robot_id}")

    async def _request(self, method: str, path: str, body: dict | None = None):
        """Send one request on a worker thread and return the decoded JSON answer, or ``None``
        for an empty one. Records whether the server answered in :attr:`connected`.

        Raises:
            IsaacSimServerError: If the user disconnected, or the server is not reachable or
                answers with an error.
        """
        if self.disconnected_by_user:
            raise IsaacSimServerError(
                "Disconnected from the Telekinesis Isaac Sim Server. Press Connect in "
                "Telekinesis Isaac Sim Bridge ▸ Telekinesis Isaac Sim Server."
            )
        try:
            answer = await asyncio.get_running_loop().run_in_executor(
                None, self._send_request, method, path, body
            )
        except IsaacSimServerError as error:
            self._record_connected(error.status_code is not None)
            raise
        self._record_connected(True)
        return answer

    def _record_connected(self, connected: bool):
        """Store whether the client is connected, and call every listener in
        :attr:`connection_listeners` when that differs from before. Runs on Isaac Sim's loop."""
        # A request sent before disconnect() may answer after it.
        connected = connected and not self.disconnected_by_user
        if connected == self.connected:
            return
        self.connected = connected
        for listener in list(self.connection_listeners):
            listener(connected)

    def _send_request(self, method: str, path: str, body: dict | None):
        """Send one request and wait for the answer. Runs on a worker thread.

        Raises:
            IsaacSimServerError: If the server is not reachable or answers with an error.
        """
        request = urllib.request.Request(
            self._base_url + path,
            data=None if body is None else json.dumps(body).encode(),
            method=method,
            headers={"Content-Type": "application/json"},
        )
        try:
            with urllib.request.urlopen(request, timeout=REQUEST_TIMEOUT_SECONDS) as response:
                content = response.read()
        except urllib.error.HTTPError as error:
            raise IsaacSimServerError(
                f"Telekinesis Isaac Sim Server: {_error_detail(error)}", status_code=error.code
            ) from error
        except (urllib.error.URLError, TimeoutError) as error:
            raise IsaacSimServerError(
                f"Telekinesis Isaac Sim Server is not reachable at {self._base_url}. Start it "
                "with the command telekinesis-isaacsim-server."
            ) from error
        return json.loads(content) if content else None


def _error_detail(error: urllib.error.HTTPError) -> str:
    """Return the ``detail`` of a FastAPI error answer, or the HTTP reason if it has none."""
    try:
        return str(json.loads(error.read())["detail"])
    except (ValueError, KeyError, TypeError):
        return f"{error.code} {error.reason}"
