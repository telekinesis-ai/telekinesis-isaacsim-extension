# SPDX-License-Identifier: Apache-2.0
"""The Telekinesis Isaac Sim Server window, which connects the bridge to the server."""

import asyncio
import contextlib

from fastapi import HTTPException
from omni import ui
from omni.kit import notification_manager
from omni.kit.window.property import templates

from ..comm.isaacsim_server_client import IsaacSimServerClient, IsaacSimServerError
from ..comm.services.poses import PoseService
from ..global_variables import ISAACSIM_SERVER_URL
from .add_asset_window import BUTTON_ROW_GAP, BUTTON_WIDTH, WINDOW_WIDTH

# Height, in pixels, the window opens at: it has fewer rows than the Add windows.
WINDOW_HEIGHT = 130
# Diameter, in pixels, of the status light.
STATUS_LIGHT_SIZE = 12
# Status light colours, as omni.ui's 0xAABBGGRR: green while connected, red otherwise.
CONNECTED_COLOR = 0xFF50AF4C
NOT_CONNECTED_COLOR = 0xFF3643F4


class IsaacSimServerWindow:
    """A window that connects the bridge to the Telekinesis Isaac Sim Server and shows whether it
    is connected.

    Opening the window connects, unless the user disconnected with its button before; when
    connected already, it only checks that the server still answers. The status
    is a green Connected while the server answers and a red Disconnected when it cannot be
    reached or the user disconnected; it follows every request the bridge sends to the server.
    The button reads Disconnect while connected and Connect otherwise.

    Connecting also loads every robot of the stage on the server under a new id, from the
    Synapse class name the robot stores, which repairs the robots of a restarted server; a robot
    that fails to load is notified as a warning. Disconnecting stops the bridge from sending
    requests to the server until Connect, so poses are not solved meanwhile.

    Example:
        window = IsaacSimServerWindow(bridge_server.pose_service, IsaacSimServerClient())
        window.show()
    """

    def __init__(self, pose_service: PoseService, server_client: IsaacSimServerClient):
        self._pose_service = pose_service
        self._server_client = server_client

        self._window = ui.Window(
            "Telekinesis Isaac Sim Server", width=WINDOW_WIDTH, height=WINDOW_HEIGHT, visible=False
        )
        with self._window.frame, ui.VStack(spacing=5, height=0):
            with ui.HStack(height=0):
                ui.Label(
                    "Server",
                    width=templates.LABEL_WIDTH,
                    alignment=ui.Alignment.LEFT_CENTER,
                    tooltip="URL of the Telekinesis Isaac Sim Server's API",
                )
                ui.StringField(read_only=True).model.set_value(ISAACSIM_SERVER_URL)
            with ui.HStack(height=0):
                ui.Label(
                    "Status",
                    width=templates.LABEL_WIDTH,
                    alignment=ui.Alignment.LEFT_CENTER,
                    tooltip="Whether the bridge is connected to the server",
                )
                with ui.VStack(width=STATUS_LIGHT_SIZE):
                    ui.Spacer()
                    self._status_light = ui.Circle(
                        width=STATUS_LIGHT_SIZE, height=STATUS_LIGHT_SIZE
                    )
                    ui.Spacer()
                ui.Spacer(width=8)
                self._status_label = ui.Label("", word_wrap=True)
            ui.Spacer(height=BUTTON_ROW_GAP)
            with ui.HStack(spacing=5, height=0):
                ui.Spacer()
                self._connection_button = ui.Button(
                    "Connect", width=BUTTON_WIDTH, clicked_fn=self._on_connection_button_clicked
                )
                ui.Spacer()
        self._show_connection(server_client.connected)
        server_client.connection_listeners.append(self._show_connection)

    def show(self):
        """Open the window and, unless the user disconnected, connect in the background; when
        connected already, only check that the server still answers."""
        self._window.visible = True
        if self._server_client.disconnected_by_user:
            return
        if self._server_client.connected:
            asyncio.ensure_future(self._check_server())
        else:
            asyncio.ensure_future(self._connect())

    async def _check_server(self):
        """Ask the server for its robots, so a server stopped since the last request shows as
        Disconnected; the client records the outcome."""
        with contextlib.suppress(IsaacSimServerError):
            await self._server_client.list_robots()

    def destroy(self):
        """Stop following the server connection and release the window's widgets."""
        self._server_client.connection_listeners.remove(self._show_connection)
        self._window.destroy()

    def _on_connection_button_clicked(self):
        """Disconnect while connected; otherwise connect in the background."""
        if self._server_client.connected:
            self._server_client.disconnect()
        else:
            asyncio.ensure_future(self._connect())

    async def _connect(self):
        """Connect to the server, then load the stage's robots on it.

        The button is disabled while this runs. A server that cannot be reached leaves the
        status Disconnected; a robot that fails to load leaves it Connected, since the server
        answered, and is notified as a warning.
        """
        self._connection_button.enabled = False
        try:
            try:
                await self._server_client.connect()
            except IsaacSimServerError:
                return
            try:
                await self._pose_service.connect_stage_robots()
            except HTTPException as error:
                notification_manager.post_notification(
                    f"Loading a robot on the Telekinesis Isaac Sim Server failed: {error.detail}",
                    hide_after_timeout=False,
                    status=notification_manager.NotificationStatus.WARNING,
                    button_infos=[
                        notification_manager.NotificationButtonInfo("OK", on_complete=None)
                    ],
                )
        finally:
            self._connection_button.enabled = True

    def _show_connection(self, connected: bool):
        """Show the status light, the status text and the button for ``connected``.

        Also called by the server client whenever its connection changes.
        """
        self._status_light.set_style(
            {"background_color": CONNECTED_COLOR if connected else NOT_CONNECTED_COLOR}
        )
        self._status_label.text = "Connected" if connected else "Disconnected"
        self._connection_button.text = "Disconnect" if connected else "Connect"
