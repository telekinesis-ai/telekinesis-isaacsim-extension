# SPDX-License-Identifier: Apache-2.0
"""The shared flow of the Add Robot / Add Tool / Add Mesh / Add Camera windows."""

import abc
import asyncio
import contextlib
import string
import time
from pathlib import Path

import carb.input
import omni.kit.app
import omni.usd
from fastapi import HTTPException
from isaacsim.gui.components import element_wrappers
from omni import ui
from omni.kit import notification_manager
from omni.kit.window.property import templates
from pxr import Gf, Tf

from ..comm import models
from ..comm.services.articulations import ArticulationService
from ..comm.services.asset_library import AssetLibraryService
from ..core import asset_loader, robot_assembler
from .asset_ghost import AssetGhost
from .placement_gizmo import PlacementGizmo
from .transformation_fields import TransformationFields

# Shown in the Manufacturer dropdown for asset store entries listed without a manufacturer.
GENERIC_MANUFACTURER_LABEL = "Generic"
# First entry of the group and Model dropdowns; it matches no asset store entry, so
# nothing is loaded while it is selected.
NO_SELECTION_LABEL = "None"
# Entries of the Source dropdown, shown by a window that also loads assets from files.
ASSET_STORE_SOURCE_LABEL = "Asset Store"
FILE_SOURCE_LABEL = "File"
# Key of the entry that stands for an asset loaded from a file; asset store entries lack it.
FILE_PATH_KEY = "file_path"
# Width, in pixels, of the Browse button at the end of the File row.
BROWSE_BUTTON_WIDTH = 80
# Width, in pixels, of every button in the windows' centered button rows.
BUTTON_WIDTH = 180
# Size, in pixels, every Add window opens at, so the Add windows all look alike.
WINDOW_WIDTH = 640
WINDOW_HEIGHT = 360
# Extra gap, in pixels, between the input fields and the button row.
BUTTON_ROW_GAP = 15
# omni.ui colours are 0xAABBGGRR. The accent is the preview's #41d1ff; the hint's
# background is the same colour, mostly transparent.
ACCENT_COLOR = 0xFFFFD141
HINT_BACKGROUND_COLOR = 0x33FFD141
KEY_CAP_TEXT_COLOR = 0xFF1E1E1E
# Seconds within which keys typed on a dropdown add up to one prefix, as in a Windows dropdown.
TYPE_AHEAD_SECONDS = 1.0
# Character of each key that types into a dropdown, by its carb key code.
TYPE_AHEAD_CHARACTERS = {
    int(getattr(carb.input.KeyboardInput, letter)): letter.lower()
    for letter in string.ascii_uppercase
} | {int(getattr(carb.input.KeyboardInput, f"KEY_{digit}")): digit for digit in string.digits}


@contextlib.contextmanager
def hint_callout():
    """Build a hint box in the preview's colour; the widgets built inside the ``with`` block
    form its centered row."""
    with ui.ZStack(height=0):
        ui.Rectangle(
            style={
                "background_color": HINT_BACKGROUND_COLOR,
                "border_color": ACCENT_COLOR,
                "border_width": 1,
                "border_radius": 4,
            }
        )
        with ui.VStack(height=0):
            ui.Spacer(height=6)
            with ui.HStack(height=0, spacing=6):
                ui.Spacer()
                yield
                ui.Spacer()
            ui.Spacer(height=6)


def build_key_cap(key: str):
    """Build a keyboard key labelled ``key``, as the gizmo hint names it."""
    with ui.ZStack(width=22, height=20):
        ui.Rectangle(style={"background_color": ACCENT_COLOR, "border_radius": 3})
        ui.Label(
            key,
            alignment=ui.Alignment.CENTER,
            style={"color": KEY_CAP_TEXT_COLOR, "font_size": 14},
        )


def build_gizmo_hint():
    """Build the hint naming the keys that switch a :class:`PlacementGizmo` between moving
    and rotating."""
    with hint_callout():
        ui.Label("Hover over the viewport and press", width=0)
        build_key_cap("W")
        ui.Label("for the move or", width=0)
        build_key_cap("E")
        ui.Label("for the rotate tool", width=0)


def deselect_all():
    """Clear the stage selection, unless nothing is selected.

    A window with its own gizmo calls this on every selection change, so Kit's gizmo on a
    selected prim never stands beside it; clearing only a non-empty selection ends the loop
    the clearing's own selection change starts.
    """
    selection = omni.usd.get_context().get_selection()
    if selection.get_selected_prim_paths():
        selection.clear_selected_prim_paths()


def enable_type_ahead(drop_down: element_wrappers.DropDown):
    """Make letters and digits typed on ``drop_down``, its list open or closed, select an entry,
    as in a Windows dropdown: the next entry starting with the letter, so repeating a letter
    steps through its entries, e.g. ``u`` selects Universal Robots; keys typed within
    :data:`TYPE_AHEAD_SECONDS` of each other add up to a prefix, e.g. ``ur1``. Case is ignored,
    and a prefix no entry starts with changes nothing. Selecting calls the dropdown's
    selection callback, as a click does, and closes the list, so that it opens next scrolled to
    the selected entry."""
    typed = ""
    typed_at = 0.0

    async def close_list():
        # omni.ui can neither scroll an open list nor close it; a combo box hidden for a frame
        # drops its list, and a list scrolls to the selected entry when it opens.
        drop_down.combobox.visible = False
        await omni.kit.app.get_app().next_update_async()
        drop_down.combobox.visible = True

    def on_key_pressed(key: int, _modifiers: int, pressed: bool):
        nonlocal typed, typed_at
        character = TYPE_AHEAD_CHARACTERS.get(int(key))
        if not pressed or character is None:
            return
        now = time.monotonic()
        typed = typed + character if now - typed_at < TYPE_AHEAD_SECONDS else character
        typed_at = now
        # A repeated letter steps on from the selection; a longer prefix may keep it.
        prefix = character if typed == character * len(typed) else typed
        items = drop_down.get_items()
        start = drop_down.get_selection_index() + (1 if len(prefix) == 1 else 0)
        for offset in range(len(items)):
            index = (start + offset) % len(items)
            if items[index].lower().startswith(prefix):
                drop_down.set_selection_by_index(index)
                asyncio.ensure_future(close_list())
                return

    drop_down.combobox.set_key_pressed_fn(on_key_pressed)


class AddAssetWindow(abc.ABC):
    """A window that adds one asset from the Telekinesis asset library to the stage.

    The user picks a group and a model from the asset store categories the window
    covers. The group dropdown is labelled :attr:`GROUP_LABEL` and lists what
    :meth:`group_of_asset` returns, the manufacturer unless a subclass groups
    otherwise. Both read None whenever the window opens, and picking a group sets
    Model back to None, so no model is loaded until one is picked. Typing on a dropdown
    selects an entry, as :func:`enable_type_ahead` describes. The prim the asset
    is added at, the Attaching Prim, is the right-clicked prim and cannot be edited.
    While the window is open, a see-through ghost of the
    selected model shows where Add will put it and follows every change of the model
    and the window's other fields; the ghost is never saved, cannot be selected and
    takes no part in physics. Position and Rotation place the asset in a frame the
    window names, its transformation frame; while that frame exists, a move/rotate
    gizmo stands on the ghost in the viewport, and dragging it enters where it is
    dragged to in Position and Rotation. The gizmo is drawn in the frame of what it
    places and moves along and turns about that frame's axes; it offers rotation
    while the viewport's Rotate tool (E) is selected and translation otherwise, and
    edits nothing in the stage. Nothing in the stage can be selected
    while the window is open: a selection is cleared as soon as it is made, so Kit's
    own gizmo never shows beside it. A model
    that cannot be previewed leaves the reason in the status line and can still be
    added. The window closes when another stage is opened. Pressing Add checks that a model is
    selected and that the Attaching Prim exists; if not, the window stays open and
    its status line says why. Otherwise the window closes, which removes the ghost,
    and the selected asset store entry is handed to :meth:`add_selected_asset`, which
    loads it through the bridge services by its ``asset_info`` -- the services
    download it into the local cache once -- so the result is the same as an HTTP
    client doing it. Progress and the outcome are shown as notifications, an error as
    a warning that stays until dismissed. Add is disabled while an add runs. Every add
    creates a new prim: a name already taken in the stage gets a numeric suffix.

    A subclass that sets :attr:`FILE_EXTENSIONS` also loads an asset from a file of
    its own. The window then opens with a Source dropdown: Asset Store shows the group
    and Model dropdowns, File shows a File row instead, whose path is typed or chosen
    with Browse, and any rows :meth:`build_extra_file_rows` adds below it. A file with
    one of those extensions that exists stands for an entry of the category
    :meth:`file_category` returns, :attr:`FILE_CATEGORY` by default, named after the
    file, and carries its path
    under :data:`FILE_PATH_KEY`; its ghost and its add follow the same flow as an
    asset store entry's, and :meth:`load_sources` hands it to the services as a
    ``urdf_path`` or ``usd_path`` instead of an ``asset_info``. A file's preview is
    rebuilt every time the window opens, so an edited file shows its latest version.

    A subclass names its categories, may group them differently, may add buttons and
    hints, names its transformation frame, places the ghost where its add puts the
    asset, may stand the gizmo on a part of the asset, and implements the add itself.

    Example:
        window = AddRobotWindow(bridge_server.asset_library_service,
                                bridge_server.articulation_service)
        window.show("/World")
    """

    # Label of the dropdown that lists the groups :meth:`group_of_asset` returns.
    GROUP_LABEL = "Manufacturer"
    # Lower-case extensions of the files the window also loads an asset from, e.g.
    # (".urdf", ".usd"); empty, the default, offers the asset store only.
    FILE_EXTENSIONS: tuple[str, ...] = ()
    # Category an asset loaded from a file is added as, unless file_category says
    # otherwise; set it with FILE_EXTENSIONS.
    FILE_CATEGORY: str | None = None

    def __init__(
        self,
        title: str,
        asset_library_service: AssetLibraryService,
        articulation_service: ArticulationService,
    ):
        self._asset_library_service = asset_library_service
        self._articulation_service = articulation_service
        # Entries of every category this window covers, each tagged with its "category".
        self._assets: list[dict] = []
        # The asset store load running or last run; None until the window is first shown.
        self._asset_store_load: asyncio.Future | None = None
        self._ghost = AssetGhost()
        # Main file of an asset store asset -> the USD its ghost shows, built once per session.
        self._preview_asset_paths: dict[str, Path] = {}
        # The asset store entry the ghost shows, None while no ghost is shown.
        self._ghost_asset: dict | None = None
        # The ghost refresh running or last run, and whether a change arrived since it
        # last read the window.
        self._ghost_refresh: asyncio.Future | None = None
        self._ghost_outdated = False
        self._gizmo = PlacementGizmo(on_dragged_fn=self._on_gizmo_dragged)
        # The world transformation frame the gizmo was last shown in, which turns a
        # dragged pose back into Position and Rotation.
        self._gizmo_frame = Gf.Matrix4d(1.0)
        # The gizmo's pose in the frame of what Position and Rotation place, when it
        # was last shown.
        self._gizmo_in_asset = Gf.Matrix4d(1.0)
        # Clears every selection while the window is open; None while it is closed.
        self._selection_subscription = None
        # Resolved file path -> the entry that stands for it, so the ghost keeps showing
        # the same file while it is selected; emptied whenever the window opens.
        self._file_assets: dict[str, dict] = {}
        # The Browse dialog, created on its first use.
        self._file_picker = None
        self._source_dropdown = None
        self._file_row = None
        self._file_path_model = None
        # The rows build_extra_file_rows adds, shown with the File row.
        self._extra_file_rows = None

        self._window = ui.Window(title, width=WINDOW_WIDTH, height=WINDOW_HEIGHT, visible=False)
        self._window.set_visibility_changed_fn(self._on_visibility_changed)
        with self._window.frame, ui.VStack(spacing=5, height=0):
            if self.FILE_EXTENSIONS:
                self._source_dropdown = element_wrappers.DropDown(
                    "Source",
                    on_selection_fn=self._on_source_selected,
                    add_flourish=False,
                )
                self._source_dropdown.set_items(
                    [ASSET_STORE_SOURCE_LABEL, FILE_SOURCE_LABEL], select_index=0
                )
                enable_type_ahead(self._source_dropdown)
            # Every row is a label of the property panel's label width and a field
            # filling the rest, so the fields line up on both edges.
            self._group_dropdown = element_wrappers.DropDown(
                self.GROUP_LABEL,
                on_selection_fn=self._on_group_selected,
                add_flourish=False,
            )
            self._model_dropdown = element_wrappers.DropDown(
                "Model",
                populate_fn=self._models_of_selected_group,
                on_selection_fn=lambda _: self.update_ghost(),
                add_flourish=False,
            )
            enable_type_ahead(self._group_dropdown)
            enable_type_ahead(self._model_dropdown)
            if self.FILE_EXTENSIONS:
                # Shown instead of the group and Model dropdowns while Source is File.
                self._file_row = ui.HStack(height=0, spacing=5, visible=False)
                with self._file_row:
                    ui.Label(
                        "File",
                        width=templates.LABEL_WIDTH,
                        alignment=ui.Alignment.LEFT_CENTER,
                        tooltip=f"A {self._file_types_text()} file to add",
                    )
                    self._file_path_model = ui.StringField().model
                    self._file_path_model.add_value_changed_fn(lambda _: self.update_ghost())
                    ui.Button(
                        "Browse...",
                        width=BROWSE_BUTTON_WIDTH,
                        clicked_fn=self._on_browse_clicked,
                    )
                self._extra_file_rows = ui.VStack(height=0, spacing=5, visible=False)
                with self._extra_file_rows:
                    self.build_extra_file_rows()
            # Built directly because Isaac's StringField always ends its row with a
            # decoration the other rows do not have.
            with ui.HStack(height=0):
                ui.Label(
                    "Attaching Prim",
                    width=templates.LABEL_WIDTH,
                    alignment=ui.Alignment.LEFT_CENTER,
                    tooltip="Prim the asset is added at",
                )
                # Read-only: the right-clicked prim the window was opened on.
                self._attaching_prim_model = ui.StringField(read_only=True).model
            self._transformation_fields = TransformationFields(on_changed_fn=self.update_ghost)
            # Always shown, so the buttons below it never move.
            build_gizmo_hint()
            self.build_extra_hints()
            ui.Spacer(height=BUTTON_ROW_GAP)
            # The button row is centered by a stretching spacer on either side.
            with ui.HStack(spacing=5, height=0):
                ui.Spacer()
                self.build_extra_buttons()
                self._add_button = ui.Button(
                    "Add", width=BUTTON_WIDTH, clicked_fn=self._on_add_clicked
                )
                ui.Spacer()
            self._status_label = ui.Label("", word_wrap=True)

    @abc.abstractmethod
    def asset_categories(self) -> list[str]:
        """Return the asset store categories this window offers, e.g. ``["robots/manipulators"]``.

        Called when the asset store is first loaded. The entries of all returned
        categories share the group and Model dropdowns.
        """

    def group_of_asset(self, asset: dict) -> str:
        """Return the group dropdown entry ``asset`` is listed under.

        Called whenever the dropdowns are filled or read, with an asset store entry tagged
        with its ``category``. Models of one group must have distinct names.

        Optional; the default is the asset's manufacturer, and
        :data:`GENERIC_MANUFACTURER_LABEL` for an entry listed without one.
        """
        return asset["manufacturer"] or GENERIC_MANUFACTURER_LABEL

    def build_extra_buttons(self):
        """Build buttons shown left of Add, in the same row. Optional; the default
        builds none.

        Called once from the constructor, inside that centered horizontal row; give
        each button a width of :data:`BUTTON_WIDTH`.
        """

    def build_extra_file_rows(self):
        """Build rows shown below the File row while Source is File. Optional; the
        default builds none.

        Called once from the constructor, inside a vertical stack, only for a window
        with :attr:`FILE_EXTENSIONS`; build each row as a label of the property panel's
        label width and a field filling the rest, as the File row is.
        """

    def file_category(self) -> str:
        """Return the category the file in the File row is added as.

        Called whenever the selected file is read, so it may follow a row of
        :meth:`build_extra_file_rows`; a file added as another category is a new entry.

        Optional; the default is :attr:`FILE_CATEGORY`.
        """
        return self.FILE_CATEGORY

    def build_extra_hints(self):
        """Build hints shown below the move/rotate hint. Optional; the default builds none.

        Called once from the constructor, inside the window's vertical stack; build
        each hint as the widgets of a ``with hint_callout():`` block, so it looks
        like the move/rotate hint.
        """

    async def transformation_frame(self, attaching_prim_path: str) -> Gf.Matrix4d | None:
        """Return the world frame Position and Rotation are read in, or ``None`` when
        they do not place the asset.

        Called on every ghost refresh, with ``attaching_prim_path`` naming a prim in
        the stage. While it returns a frame, the gizmo is shown on the ghost; ``None``
        hides it. May raise the services' ``HTTPException`` or the core layer's
        ``RuntimeError``; the ghost is then removed and the message shown as the reason
        there is no preview.

        Optional; the default is the stored mount link of the robot the Attaching
        Prim is part of, and ``None`` when it is part of no robot.
        """
        robot_id = await self._articulation_service.find_robot_for_prim(attaching_prim_path)
        if robot_id is None:
            return None
        return self._world_transform(self._arm_mount_path(robot_id))

    def place_ghost(self, attaching_prim_path: str, transformation_frame: Gf.Matrix4d | None):
        """Move the ghost to where :meth:`add_selected_asset` would put the selected asset.

        Called on every ghost refresh, once the ghost shows the selected asset, with
        ``attaching_prim_path`` naming a prim in the stage and the frame
        :meth:`transformation_frame` returned. Must place the ghost through
        ``self._ghost`` (:meth:`AssetGhost.place_under` or
        :meth:`AssetGhost.place_on_mount`).

        Optional; the default stands the asset's mount body at the entered
        transformation in ``transformation_frame``, as a tool or mesh attached to a
        robot, and at the Attaching Prim's origin when the frame is ``None``.
        """
        if transformation_frame is None:
            self._ghost.place_under(self._world_transform(attaching_prim_path))
            return
        self._ghost.place_on_mount(
            robot_assembler.offset_matrix(self._transformation_fields.transformation())
            * transformation_frame
        )

    def gizmo_pose_in_asset(self) -> Gf.Matrix4d:
        """Return where the gizmo stands, in the frame of what Position and Rotation place.

        Called on every ghost refresh, once :meth:`place_ghost` has placed the ghost.
        Dragging the gizmo moves the asset so that this part of it follows the gizmo.

        Optional; the default is the identity: the gizmo stands on the placed frame
        itself, the asset's mount body or, for a ghost placed with
        :meth:`AssetGhost.place_under`, its root.
        """
        return Gf.Matrix4d(1.0)

    @abc.abstractmethod
    async def add_selected_asset(self, asset: dict, attaching_prim_path: str) -> str:
        """Load the selected asset store asset into the stage at ``attaching_prim_path``.

        Called when Add is pressed, with ``attaching_prim_path`` naming a prim in the
        stage. ``asset`` is the selected asset store entry (``manufacturer``, ``model``,
        ``bundle``, ``category`` and any extra index fields), or the entry that stands
        for a file (see :attr:`FILE_EXTENSIONS`). Must load it through the bridge
        services with the keyword arguments :meth:`load_sources` returns -- for an
        asset store entry ``asset_info``, so they download it and apply the asset store's
        defaults -- and place new prims at :meth:`_free_destination_path`. May raise
        the services' ``HTTPException`` or the core layer's ``RuntimeError``, whose
        message is shown to the user.

        Returns the message shown on success.
        """

    @staticmethod
    def load_sources(asset: dict) -> dict:
        """Return the keyword arguments that load ``asset`` through the bridge services.

        ``urdf_path``, ``usd_path`` and ``asset_info``, of which exactly one is set: the
        file of an entry that stands for a file, by its extension, otherwise the
        asset store entry itself.
        """
        file_path = asset.get(FILE_PATH_KEY)
        if file_path is None:
            return {"urdf_path": None, "usd_path": None, "asset_info": asset}
        if Path(file_path).suffix.lower() == ".urdf":
            return {"urdf_path": file_path, "usd_path": None, "asset_info": None}
        return {"urdf_path": None, "usd_path": file_path, "asset_info": None}

    def show(self, attaching_prim_path: str):
        """Open the window with ``attaching_prim_path`` pre-filled as the Attaching Prim.

        The asset store is loaded on the first open, and retried on later opens until
        it yields any asset. Opening the window while it loads starts no second load.
        The group and Model are set to None, and Position and Rotation are reset to
        zero unless an add is running.
        """
        self._attaching_prim_model.set_value(attaching_prim_path)
        # A file may have been edited since the window was last open: preview it anew.
        self._file_assets.clear()
        # Add is disabled exactly while an add runs, and that add still reads the fields.
        if self._add_button.enabled:
            self._transformation_fields.reset()
        if self._group_dropdown.get_items():
            # Selecting the group's None also sets Model to None.
            self._group_dropdown.set_selection(NO_SELECTION_LABEL)
        self._window.visible = True
        if not self._assets and (self._asset_store_load is None or self._asset_store_load.done()):
            self._asset_store_load = asyncio.ensure_future(self._load_asset_store())
        self.update_ghost()

    def update_ghost(self):
        """Bring the ghost in line with the window: its model, Attaching Prim and fields.

        Returns at once; the ghost follows asynchronously. Changes that arrive while it
        is being brought up to date are applied together afterwards, so the ghost
        always ends at the latest values.
        """
        self._ghost_outdated = True
        if self._ghost_refresh is None or self._ghost_refresh.done():
            self._ghost_refresh = asyncio.ensure_future(self._refresh_ghost())

    def close(self):
        """Close the window, which removes the ghost. An add already running carries on."""
        self._window.visible = False

    def destroy(self):
        """Remove the ghost and the gizmo and release the window's widgets."""
        self._ghost.remove()
        self._gizmo.destroy()
        if self._file_picker is not None:
            self._file_picker.destroy()
            self._file_picker = None
        self._selection_subscription = None
        self._window.destroy()

    def _on_visibility_changed(self, visible: bool):
        """Keep the stage unselected while the window is open, and remove the ghost and
        the gizmo as soon as it closes, before an add starts loading."""
        if visible:
            # A selected prim gets Kit's own gizmo, which would stand beside the
            # window's; so nothing stays selected while the window is open.
            deselect_all()
            usd_context = omni.usd.get_context()
            self._selection_subscription = (
                usd_context.get_stage_event_stream().create_subscription_to_pop_by_type(
                    int(omni.usd.StageEventType.SELECTION_CHANGED),
                    lambda _: deselect_all(),
                    name="telekinesis add window selection lock",
                )
            )
        else:
            self._selection_subscription = None
            self._remove_ghost()
        self.update_ghost()

    def _remove_ghost(self):
        """Remove the ghost and the gizmo standing on it."""
        self._ghost.remove()
        self._ghost_asset = None
        self._gizmo.hide()

    def _on_gizmo_dragged(self, pose: Gf.Matrix4d):
        """Enter the dragged world ``pose``, read in the transformation frame, in
        Position and Rotation, which moves the ghost after it."""
        # Gf composes row-vector first: the gizmo's pose in the placed frame, then the
        # entered offset, then the transformation frame.
        translation, rotation = robot_assembler.matrix_to_translation_rotation(
            self._gizmo_in_asset.GetInverse() * pose * self._gizmo_frame.GetInverse()
        )
        self._transformation_fields.set_transformation(
            models.Transformation(translation=translation, rotation=rotation)
        )

    def _on_group_selected(self, _group: str):
        """Offer the group's models and show the selected one as the ghost."""
        self._model_dropdown.repopulate()
        # Repopulating calls the model callback only when the selected name changed.
        self.update_ghost()

    async def _refresh_ghost(self):
        """Bring the ghost up to date until no change is left unapplied.

        A model that cannot be fetched, previewed or placed removes the ghost and
        leaves the reason in the status line.
        """
        while self._ghost_outdated:
            self._ghost_outdated = False
            try:
                await self._bring_ghost_up_to_date()
            except HTTPException as exc:
                self._show_no_preview(exc.detail)
            except RuntimeError as exc:
                # The core layer's user-facing error, which the services translate to 422.
                self._show_no_preview(exc)

    async def _bring_ghost_up_to_date(self):
        """Show the selected asset as the ghost, then place it where Add would put it.

        No ghost is shown while the window is closed, no model is selected, or the
        Attaching Prim names no prim. A model is fetched and previewed only when it is
        not the one shown already.
        """
        asset = self._selected_asset()
        attaching_prim_path = self._attaching_prim_model.get_value_as_string()
        stage = omni.usd.get_context().get_stage()
        if (
            not self._window.visible
            or asset is None
            or not stage.GetPrimAtPath(attaching_prim_path)
        ):
            self._remove_ghost()
            return

        if asset is not self._ghost_asset:
            self._status_label.text = "Loading preview..."
            if FILE_PATH_KEY in asset:
                # A file of the user's own may change between opens, so it is not cached.
                preview_path = await asset_loader.build_preview_asset(asset[FILE_PATH_KEY])
            else:
                fetched = await self._asset_library_service.fetch_asset(
                    asset["category"], asset["manufacturer"], asset["model"]
                )
                main_file = fetched["local_path"]
                if main_file not in self._preview_asset_paths:
                    self._preview_asset_paths[main_file] = await asset_loader.build_preview_asset(
                        main_file
                    )
                preview_path = self._preview_asset_paths[main_file]
            if self._ghost_outdated:
                # The window changed while the preview loaded; the next pass shows the
                # latest selection instead of this one.
                return
            self._ghost.show(preview_path)
            self._ghost_asset = asset
            self._status_label.text = ""
        transformation_frame = await self.transformation_frame(attaching_prim_path)
        self.place_ghost(attaching_prim_path, transformation_frame)
        if transformation_frame is None:
            self._gizmo.hide()
            return
        self._gizmo_frame = transformation_frame
        self._gizmo_in_asset = self.gizmo_pose_in_asset()
        self._gizmo.show(
            self._gizmo_in_asset
            * robot_assembler.offset_matrix(self._transformation_fields.transformation())
            * transformation_frame
        )

    def _show_no_preview(self, reason):
        """Remove the ghost and say why the selected asset has no preview."""
        self._remove_ghost()
        self._status_label.text = f"No preview: {reason}"

    async def _mount_path_for_auto_placement(self) -> str | None:
        """Return the stored mount link of the robot the Attaching Prim is part of, for
        an Auto-calculate Placement button, or ``None`` once the status line says what
        is missing.

        Needs the ghost of the selected model to be shown and up to date, since a
        placement is measured on it, and the Attaching Prim to be part of a robot that
        stores a mount link.
        """
        if self._ghost_asset is None or not self._ghost_refresh.done():
            self._status_label.text = (
                "Auto-calculate Placement places the preview: press it once the preview shows."
            )
            return None
        robot_id = await self._articulation_service.find_robot_for_prim(
            self._attaching_prim_model.get_value_as_string()
        )
        if robot_id is None:
            self._status_label.text = (
                "Auto-calculate Placement needs an Attaching Prim that is part of a robot."
            )
            return None
        try:
            return self._arm_mount_path(robot_id)
        except HTTPException as exc:
            self._status_label.text = f"Auto-calculate Placement failed: {exc.detail}"
        except RuntimeError as exc:
            self._status_label.text = f"Auto-calculate Placement failed: {exc}"
        return None

    def _arm_mount_path(self, robot_id: str) -> str:
        """Return the prim path of the robot's stored mount link.

        Raises:
            HTTPException: 422 if the robot stores no mount link.
            RuntimeError: If the robot has no prim of its mount link's name.
        """
        return robot_assembler.find_prim_by_name(
            omni.usd.get_context().get_stage(),
            self._articulation_service.get_device(robot_id).prim_path,
            self._articulation_service.resolve_arm_mount_link(robot_id),
        )

    @staticmethod
    def _world_transform(prim_path: str):
        """Return the world transform of the prim at ``prim_path`` as a ``Gf.Matrix4d``."""
        return omni.usd.get_world_transform_matrix(
            omni.usd.get_context().get_stage().GetPrimAtPath(prim_path)
        )

    async def _load_asset_store(self):
        """Fill the dropdowns from every category; report categories that fail to load.

        A category that fails (e.g. one with no assets yet) does not hide the others.
        """
        self._status_label.text = "Loading asset store..."
        assets = []
        errors = []
        for category in self.asset_categories():
            try:
                entries = await self._asset_library_service.list_assets(category)
            except HTTPException as exc:
                errors.append(str(exc.detail))
                continue
            assets.extend({**entry, "category": category} for entry in entries)
        self._assets = assets
        self._group_dropdown.set_items(
            [
                NO_SELECTION_LABEL,
                *sorted({self.group_of_asset(asset) for asset in self._assets}),
            ],
            select_index=0,
        )
        self._model_dropdown.repopulate()
        self._status_label.text = "; ".join(errors)
        self.update_ghost()

    def _models_of_selected_group(self) -> list[str]:
        """Return None followed by the models of the group selected in the group dropdown."""
        group = self._group_dropdown.get_selection()
        return [
            NO_SELECTION_LABEL,
            *sorted(
                asset["model"] for asset in self._assets if self.group_of_asset(asset) == group
            ),
        ]

    def _file_source_selected(self) -> bool:
        """Return whether Source is File, which only a window with FILE_EXTENSIONS offers."""
        return (
            self._source_dropdown is not None
            and self._source_dropdown.get_selection() == FILE_SOURCE_LABEL
        )

    def _file_types_text(self) -> str:
        """Return the accepted extensions as text, e.g. ``".urdf, .usd or .usda"``."""
        *others, last = self.FILE_EXTENSIONS
        return f"{', '.join(others)} or {last}" if others else last

    def _on_source_selected(self, _source: str):
        """Show the group and Model dropdowns for Asset Store, the File row for File."""
        if self._file_row is None:
            # Selecting Asset Store while the window is still being built.
            return
        file_source = self._file_source_selected()
        self._group_dropdown.visible = not file_source
        self._model_dropdown.visible = not file_source
        self._file_row.visible = file_source
        self._extra_file_rows.visible = file_source
        self._status_label.text = ""
        self.update_ghost()

    def _on_browse_clicked(self):
        """Open a file dialog listing folders and files with the accepted extensions."""
        # Imported on first use: the dialog's extension loads only when Browse is pressed.
        from omni.kit.window.filepicker import (  # pylint: disable=import-outside-toplevel
            FilePickerDialog,
        )

        if self._file_picker is None:
            self._file_picker = FilePickerDialog(
                f"Choose a {self._file_types_text()} file",
                apply_button_label="Choose",
                click_apply_handler=self._on_file_chosen,
                click_cancel_handler=lambda _file_name, _dir_name: self._file_picker.hide(),
                item_filter_fn=lambda item: (
                    item.is_folder or Path(item.path).suffix.lower() in self.FILE_EXTENSIONS
                ),
            )
        self._file_picker.show()

    def _on_file_chosen(self, file_name: str, dir_name: str):
        """Enter the chosen file in the File row, which previews it."""
        self._file_picker.hide()
        if file_name:
            self._file_path_model.set_value(str(Path(dir_name) / file_name))

    def _selected_file_asset(self) -> dict | None:
        """Return the entry that stands for the file in the File row, or ``None`` while the
        row names no existing file with an accepted extension."""
        path_text = self._file_path_model.get_value_as_string().strip().strip('"')
        if not path_text:
            return None
        path = Path(path_text)
        if path.suffix.lower() not in self.FILE_EXTENSIONS or not path.is_file():
            return None
        resolved_path = str(path.resolve())
        category = self.file_category()
        # Keyed by category too: the same file added as another kind of asset is
        # another entry, so the ghost refresh sees the change.
        file_key = f"{category}|{resolved_path}"
        if file_key not in self._file_assets:
            self._file_assets[file_key] = {
                "category": category,
                "manufacturer": "",
                "model": path.stem,
                FILE_PATH_KEY: resolved_path,
            }
        return self._file_assets[file_key]

    def _asset_label(self, asset: dict) -> str:
        """Return how notifications name ``asset``: its file name, or its group and model."""
        if FILE_PATH_KEY in asset:
            return Path(asset[FILE_PATH_KEY]).name
        return f"{self.group_of_asset(asset)} {asset['model']}"

    def _selected_asset(self) -> dict | None:
        """Return the asset store entry selected in the dropdowns, or the entry that stands for
        the file in the File row while Source is File, or ``None`` when there is none."""
        if self._file_source_selected():
            return self._selected_file_asset()
        group = self._group_dropdown.get_selection()
        model = self._model_dropdown.get_selection()
        return next(
            (
                candidate
                for candidate in self._assets
                if self.group_of_asset(candidate) == group and candidate["model"] == model
            ),
            None,
        )

    def _on_add_clicked(self):
        """Check the selected asset and the Attaching Prim, then close the window and add it.

        A missing selection or an Attaching Prim that is not a prim in the stage keeps
        the window open with the reason in the status line, before anything is
        downloaded or loaded.
        """
        asset = self._selected_asset()
        if asset is None:
            if self._file_source_selected():
                self._status_label.text = (
                    f"Choose a {self._file_types_text()} file that exists, with Browse."
                )
            else:
                self._status_label.text = f"Select a {self.GROUP_LABEL.lower()} and model first."
            return
        attaching_prim_path = self._attaching_prim_model.get_value_as_string()
        if not omni.usd.get_context().get_stage().GetPrimAtPath(attaching_prim_path):
            self._status_label.text = f"'{attaching_prim_path}' is not a prim in the stage."
            return

        self._status_label.text = ""
        self._window.visible = False
        asyncio.ensure_future(self._add_asset(asset, attaching_prim_path))

    async def _add_asset(self, asset: dict, attaching_prim_path: str):
        """Pass ``asset`` to :meth:`add_selected_asset` and notify the outcome."""
        asset_label = self._asset_label(asset)
        self._add_button.enabled = False
        notification_manager.post_notification(f"Adding {asset_label}...")
        try:
            success_message = await self.add_selected_asset(asset, attaching_prim_path)
        except HTTPException as exc:
            self._post_add_failure(asset_label, exc.detail)
        except RuntimeError as exc:
            # The core layer's user-facing error, which the services translate to 422.
            self._post_add_failure(asset_label, exc)
        else:
            notification_manager.post_notification(success_message)
        finally:
            self._add_button.enabled = True

    @staticmethod
    def _post_add_failure(asset_label: str, reason):
        """Notify that adding ``asset_label`` failed, as a warning that stays until dismissed."""
        notification_manager.post_notification(
            f"Adding {asset_label} failed: {reason}",
            hide_after_timeout=False,
            status=notification_manager.NotificationStatus.WARNING,
            button_infos=[notification_manager.NotificationButtonInfo("OK", on_complete=None)],
        )

    @staticmethod
    def _free_destination_path(
        attaching_prim_path: str, asset_name: str, robot_prim_path: str | None = None
    ) -> str:
        """Return a prim path no prim in the stage uses yet, for a new asset named ``asset_name``.

        Without ``robot_prim_path`` the path lies under ``attaching_prim_path``. With
        it, the asset is to be joined to that robot with a fixed joint, and bodies
        nested under a link would not follow it, so the path lies beside the robot --
        in its ``<model>_assembly`` Xform when it has one -- outside any rigid body the
        robot stands in (see
        :func:`..core.asset_loader.path_beside_clear_of_rigid_bodies`). A name already
        taken gets a numeric suffix, so every add creates a new prim.
        """
        stage = omni.usd.get_context().get_stage()
        prim_name = Tf.MakeValidIdentifier(asset_name)
        if robot_prim_path is None:
            path = f"{attaching_prim_path.rstrip('/')}/{prim_name}"
        else:
            path = asset_loader.path_beside_clear_of_rigid_bodies(stage, robot_prim_path, prim_name)
        return omni.usd.get_stage_next_free_path(stage, path, False)
