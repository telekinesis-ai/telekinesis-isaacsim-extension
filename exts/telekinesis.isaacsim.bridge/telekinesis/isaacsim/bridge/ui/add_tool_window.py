# SPDX-License-Identifier: Apache-2.0
"""The Add Tool window opened from the right-click Create menu."""

import asyncio

import omni.usd
from fastapi import HTTPException
from isaacsim.gui.components import element_wrappers
from omni import ui
from pxr import Gf, Sdf

from ..comm import models
from ..comm.services.articulations import ArticulationService
from ..comm.services.asset_library import AssetLibraryService
from ..comm.services.poses import PoseService
from ..comm.services.surface_grippers import SurfaceGripperService
from ..core import robot_assembler
from .add_asset_window import BUTTON_WIDTH, FILE_PATH_KEY, AddAssetWindow, enable_type_ahead

PARALLEL_GRIPPER_CATEGORY = "tools/parallel_grippers"
SUCTION_GRIPPER_CATEGORY = "tools/suction_grippers"
WELDING_GUN_CATEGORY = "tools/welding_guns"

# Tool Type entries of a file of one's own, each with the category it is added as.
FILE_TOOL_TYPES = {
    "Parallel Gripper": PARALLEL_GRIPPER_CATEGORY,
    "Suction Gripper": SUCTION_GRIPPER_CATEGORY,
}


class AddToolWindow(AddAssetWindow):
    """A window that loads a gripper from the Telekinesis asset library or a file of the
    user's own, attaching it to a robot.

    A parallel gripper is registered as an articulation (``PUT /articulations``), a
    suction gripper as a surface gripper (``PUT /surface_grippers``). When the
    attaching prim is part of a robot, the gripper is loaded beside the robot -- in
    the robot's ``<model>_assembly`` Xform when Add Robot created one -- outside any
    rigid body the robot stands in, and assembled onto the robot's stored mount
    link at the entered offset, as ``assemble_robot`` does: a parallel gripper is
    merged into the robot's articulation, a suction gripper is bolted on and keeps its
    own id. Once assembled, the robot's hidden ``tool_base`` TCP is placed at the
    gripper's base, the frame Add Pose ▸ From Tool teaches. A robot takes one gripper:
    one that already has a gripper, or stores no mount link, refuses the add before
    anything is loaded. Otherwise the gripper is only loaded under the attaching prim.
    An assembly cannot be undone. The window's
    ghost shows the gripper on the mount link at the entered offset, following every
    edit of it, or at the attaching prim off a robot.

    Source File loads a gripper of the user's own from a file instead of the
    asset store, and its Tool Type row says which kind it is. A parallel gripper, from
    a URDF or USD, is registered as an articulation from that file, so the URDF is
    imported or the USD referenced. A suction gripper, from a USD only, is registered
    as a surface gripper from that file: Isaac Sim models a suction gripper as a
    Surface Gripper, which only USD describes, so the USD must hold an
    ``IsaacSurfaceGripper`` prim and its attachment points. Either is previewed,
    placed, assembled and given the ``tool_base`` TCP exactly as an asset store gripper
    of its kind is, mounted at its base link. A welding gun of one's own is not
    offered.

    Auto-calculate Placement enters the offset that stands the gripper in front of
    the robot's flange: the gripper's Z axis along the flange's Z axis, its X axis
    along the flange's X axis, its base origin on the flange axis, and its backmost
    point on the flange face. The flange is the robot's ``tool0`` under the mount
    link (the ROS-Industrial tool flange, Z pointing out of the face) or, when it
    has none, the mount link itself. It assumes the gripper's own +Z points from
    its base towards its fingers; a gripper authored otherwise comes out turned and
    needs the Rotation fixed by hand.

    Example:
        window = AddToolWindow(bridge_server.asset_library_service,
                               bridge_server.articulation_service,
                               bridge_server.surface_gripper_service,
                               bridge_server.pose_service)
        window.show("/World/ur10e/wrist_3_link")
    """

    # A gripper of one's own, from its URDF or its USD; a suction gripper from its USD only.
    FILE_EXTENSIONS = (".urdf", ".usd", ".usda", ".usdc")
    FILE_CATEGORY = PARALLEL_GRIPPER_CATEGORY

    def __init__(
        self,
        asset_library_service: AssetLibraryService,
        articulation_service: ArticulationService,
        surface_gripper_service: SurfaceGripperService,
        pose_service: PoseService,
    ):
        self._surface_gripper_service = surface_gripper_service
        self._pose_service = pose_service
        # Built by build_extra_file_rows, from the base class constructor.
        self._tool_type_dropdown = None
        super().__init__("Add Tool", asset_library_service, articulation_service)

    def asset_categories(self) -> list[str]:
        """Offer the parallel grippers, suction grippers and welding guns of the asset store."""
        return [PARALLEL_GRIPPER_CATEGORY, SUCTION_GRIPPER_CATEGORY, WELDING_GUN_CATEGORY]

    def build_extra_file_rows(self):
        """Add the Tool Type row, which says what kind of gripper the file is."""
        self._tool_type_dropdown = element_wrappers.DropDown(
            "Tool Type",
            tooltip="What kind of gripper the file is. A suction gripper loads from a USD only.",
            on_selection_fn=lambda _: self.update_ghost(),
            add_flourish=False,
        )
        self._tool_type_dropdown.set_items(list(FILE_TOOL_TYPES), select_index=0)
        enable_type_ahead(self._tool_type_dropdown)

    def file_category(self) -> str:
        """Return the category of the selected Tool Type, a parallel gripper until it is built."""
        if self._tool_type_dropdown is None:
            return PARALLEL_GRIPPER_CATEGORY
        return FILE_TOOL_TYPES[self._tool_type_dropdown.get_selection()]

    def build_extra_buttons(self):
        """Add Auto-calculate Placement, left of Add."""
        ui.Button(
            "Auto-calculate Placement",
            width=BUTTON_WIDTH,
            clicked_fn=lambda: asyncio.ensure_future(self._auto_calculate_placement()),
        )

    async def _auto_calculate_placement(self):
        """Enter the offset that stands the gripper in front of the robot's flange.

        Needs the ghost of the selected gripper to be shown and up to date, and the
        Attaching Prim to be part of a robot; otherwise the status line says what is
        missing. The result does not depend on the entered offset, so pressing it
        again changes nothing.
        """
        arm_mount_path = await self._mount_path_for_auto_placement()
        if arm_mount_path is None:
            return
        flange_path = robot_assembler.find_flange_frame(
            omni.usd.get_context().get_stage(), arm_mount_path
        )
        flange_in_mount = (
            self._world_transform(flange_path) * self._world_transform(arm_mount_path).GetInverse()
        )
        # Moves the gripper's backmost point onto the flange face.
        distance = -self._ghost.bounds_in_mount_frame().GetMin()[2]
        # Gf composes row-vector first: the gripper in the flange's frame, then the
        # flange in the mount link's frame, where the offset is read.
        placement = Gf.Matrix4d().SetTranslate(Gf.Vec3d(0.0, 0.0, distance)) * flange_in_mount
        translation, rotation = robot_assembler.matrix_to_translation_rotation(placement)
        self._transformation_fields.set_transformation(
            models.Transformation(translation=translation, rotation=rotation)
        )
        self._status_label.text = (
            f"Auto-calculate Placement stood the gripper {distance:.3f} m along the Z "
            f"axis of {Sdf.Path(flange_path).name}."
        )

    async def add_selected_asset(self, asset: dict, attaching_prim_path: str) -> str:
        """Load the gripper and, when ``attaching_prim_path`` is part of a robot, assemble it on."""
        file_path = asset.get(FILE_PATH_KEY)
        if (
            asset["category"] == SUCTION_GRIPPER_CATEGORY
            and file_path is not None
            and not file_path.lower().endswith((".usd", ".usda", ".usdc"))
        ):
            # Checked before anything is loaded. Isaac Sim models a suction gripper as a
            # Surface Gripper, which a URDF cannot describe.
            raise HTTPException(
                status_code=422,
                detail=(
                    "A suction gripper loads from a USD only: Isaac Sim models it as a "
                    "Surface Gripper, which a URDF cannot describe."
                ),
            )
        robot_id = await self._articulation_service.find_robot_for_prim(attaching_prim_path)
        robot_prim_path = None
        if robot_id is not None:
            # Checked before anything is loaded, so a robot that stores no mount link,
            # or already has a gripper, fails the add without leaving a gripper behind.
            self._articulation_service.resolve_arm_mount_link(robot_id)
            assembled_gripper_id = self._articulation_service.assembled_gripper_id(robot_id)
            if assembled_gripper_id is not None:
                raise HTTPException(
                    status_code=409,
                    detail=self._articulation_service.second_gripper_message(
                        robot_id, assembled_gripper_id
                    ),
                )
            robot_prim_path = self._articulation_service.get_device(robot_id).prim_path
        tool_path = self._free_destination_path(
            attaching_prim_path, asset["model"], robot_prim_path
        )

        if asset["category"] == SUCTION_GRIPPER_CATEGORY:
            # An asset store entry by its asset_info, a file of one's own by its path.
            if file_path is None:
                tool = await self._surface_gripper_service.create_surface_gripper(
                    tool_path, asset_info=asset
                )
            else:
                tool = await self._surface_gripper_service.create_surface_gripper(
                    tool_path, usd_path=file_path
                )
            tool_id = tool["surface_gripper_id"]
        else:
            # An asset store entry by its asset_info, a file of one's own by its path.
            tool = await self._articulation_service.create_articulation(
                tool_path, **self.load_sources(asset)
            )
            tool_id = tool["articulation_id"]

        if robot_id is None:
            return f"Added {tool_id} at {tool['prim_path']}."
        assembly = await self._articulation_service.assemble_robot(
            robot_id,
            tool_id,
            None,
            None,
            self._transformation_fields.transformation(),
            True,
        )
        attached_message = (
            f"Added {tool_id} at {tool['prim_path']} and attached it to {robot_id} "
            f"at {assembly['arm_mount_link']}."
        )
        try:
            await self._pose_service.place_tool_base_tcp(robot_prim_path)
        except HTTPException as exc:
            # The tool is attached either way; Add Pose ▸ From Tool places the TCP later.
            return f"{attached_message} Its tool_base TCP was not placed: {exc.detail}"
        return attached_message
