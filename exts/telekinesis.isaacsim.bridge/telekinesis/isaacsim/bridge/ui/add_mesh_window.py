# SPDX-License-Identifier: Apache-2.0
"""The Add Mesh window opened from the right-click Create menu."""

from ..comm.services.articulations import ArticulationService
from ..comm.services.asset_library import AssetLibraryService
from ..comm.services.stage import StageService
from .add_asset_window import AddAssetWindow

MESH_CATEGORIES = ["attachments", "couplers"]


class AddMeshWindow(AddAssetWindow):
    """A window that loads a mesh from the Telekinesis asset library, mounting it on a robot.

    It offers the library's attachments and couplers, picked by Group (``attachments``
    or ``couplers``) and Model.

    The mesh is added as ``POST /stage/scene/reference`` would. When the attaching prim
    is part of a robot, the mesh is placed beside the robot -- in the robot's
    ``<model>_assembly`` Xform when Add Robot created one -- outside any rigid body the
    robot stands in, and fixed to the robot's stored mount link at the entered
    offset, as ``mount_prim`` does: it becomes a rigid body whose weight the arm
    carries, and its meshes collide as convex hulls. A robot that stores no mount
    link refuses the add before anything is loaded. Otherwise the mesh is added under
    the attaching prim as it is: an OBJ, GLB or glTF mesh arrives without physics, a
    USD asset with whatever physics it authors. The window's ghost shows the mesh on
    the mount link at the entered offset, following every edit of it, or at the
    attaching prim off a robot.

    Example:
        window = AddMeshWindow(bridge_server.asset_library_service,
                               bridge_server.articulation_service,
                               bridge_server.stage_service)
        window.show("/World/Table")
    """

    def __init__(
        self,
        asset_library_service: AssetLibraryService,
        articulation_service: ArticulationService,
        stage_service: StageService,
    ):
        self._stage_service = stage_service
        super().__init__("Add Mesh", asset_library_service, articulation_service)

    GROUP_LABEL = "Group"

    def asset_categories(self) -> list[str]:
        """Offer the attachment and coupler meshes of the asset store."""
        return MESH_CATEGORIES

    def group_of_asset(self, asset: dict) -> str:
        """List the mesh under the last folder of its category, e.g. ``couplers``."""
        return asset["category"].rsplit("/", 1)[-1]

    async def add_selected_asset(self, asset: dict, attaching_prim_path: str) -> str:
        """Add the mesh and, when ``attaching_prim_path`` is part of a robot, mount it there."""
        robot_id = await self._articulation_service.find_robot_for_prim(attaching_prim_path)
        robot_prim_path = None
        if robot_id is not None:
            # Checked before anything is loaded, so a robot that stores no mount link
            # fails the add without leaving a mesh behind.
            self._articulation_service.resolve_arm_mount_link(robot_id)
            robot_prim_path = self._articulation_service.get_device(robot_id).prim_path
        mesh_path = await self._stage_service.add_to_scene(
            None,
            self._free_destination_path(attaching_prim_path, asset["model"], robot_prim_path),
            asset,
        )

        if robot_id is None:
            return f"Added {mesh_path}."
        mount = await self._articulation_service.mount_prim(
            robot_id,
            mesh_path,
            None,
            self._transformation_fields.transformation(),
            True,
        )
        return f"Added {mesh_path} and mounted it on {robot_id} at {mount['arm_mount_link']}."
