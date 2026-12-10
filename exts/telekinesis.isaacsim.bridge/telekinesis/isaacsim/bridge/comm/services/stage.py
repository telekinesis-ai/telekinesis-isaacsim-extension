# SPDX-License-Identifier: Apache-2.0
"""Stage service: the orchestration behind the ``/stage`` routes.

``StageService`` is the single source of the "current USD stage, or 409 if none"
rule (``stage()``); every other method builds on it to read/replace the open
stage, list articulation roots, get/set stage units, and author physics scene
settings. It holds no stage state -- the open stage lives in ``omni.usd``, not
here -- so one shared instance serves all requests.

It stays free of :mod:`..comm.models`: units are passed as a plain float and the
router wraps/unwraps the ``StageUnits`` model, keeping the dependency arrow
one-directional (comm -> services). omni/pxr imports are lazy so this module
imports outside Isaac Sim.
"""

from fastapi import HTTPException

from .asset_library import AssetLibraryService


class StageService:
    """Read and edit the open USD stage (scene, units, physics scene settings).

    Asset Store assets added to the scene are downloaded through
    ``asset_library_service``.
    """

    def __init__(self, asset_library_service: AssetLibraryService):
        self._asset_library_service = asset_library_service

    def stage(self):
        """Current USD stage, or 409 if no stage is open.

        The one place the "no stage" rule lives; other stage/prim logic builds on it.
        """
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise HTTPException(status_code=409, detail="no USD stage is open")
        return stage

    def get_active_scene(self):
        """URI/identifier of the open USD stage (empty string if none)."""
        import omni.usd

        return omni.usd.get_context().get_stage_url() or ""

    async def open_scene(self, uri):
        """Open the USD stage at ``uri`` (replaces the current stage)."""
        import omni.usd

        success, error = await omni.usd.get_context().open_stage_async(uri)
        if not success:
            raise HTTPException(status_code=400, detail=f"could not open '{uri}': {error}")

    def export_scene(self, uri):
        """Write the open stage's root layer to ``uri`` and return the path written.

        What is exported is the stage as authored, with everything done to it since it
        was opened: devices loaded, tools assembled onto arms, cameras mounted, and the
        bridge's tags on them. Opened again, such a scene has its devices in place, so
        a client's connect and assemble calls find them done. Export with the timeline
        stopped: while it plays, the transforms physics writes each step are exported
        in place of the authored ones. References keep the paths they were authored
        with, so a file with relative references belongs in the folder of the scene it
        was opened from.

        Raises:
            HTTPException: 409 when no stage is open or the timeline is not stopped;
                422 when the file cannot be written.
        """
        import omni.timeline
        import omni.usd

        usd_stage = omni.usd.get_context().get_stage()
        if usd_stage is None:
            raise HTTPException(status_code=409, detail="no stage is open")
        if not omni.timeline.get_timeline_interface().is_stopped():
            raise HTTPException(
                status_code=409, detail="stop the timeline before exporting the scene"
            )
        if not usd_stage.GetRootLayer().Export(uri):
            raise HTTPException(status_code=422, detail=f"could not write '{uri}'")
        return {"uri": uri}

    async def add_to_scene(self, uri, prim_path, asset_info=None):
        """Reference the USD, OBJ, GLB or glTF asset at ``uri`` into the open stage.

        The asset is referenced onto ``prim_path``.

        The counterpart to :meth:`open_scene` for adding one device to a stage instead
        of replacing it: the asset arrives as one prim beside what is already there,
        so a cell someone has built survives bringing a conveyor or a sensor into it.
        An OBJ, GLB or glTF mesh is converted to USD first and arrives without physics.

        ``uri`` names an asset on the machine running Isaac Sim, not a URL.
        ``asset_info`` (``{"category", "manufacturer", "model"}``) instead names an
        asset store asset, which is downloaded into the cache once and loaded from
        there. Exactly one of the two is given. Returns the prim path the asset
        arrived at, and leaves the timeline stopped.

        Raises:
            HTTPException: 400 unless exactly one of ``uri`` and ``asset_info`` is
                given; 404/502 from :meth:`AssetLibraryService.fetch_asset`; 422 if
                loading the asset fails.
        """
        from pathlib import Path

        from ...core.asset_loader import import_mesh_at, reference_usd_at

        if (uri is None) == (asset_info is None):
            raise HTTPException(
                status_code=400,
                detail="give either uri or asset_info, not both or neither",
            )
        if asset_info is not None:
            fetched = await self._asset_library_service.fetch_asset(
                asset_info["category"], asset_info["manufacturer"], asset_info["model"]
            )
            uri = fetched["local_path"]
        is_mesh = Path(uri).suffix.lower() in {".obj", ".glb", ".gltf"}
        load = import_mesh_at if is_mesh else reference_usd_at
        try:
            return await load(self.stage(), uri, prim_path)
        except RuntimeError as exc:
            # 422: well-formed request, but loading the asset itself failed.
            raise HTTPException(status_code=422, detail=str(exc)) from exc

    def list_motion_groups(self):
        """Prim paths of every articulation root in the stage (potential robots)."""
        from pxr import Usd, UsdPhysics

        stage = self.stage()
        return [
            prim.GetPath().pathString
            for prim in Usd.PrimRange(stage.GetPseudoRoot())
            if prim.HasAPI(UsdPhysics.ArticulationRootAPI)
        ]

    def get_units(self):
        """Linear scale of the stage in meters per unit."""
        from pxr import UsdGeom

        return UsdGeom.GetStageMetersPerUnit(self.stage())

    def update_units(self, meters_per_unit):
        """Set the stage's meters-per-unit scale."""
        from pxr import UsdGeom

        UsdGeom.SetStageMetersPerUnit(self.stage(), meters_per_unit)

    async def set_solve_articulation_contact_last(self, enabled: bool) -> None:
        """Stop simulation and set contact ordering on every physics scene.

        Creates ``/physicsScene`` if none exists. The timeline remains stopped;
        its next play creates the solver with the new order. Changes are authored
        in the current edit layer without saving it. Raises 409 if no stage is open.
        """
        import omni.kit.app
        import omni.timeline
        from pxr import PhysxSchema, Sdf, UsdPhysics

        stage = self.stage()
        # PhysX reads this immutable scene flag when simulation is initialized.
        omni.timeline.get_timeline_interface().stop()
        await omni.kit.app.get_app().next_update_async()
        scenes = [prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
        if not scenes:
            scenes = [UsdPhysics.Scene.Define(stage, "/physicsScene").GetPrim()]
        for prim in scenes:
            scene_api = PhysxSchema.PhysxSceneAPI.Apply(prim)
            if hasattr(scene_api, "CreateSolveArticulationContactLastAttr"):
                scene_api.CreateSolveArticulationContactLastAttr(enabled)
            else:
                # Isaac Sim 5.1 exposes this setting as a custom USD attribute.
                prim.CreateAttribute(
                    "physxScene:solveArticulationContactLast",
                    Sdf.ValueTypeNames.Bool,
                    custom=True,
                ).Set(enabled)

    async def set_cpu_simulation(self) -> None:
        """Stop simulation and switch physics to the CPU on every physics scene.

        Selects the CPU simulation device, disables GPU dynamics and uses the MBP
        broadphase on every physics scene. Creates ``/physicsScene`` if none
        exists. The timeline remains stopped; its next play creates the solver
        with these settings. Scene changes are authored in the current edit layer
        without saving it. Raises 409 if no stage is open.
        """
        import omni.kit.app
        import omni.timeline
        from isaacsim.core.simulation_manager import SimulationManager
        from pxr import PhysxSchema, UsdPhysics

        stage = self.stage()
        # PhysX reads these scene settings when simulation is initialized.
        omni.timeline.get_timeline_interface().stop()
        await omni.kit.app.get_app().next_update_async()
        scenes = [prim for prim in stage.Traverse() if prim.IsA(UsdPhysics.Scene)]
        if not scenes:
            scenes = [UsdPhysics.Scene.Define(stage, "/physicsScene").GetPrim()]
        SimulationManager.set_device("cpu")
        for prim in scenes:
            scene_api = PhysxSchema.PhysxSceneAPI.Apply(prim)
            scene_api.CreateEnableGPUDynamicsAttr().Set(False)
            scene_api.CreateBroadphaseTypeAttr().Set("MBP")
