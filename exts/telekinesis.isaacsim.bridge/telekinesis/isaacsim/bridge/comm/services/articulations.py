# SPDX-License-Identifier: Apache-2.0
"""The articulation registry: the orchestration layer behind the articulation HTTP routes.

``ArticulationService`` is the :class:`.device_registry.DeviceRegistry` mapping
``articulation_id`` -> :class:`..core.articulation.SingleArticulation`, plus the
operations on it: create (import + bind), look up, delete, list, drive its joints,
query its state / limits / driver joint, narrow which joints it drives, and
``assemble_robot`` (assemble a gripper onto an arm so both share one articulation).
There is no robot vs gripper device type -- one generic device drives whatever joint
subset it is pointed at; the robot/gripper semantics live in the client.

It owns mutable state (the device table and the assembly records), so exactly one
instance is shared across all requests -- :class:`BridgeServer` builds it once and
stashes it on ``app.state`` for the routers to reach via ``Depends`` (see
:mod:`..comm.dependencies`).

Transport coupling is deliberately minimal: error cases raise
``fastapi.HTTPException`` so the routers stay one-liners. omni/USD imports are
lazy (inside the methods that need them) so this module imports outside Isaac Sim.

Wire units mirror the rest of the bridge: radians for joints, meters for lengths.
"""

import asyncio
import pathlib

from fastapi import HTTPException

from ...core.articulation import SingleArticulation, find_driver_joint, joint_prims
from ...core.asset_loader import (
    import_urdf_at,
    reference_usd_at,
)
from ...core.robot_assembler import (
    MOUNT_JOINT_NAME,
    assemble_tool,
    attach_surface_gripper,
    bind_gripping_friction,
    bind_shared_articulation,
    find_prim_by_name,
    mount_prim,
    place_tcp,
)
from .asset_library import AssetLibraryService
from .device_registry import DeviceRegistry

# String attribute on an articulation's prim naming the link tools and prims are mounted
# onto. Stored in USD so it survives saving the stage and is shared by every client.
MOUNT_LINK_ATTRIBUTE = "telekinesis:mountLink"
# Relationship on a robot's assembly Xform targeting the robot prim, so the assembly and
# everything attached in it count as part of that robot. Authored by Add Robot, and by
# create_articulation when it loads an asset store robot into a parent that does not exist.
ASSEMBLY_ROBOT_RELATIONSHIP = "telekinesis:assemblyRobot"
# String attributes on a robot prim for the Telekinesis Isaac Sim Server: the id of the robot
# loaded for it there, the Synapse class name it is loaded from, the name of the link that
# class measures poses from, and the name of its default TCP frame. An asset store robot gets its
# class name in lowercase and its default TCP when it is loaded; connecting it stores the id,
# the exact class name, the base frame and the default TCP the server answers with.
ROBOT_ID_ATTRIBUTE = "telekinesis:robot:id"
ROBOT_CLASS_NAME_ATTRIBUTE = "telekinesis:robot:class_name"
ROBOT_BASE_FRAME_ATTRIBUTE = "telekinesis:robot:base_frame"
ROBOT_DEFAULT_TCP_ATTRIBUTE = "telekinesis:robot:default_tcp"
# Asset Store category of robot arms.
ROBOT_CATEGORY = "robots/manipulators"


class ArticulationService(DeviceRegistry):
    """The articulation registry shared by every request.

    Holds the ``articulation_id`` -> device table and the assembly records, and exposes
    create / get / delete / list, the generic joint setter and getters, the
    driven-subset setter, the driver-joint discovery getter, and ``assemble_robot``.
    One instance per running bridge.

    Each articulation's prim stores its id and, once narrowed, its driven joints, so
    reopening a saved stage restores the articulation under the same id, driving the
    same joints, and a gripper merged onto an arm or a suction gripper bolted onto one
    as assembled with it.

    ``assemble_robot`` accepts either kind of gripper, so this service composes the
    surface gripper registry (the way :class:`..services.prims.PrimService` composes
    the stage service) to resolve a ``gripper_id`` that belongs to it. Asset Store assets
    a create names by ``asset_info`` are downloaded through the asset library service.
    """

    device_kind = "articulation"

    def __init__(self, surface_gripper_service, asset_library_service: AssetLibraryService):
        super().__init__()
        self._asset_library_service = asset_library_service
        # arm_id -> {gripper_id, gripper_kind, arm_mount_link, gripper_mount_link}
        self._assemblies = {}
        # arm_id -> asyncio.Lock, serializes concurrent assembles of the same arm
        self._assembly_locks = {}
        # Serializes rebind_stale_devices, which a request and a prim removal can both start.
        self._rebind_lock = asyncio.Lock()
        self._surface_gripper_service = surface_gripper_service

    def clear(self):
        """Drop every bound device and assembly record, keeping the state the stage stores.

        Called when the bridge stops and when a stage is opened or closed.
        """
        super().clear()
        self._assemblies = {}
        self._assembly_locks = {}

    def release_device(self, device):
        """Stop the velocity drive ``device`` may still be running."""
        device.stop_velocity_drive()

    async def restore_device(self, prim_path):
        """Create the articulation at ``prim_path`` and narrow it to the driven joints it stores.

        A gripper merged onto an arm is bound through the arm's articulation, as
        :meth:`create_articulation` does, so the arm is restored first (see
        :meth:`restore_devices`). Stored joints the articulation no longer has raise
        after it is registered, leaving it driving its own joints.
        """
        articulation = await self.create_articulation(prim_path, None)
        driven_joints = self.read_stored_value(prim_path, "driven_joints")
        if driven_joints:
            self.set_driven_joints(articulation["articulation_id"], list(driven_joints))

    async def restore_devices(self, prim_paths):
        """Restore the articulations of ``prim_paths``, arms before the grippers merged onto them.

        Then records every restored suction gripper that is bolted onto a restored arm as
        assembled with it, so ``assemble_robot`` of the two changes nothing. Called after
        the surface gripper registry has restored its grippers.

        Returns:
            How many articulations were restored.
        """
        import carb

        stage = self._stage()

        def is_merged_gripper(prim_path):
            prim = stage.GetPrimAtPath(prim_path)
            return bool(prim) and any(
                not arm_link.HasPrefix(prim.GetPath())
                for arm_link, _, _ in self._mount_joints(prim)
            )

        restored = await super().restore_devices(sorted(prim_paths, key=is_merged_gripper))

        for gripper_id, gripper_prim_path in self._surface_gripper_service.list_devices().items():
            try:
                merge = await self._find_arm_merged_into(gripper_prim_path)
            except HTTPException as exc:
                carb.log_warn(
                    f"[bridge] could not restore the assembly of {gripper_id}: {exc.detail}"
                )
                continue
            if merge is not None:
                self._assemblies[merge["arm_id"]] = {
                    "gripper_id": gripper_id,
                    "gripper_kind": "surface",
                    "arm_mount_link": merge["arm_link"].name,
                    "gripper_mount_link": merge["mounted_link"].pathString,
                    "fixed_joint": merge["fixed_joint"].pathString,
                }
        return restored

    async def create_articulation(
        self,
        prim_path,
        urdf_path,
        usd_path=None,
        mount_link=None,
        asset_info=None,
    ):
        """Register (and bind) the articulation at ``prim_path`` and return its info.

        One articulation per *requested* prim; PUTting the same prim again returns
        the same id (and rebinds). We key on the requested path, so a client that
        passes ``urdf_path``/``usd_path``/``asset_info`` defensively gets the same id
        whether the robot had to be loaded or was already in the stage. Ids are 1-based:
        ``articulation1``, ``articulation2``, ... The id is stored on the prim, so it
        survives saving and reopening the stage. The bind runs every time: a new client
        session may follow a timeline stop/replay, which invalidates the cached
        articulation handle.

        ``asset_info`` (``{"category", "manufacturer", "model"}``) names an asset store
        asset to load when no prim is at ``prim_path``: it is downloaded into the
        cache once, then imported (a URDF) or referenced (a USD). A robot arm from
        the asset store whose parent prim does not exist yet, such as
        ``/World/cr10_assembly/cr10``, is loaded into an assembly Xform at that parent
        targeting the robot, as Add Robot builds it, so tools and meshes loaded into
        the assembly move and delete with the robot. At most one of
        ``urdf_path``, ``usd_path`` and ``asset_info`` is given (see
        :meth:`_resolve_prim`).

        ``mount_link`` names the link that ``assemble_robot`` and ``mount_prim`` attach
        to when they are given none. It is stored on the prim as
        :data:`MOUNT_LINK_ATTRIBUTE`, replacing any stored before; without it, an
        asset store asset this request loads stores the asset store's
        ``simulation_mount_link``, when it has one, and any other prim is left as it is
        (see :meth:`resolve_arm_mount_link`). An asset store robot arm this request loads
        also stores its Synapse class name, in lowercase, as
        :data:`ROBOT_CLASS_NAME_ATTRIBUTE`, the class the Telekinesis Isaac Sim Server
        loads it as, and the asset store's ``default_tcp`` as
        :data:`ROBOT_DEFAULT_TCP_ATTRIBUTE`, the frame Add TCP attaches TCPs to.

        A gripper merged onto an arm -- by ``assemble_robot`` or the Add Tool window,
        in this session or one saved before -- has no articulation of its own; the
        merge is read from the stage. The gripper is bound to the arm's articulation,
        registering the arm first if needed (see :meth:`find_robot_for_prim`), and the
        pair is recorded as assembled, so a later ``assemble_robot`` of the two changes
        nothing. Any prim at or above the gripper's mount link can be given. A device
        drives its own joints, those at or under its prim, until narrowed: an arm
        never drives the joints of a gripper merged onto it. A prim holding both the
        arm and a gripper merged onto it, such as Add Robot's assembly Xform, is
        refused with 422. A create that fails registers nothing.

        Loading is refused with 422 when ``prim_path`` lies inside an articulation. A
        robot loaded inside a rigid body is fixed to the nearest such body and moves
        with it: its root joint welds the base link to the robot's own root prim, which
        has no rigid body, so PhysX joins it to the nearest rigid-body ancestor instead
        of the world. The weld sits in the robot's frame, so moving the robot in the
        editor moves it relative to that body.
        """
        # Normalize a trailing slash so "/World/ur10e" and "/World/ur10e/" register as
        # the same articulation (USD paths are case-sensitive, so case is left alone).
        prim_path = prim_path.rstrip("/") or "/"

        # Serialize concurrent creates of the SAME prim_path (two clients racing to
        # register the same robot could otherwise both see "not yet registered" and
        # each allocate their own id/device, with the second clobbering the first's
        # registry entry). setdefault is synchronous -- no await inside it -- so
        # concurrent callers for the same prim_path always land on the same Lock.
        lock = self._create_locks.setdefault(prim_path, asyncio.Lock())
        async with lock:
            resolved, prim_source, asset_store_entry = await self._resolve_prim(
                prim_path, urdf_path, usd_path, asset_info
            )
            if asset_store_entry is not None and mount_link is None:
                mount_link = asset_store_entry.get("simulation_mount_link")
            # Before the bind: pinning recomposes the prim, which a bound handle does not survive.
            self._pin_asset_physics_variant(resolved)

            merge = await self._find_arm_merged_into(resolved)

            articulation_id = self.allocate_device_id(prim_path)
            device = self._devices.get(articulation_id)
            if device is None:
                device = SingleArticulation(resolved, name=articulation_id)
            try:
                if merge is None:
                    await device.bind()
                else:
                    arm = self.get_device(merge["arm_id"])
                    await self._bind_assembly(arm, device, arm.joint_names, device.joint_names)
            except (RuntimeError, ValueError) as exc:
                # 422: the request was well-formed but the prim couldn't actually
                # be bound (semantic/runtime failure, not a bad input value).
                raise HTTPException(status_code=422, detail=str(exc)) from exc
            # Registered only once bound, so a failed create leaves nothing behind.
            self.register_device(prim_path, articulation_id, device)
            if merge is not None:
                self._assemblies[merge["arm_id"]] = {
                    "gripper_id": articulation_id,
                    "gripper_kind": "articulated",
                    "arm_mount_link": merge["arm_link"].name,
                    "gripper_mount_link": merge["mounted_link"].name,
                }
            from pxr import Sdf

            if mount_link is not None:
                self._stage().GetPrimAtPath(device.prim_path).CreateAttribute(
                    MOUNT_LINK_ATTRIBUTE, Sdf.ValueTypeNames.String
                ).Set(mount_link)
            if asset_store_entry is not None and asset_info["category"] == ROBOT_CATEGORY:
                # Synapse names a robot class after its asset store identifier without the
                # separators (universal_robots/ur10e -> UniversalRobotsUR10E), and the server
                # matches class names in any case.
                self._stage().GetPrimAtPath(device.prim_path).CreateAttribute(
                    ROBOT_CLASS_NAME_ATTRIBUTE, Sdf.ValueTypeNames.String
                ).Set(asset_store_entry["identifier"].replace("/", "").replace("_", ""))
                if asset_store_entry.get("default_tcp"):
                    self._stage().GetPrimAtPath(device.prim_path).CreateAttribute(
                        ROBOT_DEFAULT_TCP_ATTRIBUTE, Sdf.ValueTypeNames.String
                    ).Set(asset_store_entry["default_tcp"])
            await self.rebind_stale_devices()
            return {
                "articulation_id": articulation_id,
                "prim_path": resolved,
                "prim_source": prim_source,
                **device.info(),
            }

    def _pin_asset_physics_variant(self, prim_path):
        """Pin the ``Physics`` variant the asset at ``prim_path`` selects into the stage's
        edit-target layer, when Isaac Sim's SimReady variant switcher has overridden it.

        The switcher (``omni.physics.isaacsimready``) selects, on the session layer, the
        first ``Physics`` variant whose name contains the active simulator's (``physx``),
        whatever the asset selects. It re-applies that override whenever a property is
        added to the prim, as the bridge does when it stores a device's id or driven
        joints, and each re-application recomposes the asset: PhysX reads its links as
        deleted and invalidates the physics view every articulation reads through. The
        switcher leaves alone a prim whose edit-target layer selects a variant, so the
        asset's own selection is written there and the override removed. Prims the
        switcher has not overridden are left untouched, so a bound articulation is never
        recomposed for nothing. The pin is saved with the stage.

        Must run before the device is bound. Does nothing when the prim has no
        ``Physics`` variant set, the switcher holds no override for it, or the asset
        selects no ``Physics`` variant of its own.
        """
        stage = self._stage()
        prim = stage.GetPrimAtPath(prim_path)
        session_layer = stage.GetSessionLayer()
        session_spec = session_layer.GetPrimAtPath(prim.GetPath())
        if not session_spec or "Physics" not in session_spec.variantSelections:
            return
        asset_selection = next(
            (
                spec.variantSelections["Physics"]
                for spec in prim.GetPrimStack()
                if spec.layer != session_layer and "Physics" in spec.variantSelections
            ),
            None,
        )
        if asset_selection is None:
            return
        prim.GetVariantSets().GetVariantSet("Physics").SetVariantSelection(asset_selection)
        del session_spec.variantSelections["Physics"]

    async def rebind_stale_devices(self):
        """Rebind every device whose physics handle a timeline stop invalidated.

        Importing a robot and assembling a gripper both stop the timeline, and a
        stopped timeline kills the physics handle of every device bound before it.
        The flow that stopped the timeline gives a fresh handle only to its own
        device; the others would stay dead until their next client rebind, unable
        to be read or driven and warning on every frame in between. They are
        repaired here, in the same request that broke them, once that request has
        the timeline running again.

        Devices merged by an assembly share one handle, so each such pair is
        rebound through its shared articulation, the same way assembly established
        it. A device whose handle was released (see
        ``SingleArticulation.release_physics_handle``) is rebound too. A device that
        cannot be rebound (say its prim is gone from the stage) is logged and skipped
        rather than failing the request that merely revealed it. Concurrent calls run
        one after another, so no device is bound twice at once.
        """
        import carb

        async with self._rebind_lock:
            merged = {}  # device_id -> arm_id, for pairs sharing one merged handle
            for arm_id, record in self._assemblies.items():
                if record["gripper_id"] in self._devices:
                    merged[arm_id] = arm_id
                    merged[record["gripper_id"]] = arm_id

            repaired_assemblies = set()
            for device_id, device in list(self._devices.items()):
                if device.handles_initialized():
                    continue
                arm_id = merged.get(device_id)
                try:
                    if arm_id is None:
                        await device.bind()
                    elif arm_id not in repaired_assemblies:
                        repaired_assemblies.add(arm_id)
                        arm = self._devices[arm_id]
                        gripper = self._devices[self._assemblies[arm_id]["gripper_id"]]
                        await self._bind_assembly(
                            arm, gripper, arm.joint_names, gripper.joint_names
                        )
                except (RuntimeError, ValueError) as exc:
                    carb.log_warn(
                        f"[bridge] could not rebind {device_id} after the timeline stop "
                        f"that invalidated it: {exc}"
                    )

    async def rebind_devices_after_prims_removed(self):
        """Rebind the articulations a removal of prims from the stage left without a handle.

        Called after every change that removes prims, once the devices on them are
        unregistered. Isaac Sim does not support removing a physics prim -- a link or
        collider, as an assembled gripper has -- while the timeline plays: PhysX then
        invalidates the one physics view every articulation reads through, and Isaac Sim
        builds a new one only when the timeline starts. Every handle is then released,
        since the removal may have taken joints from any of them, and rebound; the bind
        restarts the timeline, which, as any stop does, puts the scene back as it was
        before the timeline was played. An arm whose merged gripper was removed was
        already released (see :meth:`delete_device`) and is rebound in the same pass.
        While the timeline is stopped nothing is rebound: the next bind of a released
        articulation, by its ``PUT /articulations``, builds it afresh.
        """
        from isaacsim.core.simulation_manager import SimulationManager

        physics_view = SimulationManager.get_physics_sim_view()
        if physics_view is None:
            return
        if not physics_view.is_valid:
            for device in self._devices.values():
                device.release_physics_handle()
        await self.rebind_stale_devices()

    def assembled_gripper_id(self, arm_id):
        """Return the id of the gripper assembled onto ``arm_id``, or ``None`` when it has none."""
        record = self._assemblies.get(arm_id)
        return None if record is None else record["gripper_id"]

    def second_gripper_message(self, arm_id, gripper_id):
        """Return why ``arm_id`` takes no second gripper while ``gripper_id`` is assembled on it."""
        prim_path = None
        if gripper_id in self._devices:
            prim_path = self._devices[gripper_id].prim_path
        else:
            surface_gripper = self._surface_gripper_service.find_device(gripper_id)
            if surface_gripper is not None:
                prim_path = surface_gripper.prim_path
        where = f" at {prim_path}" if prim_path else ""
        return (
            f"{arm_id} already has gripper {gripper_id}{where} attached, and a robot takes one "
            "gripper. Delete that gripper from the stage first."
        )

    def get_articulation(self, articulation_id):
        """Info for one registered articulation (id, prim, dof, state), or 404."""
        device = self.get_device(articulation_id)
        return {
            "articulation_id": articulation_id,
            "prim_path": device.prim_path,
            **device.info(),
        }

    def delete_device(self, device_id):
        """Unregister the articulation (counterpart to ``create_articulation``).

        Drops the registry binding so the id is no longer known, and the id and driven
        joints its prim stores; the USD prim itself is left in the stage. Any assembly
        the articulation took part in, as the arm or the gripper, is forgotten too. A
        gripper whose prim is gone from the stage took its joints from the arm it was
        merged onto, so that arm's handle is released, to be rebuilt by its next bind.

        Returns:
            ``{"deleted": device_id}``.

        Raises:
            HTTPException: 404 if the id was never registered.
        """
        device = self._devices.get(device_id)
        response = super().delete_device(device_id)
        gripper_prim_removed = not self._stage().GetPrimAtPath(device.prim_path)
        # So a later re-create + assemble of the same pair is not blocked by a stale record.
        for arm_id, record in list(self._assemblies.items()):
            if device_id in (arm_id, record["gripper_id"]):
                del self._assemblies[arm_id]
                if device_id == record["gripper_id"] and gripper_prim_removed:
                    # The handle the arm shared with the gripper still lists its joints.
                    self._devices[arm_id].release_physics_handle()
        self._assembly_locks.pop(device_id, None)
        return response

    # -- driving + introspection ------------------------------------------------

    async def move_j(
        self,
        articulation_id,
        positions,
        indices,
        asynchronous,
        position_stall_tolerance=None,
        position_stall_duration=0.25,
        joint_speeds=None,
        max_efforts=None,
    ):
        """Drive joint ``positions`` (radians) onto the device's chosen joints.

        ``indices`` may be None (drive the device's current driven subset).
        Blocking unless ``asynchronous`` is true. See
        :meth:`..core.articulation.SingleArticulation.move_j`.
        """
        try:
            return await self.get_device(articulation_id).move_j(
                positions,
                indices,
                asynchronous,
                position_stall_tolerance,
                position_stall_duration,
                joint_speeds,
                max_efforts,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    async def set_j(self, articulation_id, positions, indices):
        """Teleport the device's chosen joints directly to ``positions`` (radians).

        ``indices`` may be None (teleport the device's current driven subset). The
        move is immediate. See
        :meth:`..core.articulation.SingleArticulation.set_j`.
        """
        try:
            return await self.get_device(articulation_id).set_j(positions, indices)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    def stream_joint_positions(self, articulation_id, positions, indices):
        """Retarget the device's chosen joints' drive for a high-rate stream. See
        :meth:`..core.articulation.SingleArticulation.stream_joint_positions`.

        Deliberately does NOT translate ValueError to HTTPException -- the
        WebSocket route catches ValueError itself, per-frame, to skip a bad
        frame and keep the stream open rather than closing the whole connection.
        """
        self.get_device(articulation_id).stream_joint_positions(positions, indices)

    def set_joint_velocities(self, articulation_id, velocities, indices):
        """Drive joint ``velocities`` (rad/s) onto the device's chosen joints.

        Fire-and-forget (velocity drive holds until the next command). ``indices``
        may be None (drive the device's current driven subset). See
        :meth:`..core.articulation.SingleArticulation.set_joint_velocities`.
        """
        try:
            return self.get_device(articulation_id).set_joint_velocities(velocities, indices)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    def get_joints_state(self, articulation_id):
        """Current joint positions / velocities / efforts of the driven subset."""
        return self.get_device(articulation_id).get_joints_state()

    def get_articulation_state(self, articulation_id):
        """Every per-frame quantity of one articulation in a single snapshot, or
        ``None`` when its handle is not currently readable. See
        :meth:`..core.articulation.SingleArticulation.get_articulation_state`.
        """
        return self.get_device(articulation_id).get_articulation_state()

    def get_dof_limits(self, articulation_id):
        """``[lower, upper]`` radian limits per driven joint (``get_joints_state`` order)."""
        return {"limits": self.get_device(articulation_id).get_dof_limits()}

    def set_driven_joints(self, articulation_id, joint_names):
        """Narrow the device's driven joints to ``joint_names``; return its new info.

        The joints are stored on the prim, so the articulation drives the same joints
        when a saved stage is reopened.
        """
        from pxr import Sdf

        device = self.get_device(articulation_id)
        try:
            device.set_driven_joints(joint_names)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        self.write_stored_value(
            device.prim_path, "driven_joints", Sdf.ValueTypeNames.TokenArray, device.joint_names
        )
        return {
            "articulation_id": articulation_id,
            "prim_path": device.prim_path,
            **device.info(),
        }

    # -- extended introspection / physics tuning ---------------------------

    def get_handles_initialized(self, articulation_id):
        """Whether the device's handle is currently valid, without a re-bind."""
        return {"handles_initialized": self.get_device(articulation_id).handles_initialized()}

    def get_num_bodies(self, articulation_id):
        """Number of rigid-body links in the underlying articulation."""
        return {"num_bodies": self.get_device(articulation_id).num_bodies()}

    def get_dof_properties(self, articulation_id):
        """Per-driven-joint drive properties (limits, drive mode, gains)."""
        return {"dof_properties": self.get_device(articulation_id).dof_properties()}

    def set_dof_gains(self, articulation_id, stiffness, damping, max_effort, indices):
        """Set the position drive's stiffness / damping / effort ceiling; return the
        driven joints' resulting drive properties."""
        device = self.get_device(articulation_id)
        try:
            return device.set_dof_gains(
                stiffness=stiffness,
                damping=damping,
                max_effort=max_effort,
                indices=indices,
            )
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    def get_dof_index(self, articulation_id, joint_name):
        """DOF index of ``joint_name`` within the device's driven subset."""
        device = self.get_device(articulation_id)
        try:
            index = device.dof_index(joint_name)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"name": joint_name, "index": index}

    def get_applied_joint_efforts(self, articulation_id):
        """Efforts last commanded via ``set_joint_efforts`` on the driven joints."""
        return {"joint_efforts": self.get_device(articulation_id).get_applied_joint_efforts()}

    def get_measured_joint_forces(self, articulation_id):
        """Measured 6-axis joint reaction force/torque per driven joint."""
        return {"joint_forces": self.get_device(articulation_id).get_measured_joint_forces()}

    def get_joints_default_state(self, articulation_id):
        """Stored joint-space home pose for the driven joints."""
        return self.get_device(articulation_id).get_joints_default_state()

    def set_joints_default_state(
        self, articulation_id, joint_positions, joint_velocities, joint_efforts
    ):
        """Set the driven joints' stored home pose (applied on the next reset)."""
        device = self.get_device(articulation_id)
        try:
            device.set_joints_default_state(joint_positions, joint_velocities, joint_efforts)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return device.get_joints_default_state()

    def get_applied_action(self, articulation_id):
        """Last ``ArticulationAction`` PhysX actually received for this articulation."""
        return self.get_device(articulation_id).get_applied_action()

    def set_joint_efforts(self, articulation_id, efforts, indices):
        """Command raw torque/force directly on the chosen joints (bypasses the drive)."""
        device = self.get_device(articulation_id)
        try:
            return device.set_joint_efforts(efforts, indices)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

    def enable_gravity(self, articulation_id):
        """Enable gravity for the whole articulation (body-level, not per-joint)."""
        self.get_device(articulation_id).enable_gravity()
        return {"gravity_enabled": True}

    def disable_gravity(self, articulation_id):
        """Disable gravity for the whole articulation (body-level, not per-joint)."""
        self.get_device(articulation_id).disable_gravity()
        return {"gravity_enabled": False}

    def get_world_velocity(self, articulation_id):
        """Root link's full 6-DOF world-space velocity."""
        return {"velocity": self.get_device(articulation_id).get_world_velocity()}

    def set_world_velocity(self, articulation_id, velocity):
        """Set the root link's full 6-DOF world-space velocity."""
        device = self.get_device(articulation_id)
        try:
            device.set_world_velocity(velocity)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"velocity": device.get_world_velocity()}

    def get_linear_velocity(self, articulation_id):
        """Root link's linear (translational) velocity."""
        return {"velocity": self.get_device(articulation_id).get_linear_velocity()}

    def set_linear_velocity(self, articulation_id, velocity):
        """Set the root link's linear velocity only."""
        device = self.get_device(articulation_id)
        try:
            device.set_linear_velocity(velocity)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"velocity": device.get_linear_velocity()}

    def get_angular_velocity(self, articulation_id):
        """Root link's angular (rotational) velocity."""
        return {"velocity": self.get_device(articulation_id).get_angular_velocity()}

    def set_angular_velocity(self, articulation_id, velocity):
        """Set the root link's angular velocity only."""
        device = self.get_device(articulation_id)
        try:
            device.set_angular_velocity(velocity)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"velocity": device.get_angular_velocity()}

    def get_solver_position_iteration_count(self, articulation_id):
        """PhysX position-solver iteration count."""
        return {"count": self.get_device(articulation_id).get_solver_position_iteration_count()}

    def set_solver_position_iteration_count(self, articulation_id, count):
        """Set the PhysX position-solver iteration count."""
        device = self.get_device(articulation_id)
        try:
            device.set_solver_position_iteration_count(count)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"count": device.get_solver_position_iteration_count()}

    def get_solver_velocity_iteration_count(self, articulation_id):
        """PhysX velocity-solver iteration count."""
        return {"count": self.get_device(articulation_id).get_solver_velocity_iteration_count()}

    def set_solver_velocity_iteration_count(self, articulation_id, count):
        """Set the PhysX velocity-solver iteration count."""
        device = self.get_device(articulation_id)
        try:
            device.set_solver_velocity_iteration_count(count)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"count": device.get_solver_velocity_iteration_count()}

    def get_stabilization_threshold(self, articulation_id):
        """Mass-normalized kinetic energy below which PhysX may stabilize this articulation."""
        return {"threshold": self.get_device(articulation_id).get_stabilization_threshold()}

    def set_stabilization_threshold(self, articulation_id, threshold):
        """Set the stabilization threshold."""
        device = self.get_device(articulation_id)
        try:
            device.set_stabilization_threshold(threshold)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"threshold": device.get_stabilization_threshold()}

    def get_enabled_self_collisions(self, articulation_id):
        """Whether this articulation's own links can collide with each other."""
        return {"enabled": self.get_device(articulation_id).get_enabled_self_collisions()}

    def set_enabled_self_collisions(self, articulation_id, enabled):
        """Enable/disable self-collision between this articulation's own links."""
        device = self.get_device(articulation_id)
        device.set_enabled_self_collisions(enabled)
        return {"enabled": device.get_enabled_self_collisions()}

    def get_sleep_threshold(self, articulation_id):
        """Velocity threshold below which PhysX lets this articulation sleep."""
        return {"threshold": self.get_device(articulation_id).get_sleep_threshold()}

    def set_sleep_threshold(self, articulation_id, threshold):
        """Set the sleep threshold."""
        device = self.get_device(articulation_id)
        try:
            device.set_sleep_threshold(threshold)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        return {"threshold": device.get_sleep_threshold()}

    def get_driver_joint(self, articulation_id):
        """Return the driver name, DOF index, maximum speed and effort.

        A USD/PhysX schema walk (mimic vs DriveAPI) the client cannot do itself.
        The index is into the device's current ``dof_names`` (so it is valid both
        standalone and after assembly).
        Speed is rad/s or m/s; effort is Nm or N. The speed is the one PhysX
        enforces, unless a recorded URDF speed is lower: solver velocity limits
        can be lifted for mimic joints, while a solver limit below the URDF's,
        such as a gripper's firmware speed, is the fastest the joint can move.
        """
        device = self.get_device(articulation_id)
        try:
            name = find_driver_joint(self._stage(), device.prim_path, device.dof_names)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        index = device.dof_names.index(name)
        properties = device.dof_properties()[index]
        prim = joint_prims(self._stage(), device.prim_path)[name]
        max_velocity = properties["max_velocity"]
        urdf_velocity = prim.GetAttribute("urdf:limit:velocity").Get()
        if urdf_velocity is not None:
            max_velocity = min(urdf_velocity, max_velocity)
        return {
            "name": name,
            "index": index,
            "max_velocity": max_velocity,
            "max_effort": properties["max_effort"],
        }

    async def assemble_robot(
        self,
        arm_id,
        gripper_id,
        arm_mount_link,
        gripper_mount_link,
        offset,
        mask_collisions,
    ):
        """Assemble a gripper onto the arm, whichever kind of gripper it is.

        The path articulation is the arm; ``gripper_id`` names the gripper and
        decides how it is attached. An id from PUT /articulations is an articulated
        gripper and is *merged* into the arm, so the two share one articulation
        afterwards. An id from PUT /surface_grippers is a suction gripper and is
        *bolted on*, staying a device of its own with its own close/open routes.
        The two id spaces do not overlap, so the caller passes one field either way.
        An arm takes one gripper: while one is assembled on it, assembling another
        raises 409 (delete the first from the stage, which forgets its assembly).

        Assembly mutates USD and is not idempotent: running it twice on the same
        pair would build a second fixed joint (and, for an articulated gripper,
        re-root an already-merged tree). So each completed assembly is recorded
        (``self._assemblies``); a repeat call for the same arm+gripper is a no-op
        that just returns the existing info with ``already_assembled=True``. The
        record is cleared with the registry when the stage changes, and rebuilt from
        the stage when a saved stage with the assembled pair is reopened.

        An articulated gripper's colliders that have no physics material of their own
        get friction 1.0 with ``max`` combine, so gripped objects do not slide at the
        PhysX default friction.

        ``mask_collisions`` only applies to a suction gripper (see
        :class:`..comm.models.AssembleRobotRequest`). ``arm_mount_link`` ``None`` means
        the arm's stored mount link (see :meth:`create_articulation`).
        """
        import carb

        # Serialize concurrent assembles of the SAME arm (two requests racing past
        # the already-assembled check below could otherwise both proceed and each
        # build a fixed joint / re-root the tree -- assembly is not idempotent at
        # the USD level, only this guard makes repeat calls safe).
        lock = self._assembly_locks.setdefault(arm_id, asyncio.Lock())
        async with lock:
            arm_mount_link = self.resolve_arm_mount_link(arm_id, arm_mount_link)
            surface_gripper = self._surface_gripper_service.find_device(gripper_id)
            if surface_gripper is None and gripper_id not in self._devices:
                raise HTTPException(
                    status_code=404,
                    detail=(
                        f"no gripper registered with id '{gripper_id}': it is neither an "
                        "articulation (PUT /articulations) nor a surface gripper "
                        "(PUT /surface_grippers)"
                    ),
                )

            existing = self._assemblies.get(arm_id)
            if existing is not None and existing["gripper_id"] == gripper_id:
                carb.log_info(
                    f"[bridge] {arm_id} + {gripper_id} already assembled; skipping re-assembly."
                )
                return self._assembly_info(arm_id, existing, already_assembled=True)
            if existing is not None:
                # One gripper per arm: assembling a second one would replace the record of
                # the first, whose device could then never be rebound and would fail on
                # every frame.
                raise HTTPException(
                    status_code=409,
                    detail=self.second_gripper_message(arm_id, existing["gripper_id"]),
                )

            if surface_gripper is not None:
                record = await self._attach_surface_gripper(
                    arm_id,
                    gripper_id,
                    surface_gripper,
                    arm_mount_link,
                    gripper_mount_link,
                    offset,
                    mask_collisions,
                )
            else:
                record = await self._merge_articulated_gripper(
                    arm_id, gripper_id, arm_mount_link, gripper_mount_link, offset
                )
            self._assemblies[arm_id] = record
            await self.rebind_stale_devices()
            return self._assembly_info(arm_id, record, already_assembled=False)

    async def mount_prim(self, arm_id, prim_path, arm_mount_link, offset, mask_collisions):
        """Fix any prim to the arm's mount link with a fixed joint, so it moves with the arm.

        For a prim that is not a gripper, such as a camera; see
        :func:`..core.robot_assembler.mount_prim`. The prim is placed at ``offset``
        in the mount link's frame, and the arm's DOF are unchanged. Mounting the same
        prim again replaces its earlier joint, so nothing is recorded.

        Mounting stops the timeline, which invalidates every bound articulation
        handle, so the timeline is played again and those are re-bound -- the arm,
        and a gripper merged into it, included. ``arm_mount_link`` ``None`` means the
        arm's stored mount link (see :meth:`create_articulation`).
        """
        import omni.kit.app
        import omni.timeline

        lock = self._assembly_locks.setdefault(arm_id, asyncio.Lock())
        async with lock:
            arm = self.get_device(arm_id)  # 404 early if the arm itself is unknown
            arm_mount_link = self.resolve_arm_mount_link(arm_id, arm_mount_link)
            try:
                fixed_joint = await mount_prim(
                    self._stage(),
                    arm.prim_path,
                    arm_mount_link,
                    prim_path,
                    offset,
                    mask_collisions=mask_collisions,
                )
            except RuntimeError as exc:
                raise HTTPException(status_code=422, detail=str(exc)) from exc

            omni.timeline.get_timeline_interface().play()
            app = omni.kit.app.get_app()
            await app.next_update_async()
            await app.next_update_async()
            await self.rebind_stale_devices()
            return {
                "prim_path": prim_path,
                "arm_mount_link": arm_mount_link,
                "fixed_joint": fixed_joint,
            }

    def set_tcp(self, arm_id, arm_mount_link, tcp_name, offset):
        """Place the arm's TCP marker, named ``tcp_name``, at ``offset`` in its mount link's frame.

        See :func:`..core.robot_assembler.place_tcp`. The marker carries no physics, so
        the timeline keeps playing and no articulation handle is invalidated.
        """
        arm = self.get_device(arm_id)  # 404 early if the arm itself is unknown
        try:
            prim_path = place_tcp(self._stage(), arm.prim_path, arm_mount_link, tcp_name, offset)
        except RuntimeError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        return {"prim_path": prim_path, "arm_mount_link": arm_mount_link}

    async def _merge_articulated_gripper(
        self, arm_id, gripper_id, arm_mount_link, gripper_mount_link, offset
    ):
        """Merge an articulated gripper into the arm so both share one articulation.

        Each device's joint identities are captured by NAME *before* assembly (paths
        and raw indices may not survive the topology change); the two prims are
        assembled with ``RobotAssembler``, the single merged articulation is bound,
        and that same handle is handed to both devices -- each re-resolving its own
        joints by name. After this the unchanged ``move_j`` route drives the shared
        rig.

        The gripper's driven joints are whatever the client already narrowed them to
        (its driver joint); if the client never narrowed them, the driver is
        discovered here so a single actuated joint is folded in, not every mimic. They
        are stored on the gripper's prim, so a reopened stage restores the narrowing.

        ``gripper_mount_link`` may be None: the gripper must be joined at its *base*
        link (the articulation's root), so it is auto-discovered via
        ``get_articulation_base_link_name`` rather than trusting a guessed name -- a
        non-root mount silently corrupts the merge (gripper joints never fold in).
        """
        from pxr import Sdf

        arm = self.get_device(arm_id)
        gripper = self.get_device(gripper_id)
        stage = self._stage()

        arm_names = list(arm.dof_names)
        if gripper.joint_names:
            gripper_driven = list(gripper.dof_names)
        else:
            try:
                gripper_driven = [find_driver_joint(stage, gripper.prim_path, gripper.dof_names)]
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
        if gripper_mount_link is None:
            gripper_mount_link = gripper.base_link_name()

        arm_leaf = arm.prim_path.rstrip("/").rsplit("/", 1)[-1]
        await assemble_tool(
            stage,
            arm.prim_path,
            arm_mount_link,
            gripper.prim_path,
            gripper_mount_link,
            offset,
            namespace="Tool",
            variant=f"{arm_leaf}_with_tool",
        )
        bind_gripping_friction(stage, gripper.prim_path)

        await self._bind_assembly(arm, gripper, arm_names, gripper_driven)
        self.write_stored_value(
            gripper.prim_path, "driven_joints", Sdf.ValueTypeNames.TokenArray, gripper_driven
        )

        return {
            "gripper_id": gripper_id,
            "gripper_kind": "articulated",
            "arm_mount_link": arm_mount_link,
            "gripper_mount_link": gripper_mount_link,  # resolved (auto-discovered if omitted)
        }

    async def _attach_surface_gripper(
        self,
        arm_id,
        gripper_id,
        gripper,
        arm_mount_link,
        gripper_mount_link,
        offset,
        mask_collisions,
    ):
        """Bolt a suction gripper onto the arm's mount link with a fixed joint.

        Nothing is merged: a suction gripper has no joints to fold into the arm's
        articulation, so it keeps its own id and its own close/open routes and the
        arm's DOF are unchanged. What assembly does instead is place the gripper at
        the flange, join the two with a fixed joint that makes the gripper's body a
        link of the arm's articulation without adding a DOF, and re-park the
        gripper's attachment points onto the arm's mount link so they can grip (see
        :func:`..core.robot_assembler.attach_surface_gripper`).

        ``gripper_mount_link`` may be None, meaning the registered gripper prim
        itself -- unlike the articulated path, there is no articulation root to
        auto-discover. Whichever prim it resolves to has to be the gripper's rigid
        body: a fixed joint needs one, and mounting the arm to a mesh or a frame
        inside the gripper would join it to a part of the gripper rather than to the
        gripper.

        Stopping the timeline to edit USD invalidates the arm's articulation handle
        and the gripper's component, so both are re-bound afterwards -- without that
        the next ``move_j`` on the arm fails and the gripper cannot be actuated.
        """
        arm = self.get_device(arm_id)
        stage = self._stage()

        try:
            gripper_mount_path = gripper.mount_body_path(gripper_mount_link)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc

        arm_names = list(arm.dof_names)
        arm_leaf = arm.prim_path.rstrip("/").rsplit("/", 1)[-1]
        try:
            fixed_joint = await attach_surface_gripper(
                stage,
                arm.prim_path,
                arm_mount_link,
                gripper.prim_path,
                gripper_mount_path,
                gripper.attachment_point_paths,
                offset,
                mask_collisions=mask_collisions,
            )
        except RuntimeError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc

        # The arm's own handle, re-bound against the post-assembly stage. Its driven
        # joints are unchanged (the gripper contributes none), but the handle itself
        # did not survive the stop/play, so it is re-adopted rather than re-created.
        shared = await bind_shared_articulation(arm.prim_path, name=f"{arm_leaf}_with_tool")
        arm.adopt_shared_articulation(shared, arm_names)
        try:
            await gripper.bind()
        except RuntimeError as exc:
            raise HTTPException(status_code=422, detail=str(exc)) from exc

        return {
            "gripper_id": gripper_id,
            "gripper_kind": "surface",
            "arm_mount_link": arm_mount_link,
            "gripper_mount_link": gripper_mount_path,  # resolved (the gripper prim if omitted)
            "fixed_joint": fixed_joint,
        }

    def _assembly_info(self, arm_id, record, already_assembled):
        """Build the assembled-rig response from an assembly ``record``.

        Used both right after an assembly and for a repeat (no-op) call, so the wire
        shape is identical either way. Reads live ``info()`` so the state is current.
        ``num_dof`` / ``dof_names`` describe the arm's articulation -- which for an
        articulated gripper is the merged rig and for a suction gripper is just the
        arm, since a suction gripper adds no DOF. ``gripper_kind`` says which
        happened, and the ``gripper`` block carries whichever device's info.
        """
        arm = self.get_device(arm_id)
        gripper_id = record["gripper_id"]
        shared = arm.shared_info()
        if record["gripper_kind"] == "surface":
            device = self._surface_gripper_service.get_device(gripper_id)
            gripper_info = {"surface_gripper_id": gripper_id, **device.info()}
        else:
            gripper_info = {
                "articulation_id": gripper_id,
                **self.get_device(gripper_id).info(),
            }
        return {
            "articulation": arm.prim_path,
            "num_dof": shared["num_dof"],
            "dof_names": shared["dof_names"],
            "gripper_kind": record["gripper_kind"],
            "arm_mount_link": record["arm_mount_link"],
            "gripper_mount_link": record["gripper_mount_link"],  # resolved
            "fixed_joint": record.get("fixed_joint"),
            "already_assembled": already_assembled,
            "robot": {"articulation_id": arm_id, **arm.info()},
            "gripper": gripper_info,
        }

    def forget_assembly(self, gripper_id):
        """Drop any assembly record naming ``gripper_id``, so the pair can be re-assembled.

        Called by the surface gripper registry when one of its grippers is deleted;
        the articulated case is handled inline by :meth:`delete_device`. Without
        it, re-creating and re-assembling the same gripper would be refused as
        already assembled and would silently skip the actual assembly.
        """
        for arm_id, record in list(self._assemblies.items()):
            if record["gripper_id"] == gripper_id:
                del self._assemblies[arm_id]

    async def find_robot_for_prim(self, prim_path):
        """Return the id of the articulation ``prim_path`` is part of, or ``None``.

        The prim and its ancestors are checked nearest first. A registered
        articulation at one of them is the answer, except a gripper assembled onto an
        arm, which counts as part of that arm, so the arm's id is returned. A robot's
        assembly Xform (one carrying :data:`ASSEMBLY_ROBOT_RELATIONSHIP`) stands for
        the robot it targets, so the assembly and anything else in it count as part of
        that robot. An unregistered prim carrying :data:`MOUNT_LINK_ATTRIBUTE`, such as
        an articulation of a stage saved before the bridge stored device ids, is
        registered first.
        """
        from pxr import Sdf

        arm_by_gripper = {
            record["gripper_id"]: arm_id for arm_id, record in self._assemblies.items()
        }
        stage = self._stage()
        # GetAncestorsRange ends even for a relative path, whose parents never run out.
        for ancestor_path in Sdf.Path(prim_path).GetAncestorsRange():
            candidate_path = ancestor_path
            candidate = stage.GetPrimAtPath(candidate_path)
            assembly_robot = (
                candidate.GetRelationship(ASSEMBLY_ROBOT_RELATIONSHIP) if candidate else None
            )
            if assembly_robot and assembly_robot.GetTargets():
                candidate_path = assembly_robot.GetTargets()[0]
                candidate = stage.GetPrimAtPath(candidate_path)
            articulation_id = self._id_by_prim.get(candidate_path.pathString)
            if articulation_id is not None:
                return arm_by_gripper.get(articulation_id, articulation_id)
            if candidate and candidate.HasAttribute(MOUNT_LINK_ATTRIBUTE):
                articulation = await self.create_articulation(candidate_path.pathString, None)
                return articulation["articulation_id"]
        return None

    def find_tool_on_robot(self, robot_id) -> str | None:
        """Return the prim path of the tool assembled onto robot ``robot_id``, or ``None``.

        The tool is the gripper or welding gun that Add Tool or ``assemble_robot`` assembled
        onto the robot, in this session or one saved before.
        """
        record = self._assemblies.get(robot_id)
        if record is None:
            return None
        tool_registry = (
            self._surface_gripper_service if record["gripper_kind"] == "surface" else self
        )
        return tool_registry.get_device(record["gripper_id"]).prim_path

    def find_tool_base_on_robot(self, robot_id) -> str | None:
        """Return the prim path of the base of the tool assembled onto robot ``robot_id``, or
        ``None`` when it carries no tool.

        The base is the tool's body fixed to the robot's mount link: an articulated tool's base
        link, or a suction gripper's mounted rigid body.
        """
        record = self._assemblies.get(robot_id)
        if record is None:
            return None
        if record["gripper_kind"] == "surface":
            return record["gripper_mount_link"]
        return find_prim_by_name(
            self._stage(), self.find_tool_on_robot(robot_id), record["gripper_mount_link"]
        )

    def resolve_arm_mount_link(self, arm_id, arm_mount_link=None):
        """Return ``arm_mount_link``, or the arm's stored mount link when it is ``None``.

        The stored mount link is the one ``create_articulation`` was given (see
        :data:`MOUNT_LINK_ATTRIBUTE`); no link is guessed when none was.

        Raises:
            HTTPException: 404 if ``arm_id`` is unknown; 422 if no ``arm_mount_link`` is
                given and the arm prim stores none.
        """
        arm = self.get_device(arm_id)
        if arm_mount_link is not None:
            return arm_mount_link
        attribute = self._stage().GetPrimAtPath(arm.prim_path).GetAttribute(MOUNT_LINK_ATTRIBUTE)
        stored_mount_link = attribute.Get() if attribute else None
        if not stored_mount_link:
            raise HTTPException(
                status_code=422,
                detail=(
                    f"no arm_mount_link given and '{arm.prim_path}' stores none in "
                    f"'{MOUNT_LINK_ATTRIBUTE}'; pass arm_mount_link, or register the arm "
                    "with a mount_link"
                ),
            )
        return stored_mount_link

    # -- internals ----------------------------------------------------------

    async def _find_arm_merged_into(self, prim_path):
        """Return the merge of a gripper at ``prim_path`` onto an arm, read from the stage.

        ``RobotAssembler`` merges a gripper by removing its articulation root and
        fixing its mount link to the arm's with a joint named ``MOUNT_JOINT_NAME``
        under the gripper; a suction gripper is bolted on with the same joint. A prim
        holding such a joint whose arm end lies outside it is part of that gripper.
        Returns ``{"arm_id", "arm_link", "mounted_link", "fixed_joint"}``, the last
        three as ``Sdf.Path``, the arm registered if it was not (see
        :meth:`find_robot_for_prim`), or ``None`` when the prim is part of no gripper
        mounted onto an arm.

        Raises:
            HTTPException: 422 if the prim holds an arm together with a gripper
                merged onto it, as Add Robot's assembly Xform does; or if the arm is
                no registered robot and stores no mount link to be registered by.
        """
        from pxr import Usd, UsdPhysics

        stage = self._stage()
        prim = stage.GetPrimAtPath(prim_path)
        for arm_link, mounted_link, fixed_joint in self._mount_joints(prim):
            if not arm_link.HasPrefix(prim.GetPath()):
                arm_id = await self.find_robot_for_prim(arm_link.pathString)
                if arm_id is None:
                    raise HTTPException(
                        status_code=422,
                        detail=(
                            f"'{prim_path}' is merged onto '{arm_link}', which is part "
                            "of no registered robot; register the robot first"
                        ),
                    )
                return {
                    "arm_id": arm_id,
                    "arm_link": arm_link,
                    "mounted_link": mounted_link,
                    "fixed_joint": fixed_joint,
                }
            # The prim holds both ends. The mounted asset is the largest prim holding
            # the mounted link but not the arm's; one with moving joints is a merged
            # gripper, whose joints would otherwise count as the arm's own. A mesh or
            # camera mounted with mount_prim moves nothing, and is left alone.
            mounted_asset = mounted_link
            while not arm_link.HasPrefix(mounted_asset.GetParentPath()):
                mounted_asset = mounted_asset.GetParentPath()
            if any(
                descendant.IsA(UsdPhysics.Joint) and not descendant.IsA(UsdPhysics.FixedJoint)
                for descendant in Usd.PrimRange(stage.GetPrimAtPath(mounted_asset))
            ):
                raise HTTPException(
                    status_code=422,
                    detail=(
                        f"'{prim_path}' holds the robot at '{arm_link}' and the gripper "
                        f"'{mounted_asset}' merged onto it; register each by its own prim"
                    ),
                )
        return None

    @staticmethod
    def _mount_joints(prim):
        """Yield ``(arm_link, mounted_link, fixed_joint)`` per mount joint at or under ``prim``.

        A mount joint is a fixed joint named ``MOUNT_JOINT_NAME`` that assembly or
        ``mount_prim`` authors under the mounted prim: its ``body0`` is the arm's mount
        link and its ``body1`` the mounted body. All three are ``Sdf.Path``.
        """
        from pxr import Usd, UsdPhysics

        for candidate in Usd.PrimRange(prim):
            if candidate.GetName().startswith(MOUNT_JOINT_NAME):
                joint = UsdPhysics.Joint(candidate)
                yield (
                    joint.GetBody0Rel().GetTargets()[0],
                    joint.GetBody1Rel().GetTargets()[0],
                    candidate.GetPath(),
                )

    @staticmethod
    async def _bind_assembly(arm, gripper, arm_joint_names, gripper_joint_names):
        """Bind the arm's articulation, which a merged gripper is part of, and hand it to both.

        Each device then drives the joints named for it, or its own joints for
        ``None`` (see ``SingleArticulation.adopt_shared_articulation``). Plays the
        timeline.

        Raises:
            RuntimeError: If the merged articulation does not become valid.
            ValueError: If a device would drive no joint, or is given a joint the
                articulation does not have.
        """
        arm_leaf = arm.prim_path.rstrip("/").rsplit("/", 1)[-1]
        shared = await bind_shared_articulation(arm.prim_path, name=f"{arm_leaf}_with_tool")
        arm.adopt_shared_articulation(shared, arm_joint_names)
        gripper.adopt_shared_articulation(shared, gripper_joint_names)

    @staticmethod
    def _stage():
        """The open USD stage, or 409. Mirrors :meth:`..services.stage.StageService.stage`."""
        import omni.usd

        stage = omni.usd.get_context().get_stage()
        if stage is None:
            raise HTTPException(status_code=409, detail="no USD stage is open")
        return stage

    async def _resolve_prim(self, requested_prim_path, urdf_path, usd_path, asset_info):
        """Use the prim if it's already in the stage, else load it there from a file.

        The file is ``urdf_path``, ``usd_path``, or the main file of the asset store
        asset ``asset_info``, which is downloaded only when the prim is missing.

        Returns ``(resolved_path, prim_source, asset_store_entry)``. ``prim_source``
        reports which of the three actually happened -- ``"isaac_usd"`` if the prim
        was already in the stage (any ``urdf_path``/``usd_path``/``asset_info`` given
        had no effect), ``"imported_urdf"`` if it was imported from a URDF file just
        now, or ``"referenced_usd"`` if a USD asset was referenced onto it just now.
        Without this, a client that passes a source defensively (load if missing,
        reuse if not) has no way to tell which one actually happened.
        ``asset_store_entry`` is the entry :meth:`AssetLibraryService.fetch_asset`
        returned when ``asset_info`` was loaded, else ``None``.

        An asset store robot arm loaded into a parent that does not exist yet gets that
        parent as its assembly, as Add Robot builds it: an Xform defined before the
        load (so parking moves only the robot), targeting the robot through
        :data:`ASSEMBLY_ROBOT_RELATIONSHIP`, and removed again if the load fails.

        Raises:
            HTTPException: 400 if more than one source is given, or none while the
                prim is missing; 404/502 from the asset store download; 422 if loading
                fails.
        """
        import omni.usd
        from pxr import Sdf, UsdGeom

        if sum(1 for source in (urdf_path, usd_path, asset_info) if source) > 1:
            raise HTTPException(
                status_code=400,
                detail="give only one of urdf_path, usd_path or asset_info",
            )

        stage = omni.usd.get_context().get_stage()
        existing = stage.GetPrimAtPath(requested_prim_path)
        if existing and existing.IsValid():
            if asset_info and asset_info["category"] == ROBOT_CATEGORY:
                # Without this, a client for one robot would drive another robot's joints
                # with its own kinematics. Named as create_articulation stores it.
                stored_class_name = existing.GetAttribute(ROBOT_CLASS_NAME_ATTRIBUTE).Get()
                requested_class_name = f"{asset_info['manufacturer']}{asset_info['model']}".replace(
                    "_", ""
                )
                if stored_class_name and stored_class_name.lower() != requested_class_name.lower():
                    raise HTTPException(
                        status_code=422,
                        detail=(
                            f"'{requested_prim_path}' holds a {stored_class_name} robot, not the "
                            f"requested {asset_info['manufacturer']}/{asset_info['model']}"
                        ),
                    )
            return requested_prim_path, "isaac_usd", None
        if not (urdf_path or usd_path or asset_info):
            raise HTTPException(
                status_code=400,
                detail=(
                    f"'{requested_prim_path}' is not in the stage and no urdf_path, usd_path "
                    "or asset_info was given to load it"
                ),
            )
        asset_store_entry = None
        if asset_info:
            asset_store_entry = await self._asset_library_service.fetch_asset(
                asset_info["category"], asset_info["manufacturer"], asset_info["model"]
            )
            if pathlib.Path(asset_store_entry["local_path"]).suffix.lower() == ".urdf":
                urdf_path = asset_store_entry["local_path"]
            else:
                usd_path = asset_store_entry["local_path"]
        assembly_path = Sdf.Path(requested_prim_path).GetParentPath()
        builds_assembly = (
            asset_info is not None
            and asset_info["category"] == ROBOT_CATEGORY
            and not stage.GetPrimAtPath(assembly_path)
        )
        if builds_assembly:
            UsdGeom.Xform.Define(stage, assembly_path)
        try:
            if urdf_path:
                resolved = await import_urdf_at(stage, urdf_path, requested_prim_path)
                prim_source = "imported_urdf"
            else:
                resolved = await reference_usd_at(stage, usd_path, requested_prim_path)
                prim_source = "referenced_usd"
        except RuntimeError as exc:
            if builds_assembly and not stage.GetPrimAtPath(assembly_path).GetChildren():
                stage.RemovePrim(assembly_path)
            # 422: well-formed request, but loading the file itself failed.
            raise HTTPException(status_code=422, detail=str(exc)) from exc
        if builds_assembly:
            stage.GetPrimAtPath(assembly_path).CreateRelationship(
                ASSEMBLY_ROBOT_RELATIONSHIP
            ).SetTargets([resolved])
        return resolved, prim_source, asset_store_entry
