# SPDX-License-Identifier: Apache-2.0
"""
Assemble a gripper onto an arm with ``RobotAssembler``. Adapted from the
prototyping example (`manipulator_gripper_extension_assemble.py`); used by the
articulation service's ``assemble_robot`` path.

Two kinds of gripper, two paths:

* An **articulated** gripper (:func:`assemble_tool`) is merged into the arm, so
  afterwards the arm + gripper are a SINGLE articulation rooted at the arm (n arm
  DOF + m gripper DOF). One ``SingleArticulation`` handle drives both; the two
  devices keep that *same* handle and each addresses only its own columns
  (resolved by joint name) -- see ``adopt_shared_articulation`` on the device class.
* A **suction** gripper (:func:`attach_surface_gripper`) has no joints and no
  articulation to merge, so it is placed at the mount directly, bolted on with a
  fixed joint, and its attachment points are re-parked onto the arm. The joint is
  part of the arm's articulation, so the gripper's body becomes a link of it with no
  DOF of its own; the gripper stays its own device.

Any other prim, such as a camera, is bolted on the suction way by :func:`mount_prim`,
minus the attachment points: it becomes a rigid body if it is not one, its meshes
collide as convex hulls, and it is fixed to the mount link.

omni/isaac imports live at module top (only imported inside Isaac Sim), matching
:mod:`.asset_loader`. ``RobotAssembler`` ships as its own Kit extension, so it is
enabled + imported lazily inside the two assembly functions.
"""

import contextlib
import math

import carb
import omni.kit.app
import omni.kit.commands
import omni.timeline
import omni.usd
from isaacsim.core.prims import SingleArticulation
from pxr import Gf, PhysxSchema, Sdf, Tf, Usd, UsdGeom, UsdPhysics, UsdShade
from scipy.spatial import transform

_BIND_RETRIES = 60
# Name of every fixed joint mounting something on an arm's mount link: the one
# RobotAssembler authors to merge a gripper (with a numeric suffix when taken), and the
# one the suction and mount_prim paths author. Its body0 is the arm's mount link, its
# body1 the mounted body. Matched on to clear out the ones an earlier assembly of the
# same gripper left behind, and to recognise a merged gripper.
MOUNT_JOINT_NAME = "AssemblerFixedJoint"
# Updates to wait at most for a stop of the timeline to land, about two seconds at 60 Hz.
STOP_TIMEOUT_FRAMES = 120
# Updates to wait at most for RobotAssembler to merge its assembly layer into the stage.
ASSEMBLY_MERGE_TIMEOUT_FRAMES = 300
# PhysX's default density, in kg/m^3, used to weigh a mounted prim that has no mass.
_MOUNTED_PRIM_DENSITY = 1000.0
# Name of the Xform under the mount link that holds the active-TCP marker place_tcp draws.
TCP_MARKER_GROUP_NAME = "tcp"
# ROS-Industrial (REP-199) name of the frame on an arm's flange face, Z pointing out of it.
_FLANGE_FRAME_NAME = "tool0"
# Size of the TCP marker's axis arrows, in meters: a cylinder shaft with a cone head on its end.
_TCP_ARROW_SHAFT_LENGTH = 0.04
_TCP_ARROW_SHAFT_RADIUS = 0.005
_TCP_ARROW_HEAD_LENGTH = 0.02
_TCP_ARROW_HEAD_RADIUS = 0.01


def find_prim_by_name(stage, root_path, name):
    """Full path of the prim named ``name`` under ``root_path`` (handles nesting)."""
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root_path)):
        if prim.GetName() == name:
            return prim.GetPath().pathString
    raise RuntimeError(f"prim named {name!r} not found under {root_path!r}")


def get_articulation_base_link_name(articulation):
    """Root/base link name of an already-initialized ``SingleArticulation``.

    Used to auto-discover the gripper's mount link for ``assemble_robot``: the gripper
    must be joined at its *base* link (the root of its kinematic tree), not an
    internal frame. Isaac orders an articulation's links root-first, so the base
    link is ``body_names[0]``. The name is read off the physics view (the wrapper
    does not expose it), the same path we use for joint limits.

    Why the physics view and not the robot schema: ``body_names`` comes straight
    from PhysX (``link_names``), so it is authoritative for the actual simulated
    articulation root and works even when an asset has not authored the robot
    schema. An explicit override may still be passed (a Robot Link or a Site).

    References:
    - isaacsim.core.prims Articulation.body_names (root-first link ordering;
      backed by PhysX ``link_names``).
    - Robot schema "Attach Point" (a Link or Site) and ``isaac:physics:robotLinks``
      ("ordered list of links ... starting with the base link"):
      https://docs.isaacsim.omniverse.nvidia.com/latest/robot_setup/assemble_robots.html
      https://docs.isaacsim.omniverse.nvidia.com/latest/omniverse_usd/robot_schema.html
    """
    return articulation._articulation_view.body_names[0]


def offset_matrix(offset):
    """Matrix form of a ``models.Transformation`` mount offset, identity for ``None``.

    ``offset.translation`` is in meters and ``offset.rotation`` is XYZ Euler degrees,
    both read in the mount frame.
    """
    if offset is None:
        return Gf.Matrix4d(1.0)

    rotation_deg = offset.rotation
    rot = (
        Gf.Rotation(Gf.Vec3d(1, 0, 0), rotation_deg[0])
        * Gf.Rotation(Gf.Vec3d(0, 1, 0), rotation_deg[1])
        * Gf.Rotation(Gf.Vec3d(0, 0, 1), rotation_deg[2])
    )
    matrix = Gf.Matrix4d().SetRotate(rot)
    matrix.SetTranslateOnly(Gf.Vec3d(*offset.translation))
    return matrix


def matrix_to_translation_rotation(matrix):
    """Translation (meters) and XYZ Euler rotation (degrees) of ``matrix``, as two lists.

    The inverse of :func:`offset_matrix`, which composes rotations about the fixed x,
    then y, then z axes: scipy's extrinsic ``"xyz"``. ``Gf.Rotation.Decompose`` uses
    another convention and would not round-trip.
    """
    quaternion = matrix.ExtractRotationQuat()
    rotation = transform.Rotation.from_quat([*quaternion.GetImaginary(), quaternion.GetReal()])
    return (
        [float(value) for value in matrix.ExtractTranslation()],
        [float(angle) for angle in rotation.as_euler("xyz", degrees=True)],
    )


def find_flange_frame(stage, arm_mount_path):
    """Path of the frame on the arm's flange face whose Z axis points out of the flange.

    That is the ROS-Industrial ``tool0`` under the mount link when the robot has one:
    on ABB, KUKA and Fanuc arms the mount link's own X axis runs along the flange
    axis, and ``tool0`` turns it to Z. Otherwise it is the mount link itself, taken to
    have its origin on the flange face and its Z axis out of it.
    """
    return next(
        (
            prim.GetPath().pathString
            for prim in Usd.PrimRange(stage.GetPrimAtPath(arm_mount_path))
            if prim.GetName() == _FLANGE_FRAME_NAME
        ),
        arm_mount_path,
    )


def apply_attach_offset(prim_path, offset):
    """Nudge the attach prim by a custom offset in its own (mount-local) frame.

    Applied between ``begin_assembly`` and ``assemble`` so the fixed joint is baked
    at the adjusted relative pose. No-op without an offset.
    """
    if offset is None:
        return

    prim = omni.usd.get_context().get_stage().GetPrimAtPath(prim_path)
    old_mat = omni.usd.get_local_transform_matrix(prim)

    # offset * old_mat -> offset expressed in the prim's local frame.
    new_mat = offset_matrix(offset) * old_mat
    omni.kit.commands.execute(
        "TransformPrimCommand",
        path=prim.GetPath(),
        new_transform_matrix=new_mat,
        old_transform_matrix=old_mat,
    )


async def assemble_tool(
    stage,
    arm_prim,
    arm_mount_link,
    gripper_prim,
    gripper_mount_link,
    offset,
    namespace,
    variant,
):
    """Fix the gripper's mount link to the arm's mount link via ``RobotAssembler``.

    Edits USD, so the timeline is stopped throughout. ``begin_assembly`` positions
    the gripper at the mount; ``assemble`` creates the fixed joint and removes the
    gripper's own articulation root (so the merged tree has ONE root at the arm).
    ``offset`` (a ``models.Transformation`` or ``None``) is baked in between the
    two; ``None`` => flush attach. Any weld still grounding the gripper is then
    released (see :func:`_disable_world_welds`), so the mount joint is the only thing
    holding it. Pumps a couple of frames so the stage recomposes before the caller
    plays the timeline and binds the merged articulation.
    """
    # RobotAssembler is packaged as an extension; enable it before importing.
    ext_manager = omni.kit.app.get_app().get_extension_manager()
    ext_manager.set_extension_enabled_immediate("isaacsim.robot_setup.assembler", True)
    from isaacsim.robot_setup.assembler import RobotAssembler

    await stop_timeline_and_settle()

    if not stage.GetPrimAtPath(arm_prim).IsValid():
        raise RuntimeError(f"arm prim {arm_prim!r} not found in the open stage")
    if not stage.GetPrimAtPath(gripper_prim).IsValid():
        raise RuntimeError(f"gripper prim {gripper_prim!r} not found in the open stage")

    arm_mount = find_prim_by_name(stage, arm_prim, arm_mount_link)
    gripper_mount = find_prim_by_name(stage, gripper_prim, gripper_mount_link)

    session_sublayers_before = list(stage.GetSessionLayer().subLayerPaths)
    edit_target_before = stage.GetEditTarget()

    assembler = RobotAssembler()
    with _default_prim_cleared_unless_ancestor_of(stage, gripper_prim):
        assembler.begin_assembly(
            stage,
            arm_prim,
            arm_mount,
            gripper_prim,
            gripper_mount,
            namespace,
            variant,
        )

        apply_attach_offset(gripper_prim, offset)

        assembler.assemble()
    _disable_world_welds(stage, gripper_prim)
    assembler.finish_assemble()
    await _wait_for_assembly_layer_merged(stage, session_sublayers_before)
    # RobotAssembler leaves the edit target on its session layer, which it has now
    # removed; later edits, and PhysX's reset at the next stop, belong in the stage's own.
    stage.SetEditTarget(edit_target_before)

    app = omni.kit.app.get_app()
    await app.next_update_async()
    await app.next_update_async()


@contextlib.contextmanager
def _default_prim_cleared_unless_ancestor_of(stage, prim_path):
    """Clear the stage's default prim while ``RobotAssembler`` assembles, if it is not above ``prim_path``.

    ``RobotAssembler`` names its mount joint with ``generate_next_free_path``, which puts
    the default prim's path in front of any path outside it. A stage whose default prim
    is ``/World`` while the robot sits under ``/FlatGrid`` therefore gets the joint at
    ``/World/FlatGrid/.../AssemblerFixedJoint``, outside the gripper, and the assembly
    layer's merge, which only moves the gripper's own prims, drops it. The default prim
    is restored on exit.
    """
    default_prim_path = stage.GetRootLayer().defaultPrim
    if not default_prim_path or Sdf.Path(prim_path).HasPrefix(
        Sdf.Path(default_prim_path).MakeAbsolutePath(Sdf.Path.absoluteRootPath)
    ):
        yield
        return
    stage.ClearDefaultPrim()
    try:
        yield
    finally:
        stage.GetRootLayer().defaultPrim = default_prim_path


async def _wait_for_assembly_layer_merged(stage, session_sublayers_before):
    """Wait until ``RobotAssembler.finish_assemble`` has merged its session layer away.

    ``finish_assemble`` returns at once and moves the assembly -- the mount joint and
    the removal of the gripper's articulation root -- from its session layer into the
    root layer a few updates later, then removes that layer. Playing the timeline
    before then binds the arm without the gripper's joints, and the move recomposes the
    gripper under a running simulation. The layer is gone from the session layer's
    sublayers once the move is done.
    """
    session_layer = stage.GetSessionLayer()
    app = omni.kit.app.get_app()
    for _ in range(ASSEMBLY_MERGE_TIMEOUT_FRAMES):
        if list(session_layer.subLayerPaths) == session_sublayers_before:
            return
        await app.next_update_async()
    carb.log_warn(
        "[bridge] RobotAssembler had not merged its assembly layer after "
        f"{ASSEMBLY_MERGE_TIMEOUT_FRAMES} updates; binding the assembly anyway"
    )


def _disable_world_welds(stage, gripper_prim):
    """Disable whatever still holds the gripper to the world after assembly.

    ``RobotAssembler`` disables the joint a fixed-base asset is grounded by, but it
    recognises only a joint written with one of its two body relationships left
    empty. The URDF importer fills both in and points the far end at the asset's own
    root prim, which carries no rigid body and so is the static world just the same.
    Left enabled, that weld chains the arm to the world origin through the gripper:
    the arm's drives then push against ground and it barely moves, while the
    gripper's own joints go on working normally.

    A joint between two rigid bodies is left alone. That is every joint inside the
    gripper, and it is also the mount joint the assembly just created -- the arm's
    mount link and the gripper's base are both bodies.
    """
    for prim in Usd.PrimRange(stage.GetPrimAtPath(gripper_prim)):
        joint = UsdPhysics.Joint(prim)
        if not joint:
            continue
        bodies = list(joint.GetBody0Rel().GetTargets()) + list(joint.GetBody1Rel().GetTargets())
        if len(bodies) == 2 and all(
            stage.GetPrimAtPath(body).HasAPI(UsdPhysics.RigidBodyAPI) for body in bodies
        ):
            continue
        joint.CreateJointEnabledAttr(False)
        carb.log_info(
            f"[bridge] disabled {prim.GetPath()}, which still held {gripper_prim} to the world"
        )


def define_gripping_friction_material(stage, material_path):
    """Define the physics material the bridge uses for surfaces that grip or are gripped.

    Static and dynamic friction are 1.0 and restitution is 0. The friction combine mode
    is ``max``, so the material's friction applies against any surface with lower
    friction, such as the PhysX default of 0.5. Defining it again at the same path
    rewrites the same values. Returns the ``UsdShade.Material`` at ``material_path``.
    """
    material = UsdShade.Material.Define(stage, material_path)
    physics_material = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics_material.CreateStaticFrictionAttr(1.0)
    physics_material.CreateDynamicFrictionAttr(1.0)
    physics_material.CreateRestitutionAttr(0.0)
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr("max")
    return material


def bind_gripping_friction(stage, gripper_prim):
    """Give the gripper's colliders the gripping friction material.

    A gripper asset without its own physics material grips at the PhysX default
    friction of 0.5, averaged with the object's, and parts slide out of the fingers
    unless squeezed hard. The material from :func:`define_gripping_friction_material`
    is defined at ``<gripper_prim>/PhysicsMaterial`` and bound, for the physics
    purpose, to every prim with a collision API beneath ``gripper_prim``. A collider
    already bound to a physics material keeps it, so an asset's tuned pads are left as
    authored. PhysX reads materials when simulation starts, so call this while the
    timeline is stopped. Calling it again changes nothing. Returns None.
    """
    material = define_gripping_friction_material(stage, f"{gripper_prim}/PhysicsMaterial")
    for prim in Usd.PrimRange(stage.GetPrimAtPath(gripper_prim)):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        bound_material, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial("physics")
        if bound_material and bound_material.GetPrim().HasAPI(UsdPhysics.MaterialAPI):
            continue
        # Bound per collider: an all-purpose render binding on the collider would
        # otherwise win over a physics binding further up.
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(
            material, UsdShade.Tokens.weakerThanDescendants, "physics"
        )


async def attach_surface_gripper(
    stage,
    arm_prim,
    arm_mount_link,
    gripper_prim,
    gripper_mount_path,
    attachment_point_paths,
    offset,
    mask_collisions,
):
    """Fix a suction gripper to the arm's mount link and re-park its attachment points.

    The suction counterpart to :func:`assemble_tool`. A suction gripper is not an
    articulation, so the two cannot share ``RobotAssembler``'s assembly path -- that
    one begins by stripping the attachment's articulation root, which a suction
    gripper does not have, and it authors the result as an asset variant through a
    session sublayer that is torn down afterwards. The steps a suction gripper needs
    instead:

    1. Any fixed joint an earlier assembly left on the gripper is removed, so the
       only thing holding the gripper afterwards is the joint this call creates.
    2. The gripper is moved so its mount body sits on the arm's mount link (see
       :func:`_place_at_mount`), in the stage's own edit layer, so the pose the
       gripper is bolted at is the pose it keeps.
    3. The gripper is freed from the stage -- any joint holding it to the world is
       disabled and it stops being kinematic -- so the new fixed joint is the only
       thing constraining it.
    4. A fixed joint joins the arm's mount link to the gripper's mount body (see
       :func:`_create_mount_joint`).
    5. Every attachment point is re-parked onto the arm's mount link: its
       ``physics:body1`` is re-pointed there and its local frame recomputed so the
       parked joint holds nothing. Until this is done the attachment points are
       still parked against whatever body the asset shipped them against, and the
       gripper cannot grip.
    6. Collisions between the arm and the gripper are masked (``mask_collisions``)
       -- the cups sit against the flange, and unlike the articulated path there is
       no articulation merge to sort this out.

    Edits USD, so the timeline is stopped throughout; the caller plays it again and
    re-binds both devices, since stopping invalidates the arm's articulation handle
    and the gripper's component.
    """
    ext_manager = omni.kit.app.get_app().get_extension_manager()
    ext_manager.set_extension_enabled_immediate("isaacsim.robot_setup.assembler", True)
    from isaacsim.robot_setup.assembler import robot_assembler as isaac_assembler

    app = omni.kit.app.get_app()
    omni.timeline.get_timeline_interface().stop()
    # Stopping restores the arm's joints to their authored pose, but not before the
    # next updates land. Every transform below is read off the arm, so waiting here is
    # what keeps the gripper from being mounted against the last simulated pose and
    # then having the arm move out from under it when the timeline plays again.
    await app.next_update_async()
    await app.next_update_async()

    if not stage.GetPrimAtPath(arm_prim).IsValid():
        raise RuntimeError(f"arm prim {arm_prim!r} not found in the open stage")
    if not stage.GetPrimAtPath(gripper_prim).IsValid():
        raise RuntimeError(f"gripper prim {gripper_prim!r} not found in the open stage")

    arm_mount = find_prim_by_name(stage, arm_prim, arm_mount_link)

    _remove_previous_mount_joints(stage, gripper_prim)
    _place_at_mount(stage, arm_mount, gripper_prim, gripper_mount_path, offset)

    assembler = isaac_assembler.RobotAssembler()
    _release_from_stage(stage, assembler, gripper_prim, attachment_point_paths)

    await app.next_update_async()
    await app.next_update_async()
    fixed_joint = _create_mount_joint(stage, arm_mount, gripper_mount_path, offset)

    # Parking reads the placement back off the stage, so let the move above compose.
    await app.next_update_async()
    _park_attachment_points(stage, isaac_assembler, attachment_point_paths, arm_mount)

    if mask_collisions:
        # The pair filter is authored on the GRIPPER, not on the arm: it is symmetric,
        # and applying an API schema to the arm's root prim resyncs the arm's whole
        # subtree. A robot imported from URDF carries its link visuals as instanceable
        # prims referencing shared prototypes, and that resync is what drops them --
        # the links lose their meshes while the frames keep moving. Nothing else in
        # this function writes to the arm, so the attach leaves it composed as it was.
        assembler.mask_collisions(gripper_prim, arm_prim)

    await app.next_update_async()
    await app.next_update_async()

    return fixed_joint.GetPath().pathString


async def mount_prim(stage, arm_prim, arm_mount_link, prim_path, offset, mask_collisions=True):
    """Fix any prim to the arm's mount link so it moves with the arm.

    The counterpart to :func:`attach_surface_gripper` for a prim that is not a
    gripper, such as a camera that is to weigh on the arm. A prim nested under a link
    follows it only while it is not a rigid body itself, and then adds no mass when
    the link sets its own, so it is bolted on with a fixed joint instead and can sit
    anywhere in the stage. The prim is moved so its origin
    lands at ``offset`` in the mount link's frame, any joint an earlier mount left
    on it is removed, and a fixed joint joins the two (see
    :func:`_create_mount_joint`), leaving the arm's DOF unchanged.

    A fixed joint needs a rigid body on both ends, so a prim that is not one gets
    ``RigidBodyAPI``. Gravity acts on it, so the arm carries its weight as well as
    its inertia. A kinematic prim is made dynamic, since the joint must be what
    holds it. Every mesh beneath the prim without a collider gets one, approximated
    by the mesh's convex hull, so the prim collides with the scene and PhysX
    derives its mass from the hulls at the default density. A prim with neither
    mass nor colliders anywhere beneath it even then, such as a camera, gets the
    mass of a solid box filling its bounds (see :func:`_set_mass_from_bounds`).

    Edits USD, so the timeline is stopped throughout; the caller plays it again
    and re-binds the arm. Returns the path of the fixed joint.

    Raises:
        RuntimeError: If the arm, its mount link or the prim is missing, or the
            prim needs a mass but has no extent to derive one from.
    """
    ext_manager = omni.kit.app.get_app().get_extension_manager()
    ext_manager.set_extension_enabled_immediate("isaacsim.robot_setup.assembler", True)
    from isaacsim.robot_setup.assembler import RobotAssembler

    app = omni.kit.app.get_app()
    omni.timeline.get_timeline_interface().stop()
    # Read the arm at its authored pose, as in attach_surface_gripper.
    await app.next_update_async()
    await app.next_update_async()

    if not stage.GetPrimAtPath(arm_prim).IsValid():
        raise RuntimeError(f"arm prim {arm_prim!r} not found in the open stage")
    prim = stage.GetPrimAtPath(prim_path)
    if not prim.IsValid():
        raise RuntimeError(f"prim {prim_path!r} not found in the open stage")

    arm_mount = find_prim_by_name(stage, arm_prim, arm_mount_link)

    _remove_previous_mount_joints(stage, prim_path)
    _place_at_mount(stage, arm_mount, prim_path, prim_path, offset)

    if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
        UsdPhysics.RigidBodyAPI.Apply(prim)
    if prim.HasAttribute("physics:kinematicEnabled"):
        prim.GetAttribute("physics:kinematicEnabled").Set(False)
    add_convex_hull_colliders(prim)
    # Checked apart from the rigid body: a stage kept from an earlier mount already
    # holds the prim as a rigid body, possibly without a mass.
    if not any(
        descendant.HasAPI(UsdPhysics.MassAPI) or descendant.HasAPI(UsdPhysics.CollisionAPI)
        for descendant in Usd.PrimRange(prim, Usd.TraverseInstanceProxies())
    ):
        _set_mass_from_bounds(prim)

    await app.next_update_async()
    fixed_joint = _create_mount_joint(stage, arm_mount, prim_path, offset)

    if mask_collisions:
        # Authored on the mounted prim, not the arm, for the reason given in
        # attach_surface_gripper.
        RobotAssembler().mask_collisions(prim_path, arm_prim)

    await app.next_update_async()
    await app.next_update_async()

    return fixed_joint.GetPath().pathString


def add_convex_hull_colliders(prim):
    """Make every mesh at or beneath ``prim`` that has no collider collide as its convex hull.

    A mesh that already has a collider keeps it. A hull stays solid even for an open
    CAD surface, but fills the mesh's holes and concave pockets. The colliders belong
    to the nearest rigid body at or above each mesh, so they move with it and add to
    its mass unless the body sets its mass itself; with no rigid body they are static.
    Meshes inside instanced prims are left as they are, since they cannot be edited.
    """
    for descendant in Usd.PrimRange(prim):
        if descendant.IsA(UsdGeom.Mesh) and not descendant.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI.Apply(descendant)
            # PhysX cannot simulate a triangle mesh on a moving body.
            UsdPhysics.MeshCollisionAPI.Apply(descendant).CreateApproximationAttr(
                UsdPhysics.Tokens.convexHull
            )


def place_tcp(stage, arm_prim, arm_mount_link, tcp_name, offset):
    """Place the arm's TCP marker, named ``tcp_name``, at ``offset`` in the mount link's frame.

    The marker (see :func:`define_tcp_marker`) is a plain Xform at
    ``<mount link>/TCP_MARKER_GROUP_NAME/<tcp_name>`` with no physics API, so it is drawn with
    the link like the link's visuals rather than simulated -- the fixed-joint bolt-on
    :func:`mount_prim` needs for a rigid body is not needed. The fixed parent keeps the
    TCP name from colliding with the arm's own prims, and is emptied on every call so
    only the most recently set TCP has a marker. The marker is created invisible. Returns
    the marker's path.
    """
    if not stage.GetPrimAtPath(arm_prim).IsValid():
        raise RuntimeError(f"arm prim {arm_prim!r} not found in the open stage")
    arm_mount = find_prim_by_name(stage, arm_prim, arm_mount_link)

    parent = UsdGeom.Xform.Define(stage, f"{arm_mount}/{TCP_MARKER_GROUP_NAME}").GetPrim()
    for child in list(parent.GetChildren()):
        stage.RemovePrim(child.GetPath())

    marker = define_tcp_marker(
        stage, parent.GetPath().AppendChild(Tf.MakeValidIdentifier(tcp_name)), offset
    )
    # Hidden so the arrows neither clutter the viewport nor show in camera images; the
    # prim keeps its world pose, and its visibility can be switched on in the stage.
    # marker.CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)
    return marker.GetPath().pathString


def define_tcp_marker(stage, marker_path, offset):
    """Define a TCP marker at ``marker_path``: an Xform at ``offset`` in its parent's frame,
    showing its X/Y/Z axes as red/green/blue arrows.

    ``offset`` is a ``models.Transformation`` (meters, XYZ Euler degrees), or ``None`` for the
    parent's own frame. It is authored as a translate and a rotateXYZ op, so the Property
    window shows it as entered. The arrows are a single mesh at ``<marker>/frame``, each a
    cylinder shaft starting at the marker's origin and a cone head on its end, coloured per
    face through ``primvars:displayColor``, so a copy of the marker keeps its colours. The
    arrows are ordinary geometry, drawn in the viewport and in camera images. The marker
    carries no physics. ``marker_path`` must not exist yet. Returns the marker.
    """
    marker = UsdGeom.Xform.Define(stage, marker_path)
    marker.ClearXformOpOrder()
    marker.AddTranslateOp().Set(Gf.Vec3d(*offset.translation) if offset else Gf.Vec3d(0.0))
    marker.AddRotateXYZOp().Set(Gf.Vec3f(*offset.rotation) if offset else Gf.Vec3f(0.0))

    segments = 16
    points, face_vertex_counts, face_vertex_indices, face_colors = [], [], [], []
    angles = [2 * math.pi * i / segments for i in range(segments)]
    shaft_end = _TCP_ARROW_SHAFT_LENGTH
    for axis_index, color in enumerate(((1, 0, 0), (0, 1, 0), (0, 0, 1))):
        base = len(points)
        points.append(_arrow_point(axis_index, 0.0, 0.0, 0.0))
        points += [_arrow_point(axis_index, 0.0, _TCP_ARROW_SHAFT_RADIUS, a) for a in angles]
        points += [_arrow_point(axis_index, shaft_end, _TCP_ARROW_SHAFT_RADIUS, a) for a in angles]
        points += [_arrow_point(axis_index, shaft_end, _TCP_ARROW_HEAD_RADIUS, a) for a in angles]
        points.append(_arrow_point(axis_index, shaft_end, 0.0, 0.0))
        points.append(_arrow_point(axis_index, shaft_end + _TCP_ARROW_HEAD_LENGTH, 0.0, 0.0))
        shaft_start_ring = base + 1
        shaft_end_ring = shaft_start_ring + segments
        head_ring = shaft_end_ring + segments
        head_center = head_ring + segments
        tip = head_center + 1

        for i in range(segments):
            j = (i + 1) % segments
            # The head's base disc covers the open end of the shaft.
            faces = (
                (base, shaft_start_ring + j, shaft_start_ring + i),
                (
                    shaft_start_ring + i,
                    shaft_start_ring + j,
                    shaft_end_ring + j,
                    shaft_end_ring + i,
                ),
                (head_center, head_ring + j, head_ring + i),
                (head_ring + i, head_ring + j, tip),
            )
            for face in faces:
                face_vertex_counts.append(len(face))
                face_vertex_indices += face
                face_colors.append(Gf.Vec3f(*color))

    frame = UsdGeom.Mesh.Define(stage, marker.GetPath().AppendChild("frame"))
    frame.CreatePointsAttr(points)
    frame.CreateFaceVertexCountsAttr(face_vertex_counts)
    frame.CreateFaceVertexIndicesAttr(face_vertex_indices)
    frame.CreateExtentAttr(UsdGeom.Mesh.ComputeExtent(points))
    frame.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    frame.CreateDisplayColorPrimvar(UsdGeom.Tokens.uniform).Set(face_colors)

    return marker


def _arrow_point(axis_index, distance, radius, angle):
    """Return a point of a TCP marker arrow along axis ``axis_index`` (0, 1, 2 for X, Y, Z):
    ``distance`` along that axis and ``radius`` from it, at ``angle`` radians around it.

    The two other axes are taken in cyclic order, so the angle runs counterclockwise seen
    from the arrow's tip and the marker's faces wind outward.
    """
    point = Gf.Vec3f(0.0)
    point[axis_index] = distance
    point[(axis_index + 1) % 3] = radius * math.cos(angle)
    point[(axis_index + 2) % 3] = radius * math.sin(angle)
    return point


def _remove_previous_mount_joints(stage, gripper_prim):
    """Delete the mount joints an earlier assembly of this gripper left behind.

    Each assembly authors its joint at a fresh path rather than reusing one, so an
    old joint would survive a re-assembly -- still enabled, and still holding the
    gripper at whatever pose it was authored for. That fights the new joint for the
    same body, which PhysX resolves by dragging the arm.

    A re-assembly happens whenever the bridge's assembly record is dropped but the
    stage is not: re-registering the arm or the gripper, or deleting and re-creating
    either of them, is enough.
    """
    stale = [
        prim.GetPath().pathString
        for prim in Usd.PrimRange(stage.GetPrimAtPath(gripper_prim))
        if prim.GetName().startswith(MOUNT_JOINT_NAME)
    ]
    if stale:
        carb.log_info(f"[bridge] removing stale mount joints before re-assembly: {stale}")
        omni.kit.commands.execute("DeletePrims", paths=stale, destructive=True)


def _place_at_mount(stage, arm_mount_path, gripper_prim, gripper_mount_path, offset):
    """Move the gripper so its mount body lands on the arm's mount link.

    The pose asked for is ``w_T_g = w_T_m . m_T_g``: the arm mount link's own world
    transform, with the requested offset ``m_T_g`` (identity when ``offset`` is
    ``None``) applied in the mount frame. Gf matrices multiply row-vector-first, so
    that composition is spelled ``m_T_g * w_T_m`` below.

    The gripper's *root* is what carries a transform, so the gripper mount body's
    pose within the gripper is divided back out; when the mount body is the root
    itself that factor is the identity. The result is written as the root's transform
    relative to its parent -- the offset replaces the gripper's placement in the
    stage rather than adding to it.
    """
    gripper = stage.GetPrimAtPath(gripper_prim)
    gripper_world = omni.usd.get_world_transform_matrix(gripper)
    parent_world = omni.usd.get_world_transform_matrix(gripper.GetParent())
    arm_mount_world = omni.usd.get_world_transform_matrix(stage.GetPrimAtPath(arm_mount_path))
    gripper_mount_world = omni.usd.get_world_transform_matrix(
        stage.GetPrimAtPath(gripper_mount_path)
    )

    # Mount body expressed in the gripper root's frame, so it can be divided out.
    mount_in_gripper = gripper_mount_world * gripper_world.GetInverse()
    target_world = (
        mount_in_gripper.GetInverse() * offset_matrix(offset) * arm_mount_world
    )

    omni.kit.commands.execute(
        "TransformPrimCommand",
        path=gripper.GetPath(),
        new_transform_matrix=target_world * parent_world.GetInverse(),
        old_transform_matrix=omni.usd.get_local_transform_matrix(gripper),
    )


def _set_mass_from_bounds(prim):
    """Give ``prim`` the mass, center of mass and inertia of a solid box filling its bounds.

    Without colliders PhysX cannot derive a body's mass and falls back to 1 kg with
    an inertia unrelated to the prim -- for a camera, many times the real device,
    which the mount joint then makes the arm's last link swing. The box is weighed
    at PhysX's default density, so the prim gets the mass PhysX would infer from a
    box collider of its size. The bounds are the prim's own, without its transform,
    in stage units taken as meters like the mount offset.

    Raises:
        RuntimeError: If the prim has no extent, which would give it a zero mass
            that PhysX treats as infinite.
    """
    bounds = (
        UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
        .ComputeUntransformedBound(prim)
        .ComputeAlignedRange()
    )
    if bounds.IsEmpty() or min(bounds.GetSize()) <= 0.0:
        raise RuntimeError(
            f"prim {prim.GetPath().pathString!r} has no mass, colliders or extent to "
            "derive a mass from; author a MassAPI on it before mounting it"
        )
    x, y, z = bounds.GetSize()
    mass = _MOUNTED_PRIM_DENSITY * x * y * z
    mass_api = UsdPhysics.MassAPI.Apply(prim)
    mass_api.CreateMassAttr(mass)
    mass_api.CreateCenterOfMassAttr(Gf.Vec3f(bounds.GetMidpoint()))
    mass_api.CreateDiagonalInertiaAttr(
        Gf.Vec3f(
            mass / 12.0 * (y * y + z * z),
            mass / 12.0 * (x * x + z * z),
            mass / 12.0 * (x * x + y * y),
        )
    )


def _create_mount_joint(stage, arm_mount_path, gripper_mount_path, offset):
    """Bolt the gripper's mount body to the arm's mount link at exactly ``m_T_g``.

    The joint's frame on the arm's mount link is the requested offset, and its frame
    on the gripper is the gripper mount body's own origin -- which is the pose
    :func:`_place_at_mount` just moved the gripper to, so the joint is satisfied the
    moment it is created and there is nothing for physics to correct.

    Both frames are written from the offset rather than measured back off the stage.
    Measuring is what the assembler does, and it makes the joint only as good as the
    poses the arm and the gripper happen to hold at that instant; writing the offset
    means the joint says what was asked for regardless.

    The joint is left in the arm's articulation, as ``RobotAssembler`` leaves its own
    mount joint: PhysX then makes the mounted body a link of the arm, held in
    reduced coordinates, so it cannot drift from the mount the way a joint excluded
    from the articulation can within its solver tolerance. A fixed joint adds no
    DOF, so the arm's DOF are unchanged; its link count grows by one.
    """
    joint = UsdPhysics.FixedJoint.Define(stage, f"{gripper_mount_path}/{MOUNT_JOINT_NAME}")
    joint.CreateBody0Rel().SetTargets([Sdf.Path(arm_mount_path)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(gripper_mount_path)])

    mount_pose = Gf.Transform(offset_matrix(offset))
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(mount_pose.GetTranslation()))
    joint.CreateLocalRot0Attr().Set(Gf.Quatf(mount_pose.GetRotation().GetQuat()))
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    return joint


def _release_from_stage(stage, assembler, gripper_prim, attachment_point_paths):
    """Stop anything but the new fixed joint from holding the gripper in place.

    A gripper that sits in the stage on its own is usually held there by a joint to
    the world, by being kinematic, or both. Left in place, either fights the fixed
    joint to the arm: the gripper stays where it was while the arm moves away from
    it, and PhysX resolves the contradiction violently.

    A joint with only one body counts as a joint to the world, which is exactly what
    an attachment point looks like in an asset whose attachment points were never
    parked. Those are the joints assembly is about to park, not disable, so they are
    left alone here.
    """
    gripper = stage.GetPrimAtPath(gripper_prim)
    for joint in Usd.PrimRange(gripper):
        if joint.GetPath().pathString in attachment_point_paths:
            continue
        if assembler.is_root_joint(joint):
            UsdPhysics.Joint(joint).CreateJointEnabledAttr(False)
    if gripper.HasAttribute("physics:kinematicEnabled"):
        gripper.GetAttribute("physics:kinematicEnabled").Set(False)


def _park_attachment_points(stage, isaac_assembler, attachment_point_paths, arm_mount):
    """Re-park the gripper's attachment-point joints against the arm's mount link.

    An attachment point is a D6 joint between the suction cup and a second body.
    The gripper replaces that second body with the object it grips and restores it
    on release, so what the asset authored there is only where the joint rests
    while the gripper is open -- but it has to be a real rigid body, or PhysX never
    creates the joint and the gripper silently never grips.

    Pointing it at the arm's mount link and recomputing the joint's local frame to
    match leaves the resting joint holding the cup exactly where it already is, so
    parking it changes nothing until the gripper closes.
    """
    cache = UsdGeom.XformCache()
    for path in attachment_point_paths:
        joint = UsdPhysics.Joint(stage.GetPrimAtPath(path))
        joint.GetBody1Rel().SetTargets([Sdf.Path(arm_mount)])
        joint.CreateExcludeFromArticulationAttr(True)
        isaac_assembler.set_opposite_body_transform(
            stage, cache, joint.GetPrim(), body0base=True, fixpos=True, fixrot=True
        )


async def stop_timeline_and_settle():
    """Stop the timeline and return only once the stop, and the reset it brings, has landed.

    A stop resets the stage to how it was before the timeline was played, and PhysX
    writes that reset into the stage's edit-target layer when the stop is processed,
    which in the Isaac Sim window is an update or more after ``stop()`` is called.
    ``RobotAssembler`` switches the edit target to its own session layer as soon as an
    assembly begins, so an assembly started before the stop lands has the reset written
    into its layer, over the mount joint and the removal of the gripper's articulation
    root: the gripper is left unmerged, its joints in no articulation, and the arm's
    articulation without them. Waiting for the timeline to report stopped, then a
    couple more updates for PhysX to finish its reset, keeps the two apart.
    """
    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()
    timeline.stop()
    for _ in range(STOP_TIMEOUT_FRAMES):
        if timeline.is_stopped():
            break
        await app.next_update_async()
    await app.next_update_async()
    await app.next_update_async()


async def play_timeline_with_valid_physics_view():
    """Play the timeline so an articulation can be bound, restarting it if its physics view is dead.

    Removing a prim the physics view reads -- a link or collider of a bound
    articulation -- while the timeline plays invalidates the view every articulation
    reads through, and Isaac Sim builds a new one only when the timeline starts. Such
    a timeline is stopped before it is played again, which, as any stop does, puts the
    scene back as it was before the timeline was played. Pumps a couple of frames after
    each, so the change has landed when this returns.
    """
    from isaacsim.core.simulation_manager import SimulationManager

    timeline = omni.timeline.get_timeline_interface()
    app = omni.kit.app.get_app()
    # The view SingleArticulation reads through; None while the timeline is stopped.
    physics_view = SimulationManager.get_physics_sim_view()
    if physics_view is not None and not physics_view.is_valid:
        timeline.stop()
        await app.next_update_async()
        await app.next_update_async()
    timeline.play()
    await app.next_update_async()
    await app.next_update_async()


async def bind_shared_articulation(prim_path, name):
    """Play the timeline and return the single, initialized articulation at ``prim_path``.

    Same retry shape as ``core.articulation.SingleArticulation.bind``: physics may need a few frames
    to stabilize the merged topology after assembly. This one handle is shared by
    both the arm and the gripper devices. A timeline whose physics view is dead is
    restarted first (see :func:`play_timeline_with_valid_physics_view`).
    """
    await play_timeline_with_valid_physics_view()
    app = omni.kit.app.get_app()

    for _ in range(_BIND_RETRIES):
        try:
            articulation = SingleArticulation(prim_path=prim_path, name=name)
            articulation.initialize()
            if articulation.num_dof and articulation.get_joint_positions() is not None:
                carb.log_info(
                    f"[bridge] bound shared articulation {prim_path}: "
                    f"{articulation.num_dof} dof {list(articulation.dof_names)}"
                )
                return articulation
        except Exception:
            pass
        await app.next_update_async()

    raise RuntimeError(f"shared articulation at {prim_path} did not become valid after assembly")
