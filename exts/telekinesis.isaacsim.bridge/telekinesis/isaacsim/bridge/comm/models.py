# SPDX-License-Identifier: Apache-2.0
"""Request bodies for the bridge HTTP API.

Reference:
-https://github.com/fastapi/full-stack-fastapi-template/blob/master/backend/app/models.py

Kept separate from the routers so the wire schema is one obvious place to look
as the API grows. Wire units are native Isaac: radians for joints. The bridge is
device-agnostic -- robot/gripper semantics (e.g. a gripper ``fraction``) live in
the client, which maps them to joint angles before calling these routes.
"""

from enum import Enum

from pydantic import BaseModel, Field, PositiveFloat


class FetchAssetRequest(BaseModel):
    """Body of POST /asset_library/fetch -- make one asset store asset available locally.

    ``category`` is an asset store category such as ``robots/manipulators``;
    ``manufacturer`` and ``model`` name the entry either by its manufacturer folder and
    bundle ZIP name (``epson``, ``cx4a601s``) or exactly as ``GET /asset_library``
    lists it. Also the
    ``asset_info`` of the routes that load an asset from the asset store.
    """

    category: str = Field(min_length=1)
    manufacturer: str | None = None
    model: str = Field(min_length=1)


class CreateArticulationRequest(BaseModel):
    """Body of PUT /articulations -- register (and bind) one articulation.

    ``urdf_path``, ``usd_path`` and ``asset_info`` are the three sources the
    articulation can be loaded from when no prim is at ``prim_path`` yet: a URDF,
    which is imported, a prepared USD asset, which is referenced, or an asset store
    asset, which is downloaded into the bridge's cache once and then imported (a
    URDF) or referenced (a USD). At most one may be given; a prim that is already in
    the stage is used as it is, all three are ignored and nothing is downloaded.
    Fails with 404 when ``asset_info`` names no asset store asset and 502 when its
    download fails.

    ``mount_link`` is the link tools and prims are attached to when assemble_robot or
    mount_prim name none. It is stored on the articulation's prim, replacing any stored
    before; without it, an asset store asset this request loads stores the asset store's
    mount link, when it has one, and any other prim is left as it is. assemble_robot
    and mount_prim fail with 422 on an articulation that stores no mount link, unless
    they are given an ``arm_mount_link``.

    Loading fails with 422 when ``prim_path`` lies inside an articulation. A robot
    loaded inside a rigid body is fixed to the nearest such body with a joint, so it
    moves with that body, and stops being fixed to the world. Moving the robot in the
    editor moves it relative to that body.
    """

    prim_path: str = Field(min_length=1)
    urdf_path: str | None = None
    usd_path: str | None = None
    asset_info: FetchAssetRequest | None = None
    mount_link: str | None = None


class JointPositionsRequest(BaseModel):
    """Body of POST /articulations/{id}/move_j -- drive joints (radians).

    ``joint_positions`` are the target angles for ``indices`` (default: the
    device's current driven joints, so a robot sends all of them and a gripper
    narrowed to its driver sends one). ``asynchronous`` true applies the action and
    returns immediately (the client decides when the move is done); false blocks
    until the joints reach the target or stall.

    ``position_stall_tolerance`` opts into position-progress stall detection.
    Each commanded joint must stay within this position range for
    ``position_stall_duration`` simulation seconds and five distinct sampled
    physics updates. Tolerance uses radians for revolute joints and metres for
    prismatic joints; both tuning values must be finite and positive. Omitted or
    null tolerance disables the check. Paused/repeated physics states cannot
    complete opted-in moves. Asynchronous calls do not wait.

    Blocking responses distinguish motion-limit expiry with ``timed_out=true``;
    expiry is not evidence of a grasp.

    ``joint_speeds`` and ``max_efforts`` together select force-limited velocity
    control to the target: positive speeds in rad/s or m/s, nonnegative limits
    in Nm or N, one finite value per selected joint. A blocked joint maintains
    effort after returning; target arrival restores position holding. Target
    monitoring continues for asynchronous moves and after stalls. Timeout stops
    velocity control. Omitting both uses the existing position drives.
    This mode requires force-type joint drives; acceleration drives are rejected.

    On a stage that solves articulation contacts last, the pair instead limits
    the existing position drives to ``max_efforts``: the joints move with the
    drives' own response rather than at ``joint_speeds``, and the limit stays
    until the next command to the device or a timeout.

    Example:
        JointPositionsRequest(joint_positions=[0.7], position_stall_tolerance=0.0001)
    """

    joint_positions: list[float]
    indices: list[int] | None = None
    asynchronous: bool = False
    position_stall_tolerance: float | None = Field(default=None, gt=0, allow_inf_nan=False)
    position_stall_duration: float = Field(default=0.25, gt=0, allow_inf_nan=False)
    joint_speeds: list[float] | None = None
    max_efforts: list[float] | None = None


class SetJointPositionsRequest(BaseModel):
    """Body of POST /articulations/{id}/set_j -- teleport joints (radians).

    ``joint_positions`` are placed directly onto ``indices`` (default: the
    device's current driven joints), so the joints jump to them in a single step
    rather than being driven there over time. There is no ``asynchronous`` flag: a
    teleport is immediate.
    """

    joint_positions: list[float]
    indices: list[int] | None = None


class JointVelocitiesRequest(BaseModel):
    """Body of POST /articulations/{id}/joint_velocities -- drive joints (rad/s).

    The velocity counterpart to :class:`JointPositionsRequest`, for driving joints
    at a target rate rather than to a pose (drive wheels, a spinning tool, a
    conveyor, or slewing any joint at a controlled speed). ``joint_velocities`` are
    the target angular speeds for ``indices`` (default: the device's current
    driven joints). Fire-and-forget: the commanded speeds hold until the next
    call, so ``{0, ...}`` stops the joints (there is no ``asynchronous`` flag --
    a velocity-driven joint never "reaches" a target). Any higher-level kinematics
    (e.g. twist->wheel) live in the client.
    """

    joint_velocities: list[float]
    indices: list[int] | None = None


class SetDrivenJointsRequest(BaseModel):
    """Body of PUT /articulations/{id}/driven_joints -- narrow the driven joints.

    ``joint_names`` are the joints the device should drive from now on (e.g. a
    gripper client passes ``[driver_name]`` discovered via GET /driver_joint).
    """

    joint_names: list[str]


class JointEffortsRequest(BaseModel):
    """Body of POST /articulations/{id}/joint_efforts -- direct torque/force drive.

    Bypasses the position/velocity drive; only takes effect if the target
    joint's drive stiffness and damping are zero. ``indices`` defaults to the
    device's current driven joints, matching :class:`JointVelocitiesRequest`.
    """

    joint_efforts: list[float]
    indices: list[int] | None = None


class DofGainsRequest(BaseModel):
    """Body of POST /articulations/{id}/dof_gains -- retune the position drive.

    ``stiffness`` and ``damping`` are the drive's proportional and derivative
    gains, ``max_effort`` the largest torque/force it may apply. Each may be a
    single value for every addressed joint or one value per joint in ``indices``
    order; any field left ``None`` is not touched. ``indices`` defaults to the
    device's current driven joints, matching :class:`JointEffortsRequest`.

    Used to correct gains a robot was imported with -- a URDF joint declaring a
    zero effort limit yields a drive that cannot move it -- and to retune tracking
    without re-importing. Applies to the running simulation, not the stage.
    """

    stiffness: list[float] | float | None = None
    damping: list[float] | float | None = None
    max_effort: list[float] | float | None = None
    indices: list[int] | None = None


class DefaultJointStateRequest(BaseModel):
    """Body of PUT /articulations/{id}/joints_default_state -- the joint-space
    "home pose" applied on the next reset (Stop+Play). Any field left ``None``
    is not touched.
    """

    joint_positions: list[float] | None = None
    joint_velocities: list[float] | None = None
    joint_efforts: list[float] | None = None


class SetEnabledRequest(BaseModel):
    """Body of a boolean on/off toggle (gravity, self-collisions)."""

    enabled: bool


class SetVelocityRequest(BaseModel):
    """Body of PUT .../linear_velocity or .../angular_velocity -- a 3D vector
    (``[x, y, z]``) for the articulation's root link. Only meaningful for a
    floating-base articulation (mobile base, humanoid)."""

    velocity: list[float]


class SetWorldVelocityRequest(BaseModel):
    """Body of PUT .../world_velocity -- the root link's full 6-DOF velocity
    (``[vx, vy, vz, wx, wy, wz]``, linear then angular)."""

    velocity: list[float]


class SolverIterationCountRequest(BaseModel):
    """Body of PUT .../solver/position_iterations or .../velocity_iterations."""

    count: int


class SolverThresholdRequest(BaseModel):
    """Body of PUT .../solver/stabilization_threshold or .../solver/sleep_threshold."""

    threshold: float


class Transformation(BaseModel):
    """A rigid transform: translation (meters) + rotation (XYZ Euler degrees).

    Generic on purpose -- used here as the gripper mount offset for assemble_robot,
    but reusable wherever a request needs a pose delta. An all-zero transform (the
    default) is the identity.
    """

    translation: list[float] = [0.0, 0.0, 0.0]  # meters (x, y, z)
    rotation: list[float] = [0.0, 0.0, 0.0]  # XYZ Euler degrees


class AssembleRobotRequest(BaseModel):
    """Body of POST /articulations/{articulation_id}/assemble_robot.

    The path ``articulation_id`` is the arm. ``gripper_id`` names the gripper to
    assemble onto it -- either an ``articulation_id`` from PUT /articulations or a
    ``surface_gripper_id`` from PUT /surface_grippers. Which one it is decides how
    the gripper is attached: an articulated gripper is merged into the arm, so
    afterwards the two share one articulation and each keeps driving only its own
    joints; a suction gripper is bolted on with a fixed joint and stays a device of
    its own, keeping its own close/open routes.

    ``arm_mount_link`` is the arm's flange (e.g. UR ``wrist_3_link``) -- a
    RigidBodyAPI link or a Site, not an empty frame like ``tool0``. Omitted, the
    arm's stored mount link is used (see ``CreateArticulationRequest.mount_link``).

    ``gripper_mount_link`` is where on the gripper to join it. Leave it
    null/omitted for the usual case: for an articulated gripper that
    auto-discovers its root link (its base), which is what the fixed joint must
    attach to; for a suction gripper it means the registered gripper prim itself,
    which has to be the gripper's rigid body.

    ``offset`` is an optional mount transform baked into the fixed joint
    (null/omitted => flush attach). ``mask_collisions`` stops the arm and the
    gripper colliding with each other and only applies to a suction gripper -- for
    an articulated one the merged articulation settles collisions itself.

    Assembling the same pair again is a no-op (the bridge records that they are
    already assembled and just returns the assembled info).
    """

    gripper_id: str
    arm_mount_link: str | None = None
    gripper_mount_link: str | None = None
    offset: Transformation | None = None
    mask_collisions: bool = True


class MountPrimRequest(BaseModel):
    """Body of POST /articulations/{articulation_id}/mount_prim.

    Fixes ``prim_path`` -- any prim, such as a camera, wherever it sits in the
    stage -- to the arm's ``arm_mount_link`` with a fixed joint, so it moves with
    the arm. The prim's origin is placed at ``offset`` in the mount link's frame
    (null/omitted => at the mount link's origin). A prim that is not a rigid body
    becomes one, and the arm carries its weight. Every mesh beneath the prim that has
    no collider gets one, approximated by its convex hull, so the prim collides with
    the scene. ``mask_collisions`` stops the arm and the prim colliding with each
    other. Mounting the same prim again replaces its earlier joint. ``arm_mount_link``
    omitted means the arm's stored mount link (see
    ``CreateArticulationRequest.mount_link``).
    """

    prim_path: str
    arm_mount_link: str | None = None
    offset: Transformation | None = None
    mask_collisions: bool = True


class SetTcpRequest(BaseModel):
    """Body of PUT /articulations/{articulation_id}/tcp.

    Places the arm's TCP marker, a plain Xform named ``tcp_name`` under
    ``<arm_mount_link>/tcp``, at ``offset`` in the mount link's frame (null/omitted =>
    at the mount link's origin). Setting it again replaces the previous marker.
    """

    arm_mount_link: str
    tcp_name: str
    offset: Transformation | None = None


class IOValueEntry(BaseModel):
    """One IO and the value to set it to, in PUT /articulations/{articulation_id}/ios/values.

    ``value`` must have the IO's value type, as GET .../ios/description lists it: a bool
    for a ``bool`` IO.
    """

    io: str = Field(min_length=1)
    value: bool | int | float


# -- Stage (mirrors the extension's Omniservice schemas) --------------------


class SimulationSpeedRequest(BaseModel):
    """What to change about how fast the simulation runs; a field left ``None`` is not touched.

    ``settings`` maps application setting paths to values. Only paths under
    ``/app/runLoops/``, ``/app/player/``, ``/app/renderer/``, ``/app/vsync``,
    ``/app/asyncRendering``, ``/app/omni.usd/asyncHandshake``,
    ``/omni/replicator/asyncRendering``, ``/exts/isaacsim.core.throttling/``,
    ``/rtx/rendermode`` and ``/persistent/simulation/`` are accepted.

    ``frames_per_second`` runs the application at most that many frames per second
    of wall clock, each frame advancing the simulation by one over that many
    seconds, so the simulation runs in real time while Isaac Sim keeps up. With
    ``physics_steps_per_second`` a multiple of it, each frame takes that many
    physics steps over the frame rate. ``time_codes_per_second`` sets the
    timeline's rate alone, after ``frames_per_second``: each frame advances the
    simulation by one over it, so a rate below the frame rate runs faster than
    real time and one above it slower.
    """

    settings: dict[str, bool | int | float | str] | None = None
    time_codes_per_second: float | None = Field(None, gt=0)
    frames_per_second: int | None = Field(None, gt=0)
    physics_steps_per_second: int | None = Field(None, gt=0)
    viewport_updates: bool | None = None


class OpenSceneRequest(BaseModel):
    """Body of PUT /stage/scene (spec: ``UsdStageModel``)."""

    uri: str  # USD stage to open


class AddToSceneRequest(BaseModel):
    """Body of POST /stage/scene/reference.

    ``uri`` is a USD, OBJ, GLB or glTF asset on the machine running Isaac Sim, not a URL:
    a client fetches the asset's bundle itself and hands over the extracted asset.
    ``asset_info`` instead names an asset store asset, which the bridge downloads into
    its cache once and loads. Exactly one of the two is given (400 otherwise); an
    ``asset_info`` naming no asset store asset fails with 404, a failed download with
    502. An OBJ, GLB or glTF mesh is converted to USD first. The asset is referenced
    onto ``prim_path``, so it arrives as one prim with everything it owns below it,
    beside whatever is already in the stage.
    """

    uri: str | None = Field(default=None, min_length=1)
    asset_info: FetchAssetRequest | None = None
    prim_path: str = Field(min_length=1)  # where the asset arrives, e.g. "/World/belt"


class StageUnits(BaseModel):
    """Body/response of the stage-units routes."""

    meters_per_unit: float = 1.0


class TimelineAction(str, Enum):
    """Allowed values for PATCH /simulation/timeline/{action}."""

    # Lowercase on purpose: these are str Enum members, so the member name IS the
    # wire value -- UPPER_CASE would mean the JSON value on the wire is uppercase too.
    play = "play"  # pylint: disable=invalid-name
    pause = "pause"  # pylint: disable=invalid-name
    stop = "stop"  # pylint: disable=invalid-name


# -- Prims (mirrors the extension's Omniservice schemas) --------------------


class WSPose(BaseModel):
    """A pose in world/local space. ``cartesian`` form is rotation-vector
    (``[x, y, z, rx, ry, rz]``, axis*angle in rad); ``quaternions`` form is
    ``[x, y, z, qw, qx, qy, qz]``. Length is not enforced so both fit one model.
    """

    pose: list[float]


class UpdatePoseRequest(BaseModel):
    """Body of PUT /prims/poses."""

    input_pose: WSPose
    prim_path: str


class SetScaleRequest(BaseModel):
    """Body of PUT /prims/scale. ``scale`` is the prim's local ``[sx, sy, sz]``."""

    prim_path: str
    scale: list[PositiveFloat] = Field(min_length=3, max_length=3)


class ApplyRelativePoseRequest(BaseModel):
    """Body of POST /prims/poses/relative."""

    relative_pose: WSPose
    prim_path: str
    object_first: bool = False


class VisibilityAction(str, Enum):
    """Allowed values for PATCH /prims/visibility."""

    # Lowercase on purpose: these are str Enum members, so the member name IS the
    # wire value -- UPPER_CASE would mean the JSON value on the wire is uppercase too.
    show = "show"  # pylint: disable=invalid-name
    hide = "hide"  # pylint: disable=invalid-name


class SetVisibilityRequest(BaseModel):
    """Body of PATCH /prims/visibility."""

    prim_path: str
    visibility: VisibilityAction = VisibilityAction.show


class PrimMetadata(BaseModel):
    """Spec ``CustomPrimData`` -- user metadata stored on a prim."""

    category: str
    type: str


class SetPrimMetadataRequest(BaseModel):
    """Body of PUT /prims/metadata."""

    metadata: PrimMetadata
    prim_path: str


class SetJointStateRequest(BaseModel):
    """Body of PATCH /prims/physics/joints."""

    enable: bool
    prim_path: str


class UpdateCollidersRequest(BaseModel):
    """Body of PATCH /prims/physics/colliders/."""

    enable: bool
    prim_path: str


class SetRigidBodyRequest(BaseModel):
    """Body of PUT /prims/physics/rigid_body. ``mass`` is the whole body's mass in kilograms."""

    prim_path: str
    mass: PositiveFloat


# -- Cameras (device registry, analogous to articulations) ------------------


class CreateCameraRequest(BaseModel):
    """Body of PUT /cameras -- register (and bind) one camera.

    ``resolution`` is ``[width, height]`` in pixels. ``frequency`` (Hz) is optional;
    ``None`` follows the render loop.

    A new camera produces ``rgb``/``rgba``. Other render outputs are activated the
    first time ``POST /cameras/{id}/capture`` asks for them, so they are not named
    here; the response lists both what is active and what is supported.
    """

    prim_path: str = Field(min_length=1)
    resolution: list[int] = [1280, 720]
    frequency: float | None = None


class CaptureRequest(BaseModel):
    """Body of POST /cameras/{id}/capture -- pump one frame and read outputs.

    ``data_types`` selects which render outputs to return; ``None`` returns every
    output currently active, which is ``rgb``/``rgba`` on a new camera. Requesting a
    supported output that is not active yet activates it, costing a few frames of
    warmup on that first capture. ``GET /cameras/{id}`` reports both the active and
    the supported sets.

    ``world_frame`` selects the coordinate frame of the ``pointcloud`` output and is
    ignored by every other one. Points come back relative to the camera unless it is
    set, matching the frame a physical depth camera reports in.
    """

    data_types: list[str] | None = None
    world_frame: bool = False


class MultiCaptureRequest(BaseModel):
    """Body of POST /cameras/capture -- pump one frame and read several cameras.

    ``captures`` maps each registered ``camera_id`` to the render outputs to return
    from it, with the activation rules of :class:`CaptureRequest`. Every output comes
    from the same rendering frame, which is what a stereo pair needs.
    ``world_frame`` applies to every ``pointcloud`` output.
    """

    captures: dict[str, list[str]]
    world_frame: bool = False


class CameraWorldPoseRequest(BaseModel):
    """Body of PUT /cameras/{id}/world_pose.

    ``position`` is ``[x, y, z]`` (stage units), ``orientation`` a scalar-first
    ``[w, x, y, z]`` quaternion; either may be null to leave it untouched.
    ``camera_axes`` is one of ``world``/``ros``/``usd``.
    """

    position: list[float] | None = None
    orientation: list[float] | None = None
    camera_axes: str = "world"


class CameraLocalPoseRequest(BaseModel):
    """Body of PUT /cameras/{id}/local_pose -- parent-relative pose.

    Like :class:`CameraWorldPoseRequest` but with ``translation`` in place of
    ``position``.
    """

    translation: list[float] | None = None
    orientation: list[float] | None = None
    camera_axes: str = "world"


class CameraResolutionRequest(BaseModel):
    """Body of PUT /cameras/{id}/resolution -- ``[width, height]`` in pixels."""

    width: int
    height: int


class CameraFloatValueRequest(BaseModel):
    """Body of the single-float camera setters (focal length, focus distance,
    lens aperture/fStop, frequency)."""

    value: float


class CameraApertureRequest(BaseModel):
    """Body of PUT .../horizontal_aperture or .../vertical_aperture (stage units).

    ``maintain_square_pixels`` keeps the paired aperture in sync so pixels stay
    square.
    """

    value: float
    maintain_square_pixels: bool = True


class CameraClippingRangeRequest(BaseModel):
    """Body of PUT /cameras/{id}/clipping_range (stage units). Either field null
    leaves that bound unchanged."""

    near_distance: float | None = None
    far_distance: float | None = None


class CameraStringValueRequest(BaseModel):
    """Body of the string-valued camera setters (projection mode, stereo role,
    lens distortion model)."""

    value: str


# -- Surface (suction) grippers (device registry, analogous to articulations) --


class CreateSurfaceGripperRequest(BaseModel):
    """Body of PUT /surface_grippers -- register (and bind) one suction gripper.

    ``prim_path`` is the gripper prim itself or any ancestor of it -- usually the
    gripper asset's root, which is also the prim assemble_robot attaches to an arm.
    The ``IsaacSurfaceGripper`` prim is found by searching that subtree.

    A suction gripper has no URDF representation, so there is no ``urdf_path``
    counterpart to the articulation route. When no prim is at ``prim_path`` yet, the
    gripper is loaded from ``usd_path``, a prepared USD asset that is referenced onto
    ``prim_path``, or from ``asset_info``, an asset store asset the bridge downloads into
    its cache once and references the same way. At most one may be given; a prim
    that is already in the stage is used as it is, both are ignored and nothing is
    downloaded. Fails with 404 when ``asset_info`` names no asset store asset and 502
    when its download fails.
    """

    prim_path: str = Field(min_length=1)
    usd_path: str | None = None
    asset_info: FetchAssetRequest | None = None


class GripperActionRequest(BaseModel):
    """Body of POST /surface_grippers/{id}/close or .../open.

    ``asynchronous`` true issues the command and returns immediately, before the
    gripper has acted on it -- so the status in the response is still the previous
    one and the client decides when the grip is done. False (the default) blocks
    until the gripper has settled and reports what it ended up holding.
    """

    asynchronous: bool = False


class AxisLimit(BaseModel):
    """A lower and upper bound on one axis."""

    minimum: float
    maximum: float


class AxisLimits(BaseModel):
    """Bounds per axis. An axis left null/omitted is not touched."""

    x: AxisLimit | None = None
    y: AxisLimit | None = None
    z: AxisLimit | None = None


class SurfaceGripperPropertiesRequest(BaseModel):
    """Body of PATCH /surface_grippers/{id}/properties. Any field left null is
    not touched.

    ``coaxial_force_limit`` and ``shear_force_limit`` are the loads (newtons) that
    break a grip along and across the gripper's forward axis;
    ``max_grip_distance`` is how far (meters) it reaches for a surface;
    ``retry_interval`` is how long (seconds) a close keeps trying before giving up
    on the cups that found nothing; ``forward_axis`` (``X``/``Y``/``Z``) is the
    axis it grips along.

    ``rotation_limits`` (degrees) and ``translation_limits`` (meters) are how far a
    gripped object may swivel and slide once held. USD stores them on each of the
    gripper's attachment points rather than on the gripper, so setting them here
    writes the same limits to all of them; PATCH .../attachment_points gives
    individual attachment points different limits.
    """

    coaxial_force_limit: float | None = None
    shear_force_limit: float | None = None
    max_grip_distance: float | None = None
    retry_interval: float | None = None
    forward_axis: str | None = None
    rotation_limits: AxisLimits | None = None
    translation_limits: AxisLimits | None = None


class JointLocalPose(BaseModel):
    """One of a joint's two local frames: where the joint sits on that body.

    ``translation`` is ``[x, y, z]`` in meters and ``rotation`` XYZ Euler degrees,
    the same pair :class:`Transformation` uses. Either may be null to leave it
    untouched -- which is why this is its own model rather than a
    :class:`Transformation`, whose omitted fields mean identity.
    """

    translation: list[float] | None = None
    rotation: list[float] | None = None


class AttachmentPointPropertiesRequest(BaseModel):
    """Body of PATCH /surface_grippers/{id}/attachment_points.

    An attachment point is one of the D6 joints a suction gripper grips with -- one
    per cup. ``joint_paths`` selects which to write, defaulting to all of them; any
    other field left null is not touched.

    The Z axis translation drive's ``stiffness`` and ``damping`` govern how firmly a
    gripped object is pulled in along the forward axis; ``rotation_limits``
    (degrees) and ``translation_limits`` (meters) how far it may then swivel and
    slide; ``clearance_offset`` (meters) how far ahead of the cup the search for a
    surface begins; ``forward_axis`` (``X``/``Y``/``Z``) which way it looks.

    ``local_pose_0`` and ``local_pose_1`` are the joint's frames on its two bodies.
    They normally come from assembly rather than by hand -- attaching the gripper to
    an arm re-parks every attachment point and recomputes ``local_pose_1`` to match.

    ``clearance_offset`` and ``forward_axis`` are read when the gripper starts, so a
    change to either applies from the next Stop+Play rather than immediately.
    """

    joint_paths: list[str] | None = None
    local_pose_0: JointLocalPose | None = None
    local_pose_1: JointLocalPose | None = None
    z_axis_translation_drive_stiffness: float | None = None
    z_axis_translation_drive_damping: float | None = None
    rotation_limits: AxisLimits | None = None
    translation_limits: AxisLimits | None = None
    clearance_offset: float | None = None
    forward_axis: str | None = None


# -- Lidars (device registry, analogous to cameras) --------------------------


class CreateLidarRequest(BaseModel):
    """Body of PUT /lidars -- register (and bind) one legacy PhysX lidar.

    Creates the ``RangeSensorSchema.Lidar`` prim at ``prim_path`` if none
    exists yet. Angles/resolution are degrees, range is stage units,
    ``rotation_rate`` is Hz (``0`` = instantaneous full-sweep lidar).
    ``data_types`` is the set of outputs to produce (default
    ``["point_cloud"]``); each must be a supported lidar data type, and
    ``"semantic"`` additionally requires per-hit semantics to be enabled.
    """

    prim_path: str = Field(min_length=1)
    min_range: float = 0.4
    max_range: float = 100.0
    horizontal_fov: float = 360.0
    vertical_fov: float = 30.0
    horizontal_resolution: float = 0.4
    vertical_resolution: float = 4.0
    rotation_rate: float = 20.0
    high_lod: bool = False
    draw_points: bool = False
    draw_lines: bool = False
    yaw_offset: float = 0.0
    data_types: list[str] | None = None


class LidarCaptureRequest(BaseModel):
    """Body of POST /lidars/{id}/capture -- pump one frame and read outputs.

    ``data_types`` selects which of the lidar's bound outputs to return;
    ``None`` returns them all.
    """

    data_types: list[str] | None = None


class LidarWorldPoseRequest(BaseModel):
    """Body of PUT /lidars/{id}/world_pose.

    ``position`` is ``[x, y, z]`` (stage units), ``orientation`` a
    scalar-first ``[w, x, y, z]`` quaternion; either may be null to leave it
    untouched.
    """

    position: list[float] | None = None
    orientation: list[float] | None = None


class LidarLocalPoseRequest(BaseModel):
    """Body of PUT /lidars/{id}/local_pose -- parent-relative pose.

    Like :class:`LidarWorldPoseRequest` but with ``translation`` in place of
    ``position``.
    """

    translation: list[float] | None = None
    orientation: list[float] | None = None


class LidarFloatValueRequest(BaseModel):
    """Body of the single-float lidar setters (range, fov, resolution,
    rotation rate, yaw offset)."""

    value: float


class LidarBoolValueRequest(BaseModel):
    """Body of the single-bool lidar setters (high lod, draw points/lines,
    enable semantics)."""

    value: bool


# -- Conveyors (device registry, analogous to articulations) -----------------


class CreateConveyorRequest(BaseModel):
    """Body of PUT /conveyors -- register (and bind) one conveyor belt.

    ``prim_path`` is the conveyor asset's root, the belt rigid body itself, or any
    prim in between; the belt is found by walking up to the nearest rigid body and,
    failing that, down to the first one. The belt has to be provisioned in the stage
    already -- carrying a ``PhysxSurfaceVelocityAPI`` with a non-zero velocity, or
    driven by an ``IsaacConveyor`` node -- because its travel direction is read from
    the scene rather than sent here.

    ``cargo_root`` is the prim whose rigid bodies are woken when the belt starts.
    PhysX leaves sleeping bodies out of the contact solve, so a belt cannot pick up
    cargo that came to rest while it was stopped. Null wakes nothing; narrow it to
    the prims the belt actually carries, since waking a whole warehouse costs a pass
    over every prim in it.
    """

    prim_path: str = Field(min_length=1)
    cargo_root: str | None = None


class ConveyorVelocityRequest(BaseModel):
    """Body of POST /conveyors/{id}/start -- run the belt.

    ``velocity`` is a signed speed along the belt's authored travel direction, in
    meters per second (radians per second for a curved belt). A negative value
    reverses the belt. Null runs it at the speed its scene authored.
    """

    velocity: float | None = None


# -- Lightbeam sensors (device registry, analogous to lidars) ---------------


class CreateLightBeamRequest(BaseModel):
    """Body of PUT /lightbeams -- register (and bind) one lightbeam sensor.

    ``prim_path`` has to name an existing ``IsaacLightBeamSensor`` prim: a
    lightbeam's placement and aim are the whole sensor, so unlike a lidar the bridge
    does not create one. Registering it enables the sensor if the scene left it
    disabled, because a disabled sensor never reports a hit; POST .../pause switches
    it off again.
    """

    prim_path: str = Field(min_length=1)


class LightBeamConfigurationRequest(BaseModel):
    """Body of PATCH /lightbeams/{id}/configuration -- set the beam layout and range.

    Fields left null are untouched. ``num_rays`` above one spreads the beams evenly
    over ``curtain_length`` meters along the curtain axis, which is what lets the
    sensor detect an object of unknown height. The axes are XYZ vectors in the
    sensor's own frame. ``min_range`` is a blind zone the beams start beyond, so an
    object closer than it is not seen; ``max_range`` is both the furthest an object
    is seen and the distance an unbroken beam reports.
    """

    num_rays: int | None = None
    curtain_length: float | None = None
    forward_axis: list[float] | None = None
    curtain_axis: list[float] | None = None
    min_range: float | None = None
    max_range: float | None = None
