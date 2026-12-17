# Changelog
## [0.12.6] - Unreleased

## [0.12.5]
### Changed
- Every **Add Pose** entry checks that the Telekinesis Isaac Sim Server answers first. While it
  cannot be reached, or after **Disconnect**, choosing one shows a warning saying how to connect
  and does nothing else: From Joint Positions and From TCP no longer open their windows.
- Typing on a dropdown of the **Add** windows (Source, Manufacturer or group, Model, and Add
  Tool's Tool Type), its list open or closed, selects an entry as in a Windows dropdown: `u`
  selects the next entry starting with U, e.g. Universal Robots, and keys typed within a second
  of each other add up to a prefix, e.g. `ur1`. Selecting closes an open list, which opens next
  scrolled to the selected entry.

### Fixed
- **Add Pose ▸ From Tool** teaches the robot's `tool_base` TCP again for every tool. On a tool with
  its own TCP frame, a prim whose name starts with `tcp` such as `tcp_gripper`, it placed a hidden
  TCP named after that frame and taught it instead. That frame now only places the ghost's gizmo:
  a `xformOp:translate:pivot` op on the ghost, so it is moved and rotated about where the tool
  works. **Convert to Tool Pose** places the gizmo the same way. Poses and TCPs taught by 0.12.3
  and 0.12.4 are not changed; pick `tool_base` as the pose's `active_tcp` in the Property window
  to make such a pose teach the tool base.
- Teaching, selecting or solving a pose after the Telekinesis Isaac Sim Server restarted, or in a
  stage saved during an earlier server run, no longer fails with "The Telekinesis Isaac Sim
  Server no longer has this robot": a stored `telekinesis:robot:id` the server does not have is
  replaced by loading the robot again, as Connect does.
- **Add Robot ▸ Auto-calculate Placement** no longer moves the robot along +X by its own width
  on every press. The preview ghost counted as a robot already on the stage, so the robot was
  parked clear of its own ghost. While an Add window shows a ghost, `GET /stage/motion-groups`
  no longer lists it either.
- The **Telekinesis Properties** section shows the robot of a pose (`robot`), of a TCP
  (`tcp:robot`) and of an assembly (`assemblyRobot`) as a read-only path. It offered Kit's
  relationship editor, and retargeting a pose there left its joints and TCP those of the old
  robot, so Move to drove the new robot with them.
- **Add Mesh** lists the asset store's attachments again: the RealSense tilted and regular mounts.
  The local `assets_index.json` had lost its `usd/attachments` category. It also gains the SCHUNK
  EGU 60 gripper and the props, mounts, tables, calibration boards and Vention part it was missing.

## [0.12.4] - 2026-12-10
### Added
- The **Read IO** and **Write IO** Action Graph nodes (`telekinesis.isaacsim.bridge.ReadIO` and
  `telekinesis.isaacsim.bridge.WriteIO`, category *Telekinesis*). Each time **Exec In** executes,
  Read IO outputs the selected IO's value and Write IO sets the IO to the input of its value type,
  as `PUT /articulations/{id}/ios/values` does; both then execute **Exec Out**.
- The **Telekinesis Properties** section of the Property window, above Raw USD Properties. It
  lists the `telekinesis:` properties of the selected prim, e.g. a robot, a TCP, a pose or a
  registered device, and is shown when one such prim is selected. Each is labelled without the
  `telekinesis:` prefix, e.g. `pose:active_tcp`, and floating-point arrays such as
  `pose:joint_positions` are shown with 5 decimals, as the Transform section shows numbers; the
  stored values keep every digit. On a pose it starts with the
  robot, `active_tcp` and `active_tcp_pose_in_base_frame`. `active_tcp` is a dropdown of the robot's
  default TCP and the TCPs it has, such as `tool_base` once Add Tool placed it. Picking one keeps
  the pose's joints and moves the pose's origin to where that TCP is for them, so
  `active_tcp_pose_in_base_frame` becomes that TCP's pose. A ghost, of the tool or of the whole
  robot, keeps its look and place; a frame pose's arrows move with the origin.
- **Add Tool** loads a parallel gripper of your own from its URDF or USD file. A new **Source**
  dropdown picks **Asset Store** (the Manufacturer and Model dropdowns, as before) or **File**, which
  shows a **File** row with **Browse...** instead. A `.urdf`, `.usd`, `.usda` or `.usdc` file is
  previewed, placed with **Auto-calculate Placement** or Position and Rotation, assembled onto the
  robot at its base link and given the `tool_base` TCP, exactly as an asset store parallel gripper
  is. Its prim is named after the file. Depends on `omni.kit.window.filepicker`.
- **Add Tool** also loads a suction gripper of your own. With **Source** set to **File**, a new
  **Tool Type** row picks **Parallel Gripper** (the default) or **Suction Gripper**. A suction
  gripper loads from a `.usd`, `.usda` or `.usdc` file that holds an Isaac Sim Surface Gripper
  (an `IsaacSurfaceGripper` prim and its attachment points), and is registered, assembled and
  given the `tool_base` TCP exactly as an asset store suction gripper is. A URDF chosen as a
  suction gripper is refused before anything loads, since a URDF cannot describe a Surface
  Gripper. A welding gun of your own is not offered.
### Changed
- The pose tags `telekinesis:pose:tcp` and `telekinesis:pose:pose_in_base_frame` are renamed
  `telekinesis:pose:active_tcp` and `telekinesis:pose:active_tcp_pose_in_base_frame`. A pose that
  stores an old name is given the new one when its stage is opened. `GET /teaching/poses` is
  unchanged: it still returns `tcp` and `pose`.
- Robot IOs: every registered articulation has a generic set of IOs, large enough for any
  supported controller, instead of the eight inputs and outputs of a Universal Robots controller
  (now `DI0`-`DI23` and `DO0`-`DO23`). It does not model a specific controller, so it also
  accepts IOs a given real controller lacks.
### Fixed
- A robot takes one gripper. `POST /articulations/{id}/assemble_robot` with a second gripper on a
  robot that already has one now returns 409, naming the gripper to delete first, and **Add Tool**
  refuses it before loading anything. Before, the second assembly replaced the record of the
  first, whose articulation could then never be rebound: Isaac Sim logged "Pattern '...' did not
  match any articulations" and an `is_homogeneous` traceback on every frame. Deleting the gripper
  from the stage still frees the robot for another.
- Assembling an articulated gripper, from **Add Tool** or `assemble_robot`, while the timeline
  plays no longer leaves it unmerged. The assembly now starts only once the timeline's stop has
  landed, and the arm is bound only once `RobotAssembler` has merged its assembly layer into the
  stage. Before, the reset of a late stop could be written into the assembly layer, and the arm
  could be bound before the merge: the gripper's joints were then in no articulation, Isaac Sim
  logged "failed to find internal joint object for PhysxMimicJointAPI", and the assembly failed
  with "unknown joint name(s) ['finger_joint']".

## [0.12.3] - 2026-12-04
### Added
- Robot IOs: every registered articulation has the bool IOs of a simulated control box, inputs
  `DI0`-`DI7` and outputs `DO0`-`DO7` (the names Synapse's `robot.io` uses), read and written through
  `GET /articulations/{id}/ios/description`, `GET /articulations/{id}/ios/values` and
  `PUT /articulations/{id}/ios/values`. The values are held in memory, not in USD.
- The **On IO Change** Action Graph node (`telekinesis.isaacsim.bridge.OnIOChange`, category
  *Telekinesis*) fires **Change** and outputs the new value each time the selected IO of the
  selected robot changes. The extension now depends on `omni.graph` and `omni.graph.action`.
- Cameras in the asset store: IDS U3-36L0XC-C, IDS U3-36P0XCP-C-HQ, SensoPart VISOR V20 XE
  (medium field of view), Zivid 2 M70 and RealSense D435i, as bundles under
  `usd/cameras/<manufacturer>/`.
### Changed
- **Add Pose ▸ From Tool** on a tool with its own TCP frame, a prim whose name starts with `tcp`
  such as `tcp_gripper` (the first in stage order when there are several), teaches that frame
  instead of the tool's base: the pose places a hidden TCP of the robot named after the frame,
  created under the default TCP or moved onto the frame first, and its origin and gizmo stand at
  the frame. `telekinesis:pose:tcp` holds that name. Tools without such a frame, such as the
  Robotiq Hand-E, still teach `tool_base`. Synapse's `attach_tool` adds only `tool_base`, so a
  program adds the frame's TCP with `add_tcp`.
- The asset store's RealSense D405 is a new bundle, `usd/cameras/RealSense/RealSense_D405.zip`. The
  previous `D405.zip` was about 22% oversized, sat 2.3 m from its root and placed the cameras
  at the housing's front centre instead of at the left imager. The old file stays where it is.
### Fixed
- The Add Camera window lists cameras again. The local `assets_index.json` filed the D405 under
  `usd/cameras/RealSense`, but the asset store reads a category's entries from `usd/cameras`, so the
  window found no cameras.

## [0.12.2] - 2026-12-01
### Changed
- `PUT /articulations` with an `asset_info` naming a robot arm answers 422 when the prim is already
  in the stage and stores a different robot class name (`telekinesis:robot:class_name`). Before,
  the request bound the other robot, so a client for an Epson CX4 at `/World/ur10e` drove the
  UR10e with the Epson's kinematics. Prims without a stored class name are bound as before.
- The Telekinesis Isaac Sim Server window connects when it is opened, and its button reads
  **Disconnect** while connected and **Connect** otherwise. Before, the button always read
  **Connect** and the status only told whether the server answered. **Disconnect** turns the
  status red and stops the bridge from sending requests to the server until **Connect**: poses
  are not solved meanwhile, and Add Pose From Joint Positions is locked. Reopening the window
  after **Disconnect** leaves it disconnected. The status now follows every request the bridge
  sends to the server, so a server that stops turns it red without reopening the window.
- The Telekinesis Isaac Sim Server window no longer has a Robots line. A robot that fails to load
  on **Connect** is notified as a warning instead.
### Fixed
- Add Camera listed no cameras, and `GET /asset_library/cameras` answered 404: the local
  asset index filed the RealSense D405 under `usd/cameras/RealSense` instead of `usd/cameras`. It
  is now listed as manufacturer `RealSense`, model `D405`.

## [0.12.1] - 2026-11-30
### Added
- `PUT /simulation/speed` takes `frames_per_second`, which sets every clock that paces a frame to
  one rate with Isaac Sim's `RenderingManager.set_dt`: the run-loop rate limit (turned on), the
  timeline's target frame rate and time codes per second, the loop runner's fixed step, and
  Fabric's default simulation period. It also sets the physics minimum frame rate to match, so the
  simulation runs in real time while Isaac Sim reaches that frame rate. `time_codes_per_second`
  then sets the timeline rate alone, to run the simulation faster or slower than real time.
### Changed
- **Move to** in the Teaching Tool Bar is drawn in the Telekinesis blue (`#41d1ff`, as the
  placement hint) with dark text, and keeps that colour on hover and press.
- While following, **Move to** is disabled and faded.

## [0.12.0] - 2026-11-30
### Changed
- The routes that change no stage data moved out of `/stage`; the old paths are removed:
  `PATCH /stage/simulation/timeline/{action}` is `PATCH /simulation/timeline/{action}`,
  `GET /stage/simulation` is `GET /simulation`, and `PUT /stage/viewport/guides` is
  `PUT /viewport/guides`. Bodies and responses are unchanged. The `/stage/physics/...` routes,
  which author the stage's physics scenes, stay.
- **Add Pose ▸ From Tool** teaches the tool's base instead of the default TCP: the pose places
  the robot's `tool_base` TCP and its ghost's origin is the tool base. With the Synapse robot's
  `active_tcp` set to `tool_base`, a tool that sits differently on the real flange is corrected
  by the `transform` given to `attach_tool` and the taught poses stay valid. Poses taught
  earlier keep placing the default TCP.
- **Add Pose ▸ From Joint Positions** always makes a pose of the default TCP, also when opened on
  a TCP, so a change to the tool or a TCP never solves it again.
- Every new pose stores `telekinesis:pose:tcp`, the default TCP's name for a pose of the default
  TCP, so `GET /teaching/poses` returns `tcp` as a name; it is `null` only for poses taught
  earlier. A pose of the default TCP is not solved again when one of the robot's TCPs changes.
- A TCP may share its name with a marker under the Synapse active-TCP marker group
  (`<mount link>/tcp/<name>`), which is no frame of the robot.
- The bridge connects to the Telekinesis Isaac Sim Server at its new address,
  `http://127.0.0.1:6000/telekinesis-isaacsim-server/v1` (was port 8770, prefix `/api/v1`).
  Route paths and bodies are unchanged.
- A TCP's and a frame pose's red/green/blue axis arrows are one `Mesh` at `<prim>/frame`,
  coloured per face by `primvars:displayColor`, in place of an `X`/`Y`/`Z` Xform each holding a
  `Shaft` cylinder and a `Head` cone, and the `Looks` scope with their materials. TCPs and poses
  created earlier keep the old arrows.
- The robot drawn reaching a selected frame pose now carries its tool, so the gripper shows
  where the frame pose puts it; for a ghost pose, the ghost still is the tool.

### Added
- Right-click a ghost pose → **Telekinesis Isaac Sim Bridge ▸ Convert to TCP Pose**
  opens a window with a **TCP** dropdown (default TCP or a TCP of the robot, starting at the
  pose's own) and turns the pose into a frame pose of the picked TCP. Right-click a frame pose →
  **Convert to Tool Pose** turns it into a pose of `tool_base` shown as a ghost of
  the tool, as Add Pose ▸ From Tool makes, placing `tool_base` first if the robot has none.
  Both keep the robot's joints for the pose: the pose moves to where the new TCP is for them,
  and stores the new TCP and pose in the base frame, keeping its path and solution. A ghost of
  the whole robot (From Joint Positions) converted to a frame and back becomes a ghost of the
  tool alone. With several poses selected, both entries are shown and convert every selected
  pose (to frames only when they belong to one robot); a pose that fails stays as it was.
- **Add TCP** closes its window once the TCP is added; it stays open when adding fails.
- The placement gizmo of **Add Robot**, **Add Tool**, **Add Mesh**, **Add TCP** and
  **Add Pose ▸ From Tool** snaps like Kit's own gizmo: with snapping on and a snap provider
  (Surface, Prim or Grid) selected in the viewport's snap toolbar, dragging its center square
  moves the placement to what the provider finds under the cursor, turned to the surface when
  Conform to target is on. Dragging an axis or a plane does not snap.
- `GET /simulation/speed` reports what decides how fast the simulation runs: the run-loop,
  player and renderer settings, the timeline's time codes per second, each physics scene's steps
  per second and whether the viewport renders, with `update_hz` and `simulation_rate` (simulated
  seconds per second of wall clock) measured over up to one second. `PUT /simulation/speed`
  changes them: the run-loop, player, renderer, asynchronous rendering, play-time throttling and
  render mode settings, the timeline rate, the physics step rate and viewport rendering.
  Both take `measure=false` to return at once without the measured speed.
  `/app/player/useFastMode` is set on the timeline as well, which otherwise brings its own
  value back on the next play.
- **Add Tool** places a hidden TCP named `tool_base` at the attached tool's base, under the
  robot's default TCP, and moves it when another tool is attached. **Add Pose ▸ From Tool**
  places it first for a robot without one, e.g. one whose tool a program attached. The TCPs
  **Add TCP** creates stay visible.
- Right-click a robot → **Telekinesis Isaac Sim Bridge ▸ Add Pose ▸ From Joint Positions** opens a
  window with a slider and a value field per robot joint, clamped to the joint limits. The robot
  and its tool are drawn see-through at those joints, and **Add** creates a pose at the default
  TCP for those joints, storing them as its solution. The pose's ghost is the whole robot at
  those joints together with its tool, if it has one. The new pose is hidden unless **Pose
  Visible After Add** is checked. While the Telekinesis Isaac Sim Server cannot be reached, the
  joints and **Add** are locked and a yellow notice says how to start and connect it; they
  unlock once a request reaches the server, e.g. **Connect**.
- Every pose stores itself in its robot's base frame as `telekinesis:pose:pose_in_base_frame`
  (`[x, y, z, rx, ry, rz]`, metres and extrinsic XYZ Euler degrees, the `pose` of
  `GET /teaching/poses`), written when it is created and whenever it moves, so the values can be
  read in the Property window. Poses taught with an earlier version get it when their stage is
  opened.
- `examples/scenes/pick_and_place_scene.py` also creates the quickstart scene's taught poses
  (`pick_pose`, `pick_pose_01`, `pick_pose_02`, `start_place_pose`) as Add Pose ▸ From Tool
  leaves them, and stores the robot's `telekinesis:robot:base_frame`, so
  `examples/ur10e_hande_teach_pick_place.py` runs on the generated scene.
- Right-click a robot → **Telekinesis Isaac Sim Bridge ▸ Add TCP** adds a TCP: an Xform with
  red/green/blue X/Y/Z arrows under the robot's default TCP frame (e.g. `tool0`), at an entered
  offset from it in metres and XYZ Euler degrees, the offset Synapse's `add_tcp` takes. A preview
  of the arrows follows the entered offset while the window is open, with the Add windows'
  move/rotate gizmo on it to drag the offset. The TCP is tagged
  `telekinesis:tcp:robot` and can be moved with the gizmo or the Property window. Adding one does
  not need the Telekinesis Isaac Sim Server once the robot stores its default TCP.
- Right-click a robot or one of its TCPs → **Telekinesis Isaac Sim Bridge ▸ Add Pose ▸ From
  TCP** opens a window with a **TCP** dropdown and a red/green/blue frame to drag with the
  move/rotate gizmo, entered in the robot's base frame and starting where the picked TCP stands.
  The robot and its tool are drawn see-through reaching the frame with the picked TCP, solved
  whenever the frame or TCP changes, and a line above **Add** says whether it is reachable.
  **Add** creates a pose of that TCP shown as the frame's red/green/blue arrows, an Xform named
  `<tcp>_Pose`, which is not tinted by reachability.
- The Telekinesis Isaac Sim Server gets a robot's TCPs (`PUT /robots/{robot_id}/tcps`) whenever
  the robot is loaded there, e.g. on **Connect**, and again whenever a TCP is created, moved,
  renamed or deleted.
- Right-click a TCP → **Add Pose ▸ From Tool** teaches a pose for that TCP: the pose is placed
  at the TCP, named `<tcp>_Pose`, stores `telekinesis:pose:tcp`, and is solved for that TCP,
  also after the TCP moves. `GET /teaching/poses` returns each pose's `tcp`.
- Asset Store robots store their default TCP as `telekinesis:robot:default_tcp`, from the new
  `default_tcp` field of the asset index; loading a robot on the server stores it too.
  `examples/scenes/pick_and_place_scene.py` writes it.
- **Teaching Tool Bar**, a row docked under the viewport: it opens when one pose is selected, and
  from **Telekinesis Isaac Sim Bridge ▸ Teaching Tool Bar**, and hides when anything else is
  selected. It shows the pose's robot, the TCP the pose is solved for (the TCP the pose places, or
  the robot's default TCP for an older pose), a dropdown of the robot's poses that selects the
  picked one, a **Move to** button, a **Follow** button, and a settings button opening the
  motion command (Joint P2P or Line), a joint speed in degrees per second for Joint P2P (40 to
  start with, 1 to 180) and a TCP speed in millimetres per second for Line (200 to start with, 1
  to 1000).
- **Move to** in the Teaching Tool Bar: holding it moves the pose's robot from its current joints
  to the pose along a motion the Telekinesis Isaac Sim Server plans, played by simulation time,
  and holds the end until the robot reaches it; releasing it stops the robot where it is. A
  robot that stops short of the pose, e.g. blocked by an obstacle, stays where it stopped and a
  warning in the log says so; the motion is not checked for collisions. Both motion commands
  plan to the pose's current place for its TCP, after any TCP change is given to the server:
  - **Joint P2P** moves all joints together. The target joints are solved with the search
    starting from the robot's current joints
    (`POST /robots/{robot_id}/plan_cartesian_trajectory_in_joint_space`); for a pose taught
    From Joint Positions they are the joints it stores
    (`POST /robots/{robot_id}/plan_joint_trajectory`), after a running solve of the pose, and
    such a pose that is out of reach or whose last solve failed is refused with a warning.
  - **Line** moves the TCP along a straight line
    (`POST /robots/{robot_id}/plan_cartesian_trajectory`), and is refused with a warning when
    the line has no continuous joint solution.

  It starts a simulation that is not playing, and binds the robot again after the simulation was
  stopped and played. Needs the Telekinesis Isaac Sim Server version with the `plan_*` routes.
- **Follow** in the Teaching Tool Bar, a link/unlink icon next to Move to: clicking it moves the
  pose's robot to the pose as Move to does, and again whenever the pose was moved and has stayed
  still for 0.1 s, with the tool bar's settings of that moment, finishing a running move first.
  While following, Move to is disabled and reads **Following**, and selecting another pose
  follows that pose. Clicking it again, or selecting anything other than one pose, stops the
  robot where it is.
- Poses taught **From Joint Positions** store `telekinesis:pose:joint_positions_chosen` (`true`),
  so Move to drives to their joints as they are.

### Changed
- TCP markers placed by `PUT /articulations/{articulation_id}/tcp` carry a translate and a
  rotateXYZ op instead of one matrix op, and show their axes as red/green/blue arrows (cylinder
  and cone) in the default purpose instead of guide cylinders, so they are drawn without turning
  the viewport's guides on, and also in camera images.
- The robot drawn reaching the selected pose is the see-through blue of the Add window previews
  instead of purple.
- The bridge's message for an unreachable Telekinesis Isaac Sim Server names the
  `telekinesis-isaacsim-server` command instead of a `fastapi run` command line.

### Fixed
- The bridge listens again when Windows closes its port under it. A client that resets a
  connection the server is accepting (a client process that was killed) made asyncio log
  "Accept failed on a socket" (`WinError 64`) and close the listening socket; every later
  request was refused until the extension was reloaded. The server now reopens the port
  within a second and logs a warning.
- A robot added with Add Robot where it would overlap a robot already in the stage is moved
  along +X clear of it again, inside its new `<model>_assembly`, instead of being loaded into
  the other robot. Loading an asset now parks it clear of the robots beside any prim it lies
  in, not only of those beside the asset itself, so the robots of the neighbouring assemblies
  count.
- `examples/scenes/pick_and_place_scene.py` stands the UR10e on the table's base plate instead of
  7 mm above it, and mounts the Hand-E 9.8 mm above the flange instead of 14 mm, as in the
  quickstart scene assembled in the GUI.
- **Add Pose** no longer appears in the right-click menu of a prim that is part of no robot;
  **Add Pose ▸ From Tool** appears only for a robot carrying a tool.

## [0.11.1] - 2026-11-23
### Changed
- The Telekinesis Isaac Sim Server window checks the server each time it is opened, not only on
  **Connect**, so a server stopped since the last Connect shows as disconnected. Its status is
  either a green **Connected** or a red **Disconnected**, without the error text; a robot that
  fails to load on Connect is reported in the Robots line.
- Poses are no longer called ghost objects. `GET /teaching/ghost-objects` is now
  `GET /teaching/poses`, and likewise its `/sources`, `POST`, `DELETE` and `/export` routes. A
  pose stores `telekinesis:pose:robot`, `telekinesis:pose:joint_names`,
  `telekinesis:pose:joint_positions` and `telekinesis:pose:reachable` instead of the
  `telekinesis:ghost:*` properties, so a stage saved with 0.11.0 poses needs them taught again.
- `examples/ur10e_hande_ghost_pick_place.py` is now `examples/ur10e_hande_teach_pick_place.py`. It
  picks at the poses named `pick_pose*` and places the objects in a row from `start_place_pose`.
- A reachable pose's ghost is tinted the Add Tool preview's blue (`#41d1ff`) instead of green;
  an unreachable one stays red. A pose saved before turns blue when it is next solved.
- Loading a robot on the Telekinesis Isaac Sim Server also stores the link its Synapse class
  measures poses from as `telekinesis:robot:base_frame` on the robot prim. `GET /teaching/poses`
  reads it from there, so listing poses no longer needs the server once the robot stores it.
- `examples/scenes/pick_and_place_scene.py` stores the robot's Synapse class name, so the
  scene's robot can be loaded on the Telekinesis Isaac Sim Server for poses.

## [0.11.0] - 2026-11-19
### Added
- **Telekinesis Isaac Sim Bridge ▸ Telekinesis Isaac Sim Server** in the menu bar opens a window
  that connects the bridge to the Telekinesis Isaac Sim Server at `http://127.0.0.1:8770`. Its
  light is red until **Connect** is pressed, then green when the server answers and red with the
  reason when it does not; the server is checked only on Connect. Connect loads every robot of
  the stage on the server under a new id, stores the id on the robot prim as
  `telekinesis:robot:id`, deletes the server robots of their previous ids, and lists the loaded
  robots. A robot not loaded yet is loaded the first time a pose needs it, so Connect is only
  needed after the server restarts.
- An asset store robot arm loaded by Add Robot or `PUT /articulations` with `asset_info` stores its
  Synapse class name, in lowercase, as `telekinesis:robot:class_name` (for example
  `universalrobotsur10e` for `universal_robots/ur10e`). The server loads the robot as that class,
  and the bridge then stores the server's exact casing (`UniversalRobotsUR10E`). No robot model
  has to be picked.
- Right-click a robot (the robot, any part of it, its assembly or its tool) → Telekinesis Isaac
  Sim Bridge → **Add Pose ▸ From Tool** creates a pose shown as a ghost object: a see-through
  copy of the whole tool attached with Add Tool, standing where the tool is, named `<tool>_Pose`
  in a `poses` Xform beside the robot, and selected once created. A robot without a tool gets a
  notification saying to add one. The ghost's origin is the robot's default TCP, and it stores
  the robot's inverse-kinematics solution from the Telekinesis Isaac Sim Server as
  `telekinesis:ghost:joint_names` and `telekinesis:ghost:joint_positions` (radians), whether
  there is one as `telekinesis:ghost:reachable`, and its robot as the `telekinesis:ghost:robot`
  relationship. It is tinted green when the robot can reach it and red when it cannot. Ghost
  objects carry no physics and are saved with the stage; they need a stage in metres.
- A ghost object that is moved, directly or with a parent prim, is solved again once it has
  moved more than 1 mm or 0.01 rad, seeded with its stored solution so the arm keeps its
  configuration; a duplicated ghost is solved too. Its joints and tint follow the latest pose.
  Out of reach, it turns red and keeps its last solution. A solve that fails, e.g. because the
  server is not running, logs a warning and leaves the ghost unchanged.
- `GET /teaching/ghost-objects` lists the stage's ghost objects, optionally only those of the
  robot `robot_prim_path`: each with its name, prim path, robot, pose in the robot's base frame
  (the pose to move the robot's default TCP to, metres and extrinsic XYZ Euler degrees), stored
  joint solution in radians and whether it is reachable. It answers 422 when a robot stores no
  class name or the server no longer knows it, and 503 when the Telekinesis Isaac Sim Server
  cannot be reached.
- While one ghost object is selected and its robot can reach it, the robot is drawn see-through
  in overlay colour with every link where the ghost's solution puts it, so the arm
  visibly reaches the ghost; the overlay follows the ghost while it is dragged and disappears
  when the ghost is out of reach or no single ghost is selected. It lives in the session layer:
  never saved, not selectable, not listed in the Stage window. It needs the Telekinesis Isaac Sim
  Server's `POST /robots/{robot_id}/link_poses`.
- `examples/ur10e_hande_ghost_pick_place.py` picks objects at ghost objects named `PickPose_*`
  and places them at ghost objects named `PlacePose_*`, paired in name order, with the UR10e
  and its Hand-E.
- `PUT /articulations` that loads an asset store robot arm into a parent prim that does not exist
  yet, such as `/World/cr10_assembly/cr10`, builds that parent as the robot's assembly the way
  Add Robot does: an Xform targeting the robot through `telekinesis:assemblyRobot`. Grippers,
  cameras and meshes loaded into it move and delete with the robot, and Add Tool and Add Mesh on
  it attach to the robot. A robot requested where its parent exists, such as `/World/cr10`, loads
  as before.
- The articulation joint state (`joints_state`, `articulation_state` and every
  `stream_articulation_state` frame) reports `simulation_time`: the simulated seconds since the
  timeline last started playing. It advances only while physics steps and restarts from zero on
  stop and play, so a client can pace motion against the simulator instead of the wall clock.
  `timestamp` is unchanged.
- `examples/scenes/pick_and_place_scene.py` builds the quickstart's pick-and-place scene without
  the GUI, using only `pxr`: the sample scene with a UR10e on the Vention table, a Robotiq UR
  coupler and a Robotiq Hand-E, assembled and tagged as Add Robot, Add Mesh and Add Tool leave
  them. The bridge registers the robot and the gripper when the scene is opened, and the
  quickstart's pick-and-place example runs on it.

### Changed
- The bridge's right-click entries are at the top of the right-click menu, under **Telekinesis
  Isaac Sim Bridge**, instead of under **Create**. **Add Robot** is hidden when the right-clicked
  prim is part of a robot: the robot, a prim in it, or its assembly and anything in it.
- The menu bar tab is named **Telekinesis Isaac Sim Bridge** instead of
  **TelekinesisIsaacSimBridge**.

### Fixed
- Connecting an OnRobot RG2 or RG6 failed with `Failed to get DOF limits from backend` and left
  every other articulation unable to be read or driven. Isaac Sim's SimReady variant switcher
  overrode the gripper's `Physics` variant and re-applied the override when the bridge stored the
  device's id or driven joints on the prim, rebuilding the gripper and invalidating the physics
  view. `PUT /articulations` now pins the variant the asset itself selects into the stage's
  edit-target layer, saved with the stage, whenever the switcher has overridden it, so the switcher
  leaves the prim alone.
- `GET /articulations/{id}/driver_joint` reported a driver speed the joint cannot reach when the
  asset records a URDF speed above the speed PhysX enforces: the OnRobot RG6 reported its URDF's
  1.34 rad/s, while its firmware speed, 48.66 °/s (0.849 rad/s), is the PhysX limit. The reported
  `max_velocity` is now the lower of the two, so a client's speed scale matches what the joint
  does; a URDF speed below a lifted PhysX limit is still reported as before.
- A blocking surface gripper `close` could return `Closed` with an empty `gripped_objects`: the
  gripper component reports `Closed` a physics step before it lists what it holds. A close now
  counts as `Closed` only once `gripped_objects` is filled, so the response names the gripped
  objects.

## [0.10.2] - 2026-11-13
### Changed
- `assemble_robot` of an articulated gripper binds a physics material with static and dynamic
  friction 1.0 and `max` friction combine to each of the gripper's colliders that has no physics
  material of its own. Objects that were not prepared with `set_rigid_body` no longer slide out of
  the fingers at the PhysX default friction of 0.5. Colliders with an authored physics material
  keep it.
- Add Mesh also offers the library's couplers. Its first dropdown is named Group and lists each
  mesh under the last folder of its category (`attachments`, `couplers`) instead of its
  manufacturer.
### Fixed
- Fetching an asset store asset whose bundle is a single USD or mesh file, such as the couplers and
  props, failed with "is not a ZIP". Such a bundle is now stored as it is.
- A USD asset whose root prim is a Mesh, such as the Robotiq UR coupler, arrived as an Xform
  without geometry, so mounting it failed with "has no mass, colliders or extent". A loaded
  asset's prim now takes the type of the asset's root prim.
- Loading a robot, tool or mesh under a prop whose colliders are authored on Xforms, such as
  instanceable CAD parts, failed with `Invalid UsdGeomBoundable` after the asset was already in
  the stage; Auto-calculate Placement failed the same way. Such colliders now count, by the
  geometry below them, when the asset is lifted onto the prop.
- A `move_j` with `joint_speeds` and `max_efforts` on a stage that solves articulation contacts
  last pressed on an obstruction with a small force unrelated to `max_efforts`, so a gripper
  lost what it held. On such a stage the move now limits the joints' own position drives to
  `max_efforts`: the joints move with the drives' own response rather than at `joint_speeds`,
  and the limit stays until the next command to the device or a timeout. Stages that do not
  solve contacts last behave as before.
## [0.10.1] - 2026-11-12
### Changed
- Asset listings carry an `identifier` per entry (the bundle path below the category without
  `.zip`, e.g. `epson/cx4a601s`), and `fetch_asset` finds an entry by it or by its listed
  manufacturer and model. The local `assets_index.json` moved into the extension package.
### Removed
- The default-pose routes `GET`, `PUT` and `DELETE /prims/poses/default` and
  `POST /prims/poses/default/reset`, and the `telekinesis:default_pose` customData they stored on
  prims. The `PrimPathRequest` model went with them.
## [0.10.0] - 2026-11-10
### Added
- Registered devices are saved with the stage and restored when it is opened. Each device prim
  stores its id as `telekinesis:<kind>:id` (`articulation`, `surface_gripper`, `camera`, `lidar`,
  `lightbeam`, `conveyor`), plus what the bridge otherwise kept only in memory: an articulation's
  `driven_joints`, a camera's `resolution` and requested `frequency`, a lidar's `data_types`, and a
  conveyor's `cargo_root` and captured travel direction and speed. Opening a stage registers every
  stored device under its stored id before any request is served: surface grippers, articulations
  (an arm before a gripper merged onto it, and a suction gripper bolted onto an arm counted as
  assembled with it), cameras, lidars, lightbeams and conveyors. A lightbeam saved paused stays
  paused; a camera comes back running. A device that cannot be restored is logged and keeps its id
  for a later `PUT`. A copy of a device prim gets its own id when registered. `DELETE` of a device
  removes what its prim stores. Stages saved before store nothing and open as before.
### Changed
- Opening a stage that stores devices plays the timeline while they are restored and stops it
  again afterwards, unless it was already playing. Requests wait until the restore is done.
- An id handed out to a `PUT` that is refused with 400 is no longer handed to the next device, so
  ids can skip a number.
### Fixed
- After a stage was reopened, a gripper merged onto an arm drove all of its joints, mimic joints
  included, until a client narrowed it again. It now drives the joints it was narrowed to, or the
  driver joint `assemble_robot` picked for it.
- `assemble_robot` of a suction gripper already bolted onto the arm in a reopened stage ran the
  whole attach again; it now returns `already_assembled`.
- A conveyor saved while running in reverse came back with its travel direction flipped after the
  stage was reopened.
- A device whose prim was removed from the stage other than by its own `DELETE` route — in the
  Stage window, from a script, by renaming it, or with `DELETE /prims` — stayed registered, along
  with any assembly it took part in. A gripper deleted and added again at the same path got its
  old id back and was answered `already_assembled` by `assemble_robot`, which then assembled
  nothing. Such a device is now unregistered and its assembly forgotten.
- Removing a physics prim while the timeline played, as deleting an assembled gripper in the
  Stage window does, broke every articulation until the timeline was stopped by hand:
  `PUT /articulations` failed with 422 ("Failed to get DOF positions from backend"), and open
  `stream_joint_positions` and `stream_articulation_state` connections closed with an error. The
  bridge now restarts the timeline as soon as the prim is removed and rebinds every articulation;
  streams skip the frames in between.
- An arm whose merged gripper was removed, by any means including `DELETE /prims`, still listed
  the gripper's joints: `PUT /articulations` failed with 422 (`IndexError`) and moves failed. Its
  handle is now rebuilt.
- `GET /articulations/{articulation_id}/handles_initialized` reported true for an articulation
  whose physics view a prim removed during play had invalidated.

## [0.9.1] - 2026-11-06
### Added
- `PUT /articulations`, `PUT /surface_grippers` and `POST /stage/scene/reference` take an
  optional `asset_info` (`{"category", "manufacturer", "model"}`) in place of a file: the bridge
  downloads that asset store asset into its cache once and loads it. An articulation loaded this
  way gets the asset store's default joint configuration and mount link unless the request gives
  its own. Nothing is downloaded when a prim is already at the path; giving `asset_info` with a
  file is a 400. `uri` of `POST /stage/scene/reference` is now optional. The Add Robot, Add Tool
  and Add Mesh windows load through `asset_info` too.
- Right-click Create → Telekinesis Isaac Sim Bridge → Add Robot in the Stage panel and viewport
  opens a window to pick a robot (Manufacturer, Model) from the Telekinesis asset library and
  load it under the right-clicked prim, at `<model>_assembly/<model>`. The robot is registered
  as an articulation, as with `PUT /articulations`. The `<model>_assembly` Xform is placed at
  the window's Offset and Rotation (XYZ Euler degrees), read in the right-clicked prim's frame.
  Auto-calculate Placement fills them with where loading would park the robot: moved along +X clear of
  the robots beside it and lifted onto the colliders of the prop it stands in; the values stay
  editable. A robot that would stand inside a collider of the prop is still lifted onto it when
  added. The assembly holds what Add Tool and Add Mesh attach to the robot, so moving or
  deleting it takes them along. It targets the robot through the `telekinesis:assemblyRobot`
  relationship, so Add Tool and Add Mesh on the assembly, or on anything in it, attach to the
  robot. When the right-clicked prim is, or lies inside, a rigid body,
  the success message warns that the robot is fixed to that body.
- While the Add Robot, Add Tool, Add Mesh or Add Camera window is open, a see-through #41d1ff ghost of the
  selected model shows where Add will put it. It follows every change of the model, the
  Attaching Prim and the Position and Rotation fields: a tool, mesh or camera
  on a robot sits on its mount link at the entered offset. The ghost lives only in the session
  layer: it is never saved, cannot be selected, stays out of undo and takes no part in physics.
  Its first preview of a URDF model imports the URDF once. A model that cannot be previewed
  shows "No preview: ..." and can still be added. Add (with Auto-calculate Placement left of
  it in Add Robot, Add Tool and Add Camera) sits in a centered row set apart below the fields. The Position
  and Rotation are entered in one row of X, Y and Z fields each, aligned with the fields above.
  The Attaching Prim is the right-clicked prim and is read-only. All four windows open at the
  same size. Manufacturer and Model read None whenever a window opens, and picking a
  manufacturer sets Model back to None, so nothing is loaded until a model is picked.
- While the Add Robot, Add Tool, Add Mesh or Add Camera window previews a robot, a camera, or a
  tool or mesh on a robot, a move/rotate gizmo stands on the preview in the viewport. Dragging it
  enters the dragged pose in Position and Rotation, and typing in them moves the gizmo. It is
  drawn in the frame of what it places, not the world's, and moves along and turns about that
  frame's axes; it offers rotation while the viewport's Rotate tool (E) is selected
  and translation otherwise, and edits nothing in the stage: no saved changes, no undo entries.
  Nothing in the stage can be selected while one of these windows is open, so Kit's own gizmo
  never shows beside it. A highlighted note under Position and Rotation always says to
  press W to move and E to rotate, with the mouse over the viewport.
- Auto-calculate Placement in the Add Tool window enters the offset that stands the gripper in
  front of the robot's flange: its Z and X axes along the flange's, its base origin on the
  flange axis and its backmost point on the flange face. The flange is the robot's `tool0`
  under the mount link (Z out of the face), or the mount link itself when it has none. It
  assumes the gripper's +Z points from its base towards its fingers.
- The Add Robot, Add Tool, Add Mesh and Add Camera windows close when a stage is opened or closed.
- The Add Robot, Add Tool, Add Mesh and Add Camera windows close when Add is pressed and report progress
  and the outcome as notifications; an error stays until dismissed. Add is refused, with the
  window left open, when no model is selected or the Attaching Prim is not a prim in the stage.
  Every Add creates a new prim: a name already taken gets a numeric suffix.
- `GET /asset_library/{category}` lists the assets of a category (e.g. `robots/manipulators`)
  from both the bucket's `usd/` and `urdf/` trees: each manufacturer folder and the model ZIPs
  in it. A model found in both trees is taken from its USD bundle.
  `POST /asset_library/fetch` downloads an asset bundle into the bridge's local cache once and
  returns its entry with the local path of the bundle's main file (its URDF, or its USD, OBJ,
  GLB or glTF file).
- Add Robot uses an asset store entry's `simulation_mount_link` as the robot's mount link.
- Right-click Create → Telekinesis Isaac Sim Bridge → Add Tool loads a gripper.
  On a robot, it is loaded beside the robot (in its `<model>_assembly` Xform), outside any rigid
  body the robot stands in, and assembled onto the robot's mount link at the entered offset, as `assemble_robot` does;
  elsewhere it is only loaded. A robot that stores no mount link refuses the add before
  anything is loaded.
- Right-click Create → Telekinesis Isaac Sim Bridge → Add Mesh adds a mesh from `attachments`.
  On a robot, it is placed beside the robot (in its `<model>_assembly` Xform), outside any rigid
  body the robot stands in, and mounted on the robot's mount link at the entered offset, as `mount_prim` does; elsewhere it is
  added under the right-clicked prim as it is. A robot that stores no mount link refuses the
  add before anything is loaded.
- Right-click Create → Telekinesis Isaac Sim Bridge → Add Camera adds a camera from `cameras`
  (e.g. the RealSense D405) as a child of the prim it rides on, with no rigid body or joint
  of its own: the rigid body the right-clicked prim is or lies in (a robot link, or a mount
  fixed to one), else the robot's mount link when the right-clicked prim is a robot or its
  `<model>_assembly`, else the right-clicked prim. It follows that body while simulating
  and can be moved with the timeline stopped or playing. Position and Rotation are its pose
  in that prim's frame. Its meshes collide as convex hulls, as part of that body, and add
  to its mass unless the body sets its own, as a robot link does; a camera that is to weigh
  on the arm is mounted with `mount_prim` instead. The camera is not registered for
  capture; register its camera prim with `PUT /cameras` (`GET /cameras/discover` on the
  added prim lists it). The window's gizmo stands on the asset's first camera prim, and a
  second note says the camera looks the opposite way to the gizmo's blue Z arrow; the
  preview draws none of its camera prims. Auto-calculate Placement turns the camera to look
  the way the robot's flange points (its Z axis opposite the flange's, its X axis along the
  flange's), keeping Position.
- Right-clicking empty space for Add Robot, Add Tool, Add Mesh or Add Camera adds the asset under the
  stage's default prim, or under the stage root when the stage has none.
- `PUT /articulations` takes an optional `mount_link`, stored on the articulation prim as the
  `telekinesis:mountLink` attribute. Without it, nothing is stored and no link is guessed.

### Changed
- `arm_mount_link` is optional on `POST /articulations/{id}/assemble_robot` and
  `POST /articulations/{id}/mount_prim`; omitted, the robot's stored mount link is used, and a
  robot that stores none is refused with 422.
- `PUT /articulations` refuses with 422 to load a robot inside an articulation. A robot loaded
  inside a rigid body is fixed to the nearest rigid body instead of the world: its root joint
  welds it to its own root prim, which PhysX resolves to that body. It moves with the body
  while simulating, and moving it in the editor moves it relative to the body.
- `PUT /surface_grippers` refuses with 422 to load a gripper inside a rigid body or an
  articulation, where PhysX would not move it with its parent.
- A robot, gripper or prop loaded under a prim other than the stage root or the default prim,
  such as a box, that would land inside one of that prim's colliders is lifted along world +Z to
  stand on it, after the existing +X parking clear of other robots. The lift repeats while it
  brings the load into another collider, so an arm shorter than a table's cabinet ends up on the
  tabletop rather than inside it. When the load also creates
  the prim's parent, such as a robot's `<model>_assembly` Xform, that parent is what is parked
  and lifted.
- `POST /articulations/{id}/mount_prim` no longer turns gravity off on a prim it makes a rigid
  body, so the arm carries the prim's weight. Every mesh beneath the prim without a collider
  gets one, approximated by its convex hull, so the prim collides with the scene and PhysX
  derives its mass from the hulls.

### Fixed
- `PUT /articulations` failed with "did not become valid (… 'is_homogeneous')" for a gripper merged
  onto an arm by Add Tool or `assemble_robot`, whenever the bridge did not remember the merge: after
  a restart or a stage reopen, or for another path into the gripper than the one first registered.
  The merge is now read from the stage: the gripper binds to the arm's articulation, registering
  the arm if needed, and the pair counts as assembled, so a later `assemble_robot` of the two
  changes nothing. A device drives its own joints by default, those under its prim, so an arm no
  longer drives the joints of a gripper merged onto it. A prim holding both, such as Add Robot's
  `<model>_assembly` Xform, is refused with 422. A failed `PUT /articulations` no longer leaves a
  broken device registered that every later request tried to re-bind.
- A robot, tool or mesh added onto part of a prop that keeps its colliders elsewhere, such as the
  visible tabletop mesh of a table whose colliders sit in a separate scope, landed inside the prop.
  It is now lifted onto every collider of the prop (the prim directly under the default prim
  that holds it), not only the colliders below the prim it was added to.

## [0.8.1] - 2026-11-02
### Added
- A "Telekinesis Isaac Sim Bridge" entry in the right-click Create menu of the Stage panel and
  viewport. It is a placeholder that only prints the right-clicked prims to the terminal.

### Changed
- `PUT /prims/physics/rigid_body` makes each mesh collide as its convex hull instead of a
  convex decomposition. Decomposing open, multi-shell CAD meshes left thin hulls that gripper
  fingers were pushed through. A hull is solid, but fills holes and concave pockets.
- `PUT /prims/physics/rigid_body` binds the prop's meshes to a physics material with a static
  and dynamic friction of 1.0 and the `max` friction combine mode. At the PhysX default of 0.5,
  small parts slid out of parallel-jaw grippers.

### Fixed
- `POST /articulations/{id}/mount_prim` mounted a prim with no mass and no colliders, such as a
  camera, as a body PhysX weighs at its 1 kg default with an inertia unrelated to the prim, which
  shook the arm. Such a prim now gets the mass and inertia of a solid box filling its bounds at
  1000 kg/m³; a prim with no extent is refused with 422.
- `PUT /stage/physics/solve_articulation_contact_last` failed on an Isaac Sim whose
  `PhysxSceneAPI` has no `CreateSolveArticulationContactLastAttr`, after already writing the
  setting as a custom attribute.
- Blocking joint moves on prismatic joints (the Robotiq Hand-E fingers) reported `reached`
  while still up to 10 mm from target, so a gripper `close` returned mid-stroke. Reach and
  settle thresholds were radian values applied to metres; prismatic joints now use 0.5 mm
  and 0.5 mm/s.

## [0.7.0] - 2026-10-20
### Added
- `GET /prims/scale` and `PUT /prims/scale` read and set a prim's local scale, keeping its pose.
- `POST /stage/scene/reference` accepts an OBJ, GLB or glTF mesh, converted to USD in metres with
  `omni.kit.asset_converter`. The converted asset carries no colliders or rigid body.
- `PUT /prims/physics/rigid_body {prim_path, mass}` makes a prop one dynamic rigid body that
  collides through convex decompositions of its meshes.
- `DELETE /prims?prim_path=` removes a prim and everything beneath it; a missing path succeeds.

### Fixed
- Pose edits (`PUT /prims/poses`, `POST /prims/poses/relative`, `POST /prims/poses/default/reset`)
  wiped the prim's scale. They now keep it.
- Poses read from a scaled prim, or a prim under a scaled parent, reported a rotation
  distorted by the scale.

## [0.6.0] - 2026-10-19
### Added
- Support for editing physics of the scene

## [0.5.1] - 2026-09-04
### Fixed
- Registering a conveyor that was already registered re-read the belt's velocity attribute,
  which is the same attribute `POST /conveyors/{id}/start` writes to. A belt that had been
  started in reverse therefore came back with its travel direction flipped, and one whose
  velocity had been overwritten with zero could not be registered again at all. The travel
  direction and authored speed are now captured on a belt's first registration in the open
  stage and reused, so only `DELETE /conveyors/{id}` or a stage change reads the belt again.

### Added
- A belt whose velocity reads zero is now registered anyway when a weaker USD layer still
  holds the velocity the scene authored, which is what a zeroing `over` or a session-layer
  edit leaves behind. The layer it was recovered from is logged.
- The refusal for a belt that is not provisioned as a conveyor says how to provision it --
  which attribute to author on which prim, and the Conveyor Belt Utility documentation --
  because a travel direction cannot be inferred: a belt has no natural speed, one end of it
  is not distinguishable from the other, and a curved belt has no single travel axis.

## [0.5.0] - 2026-09-02
### Added
- Conveyor belts are a device registry of their own: `PUT /conveyors {prim_path, cargo_root?}`
  hands back a `conveyor_id`, then `POST /conveyors/{id}/start` and `.../stop` run and stop the
  belt, `GET /conveyors/{id}` reports its speed and whether it is running, and
  `DELETE /conveyors/{id}` unregisters it. A belt runs at a signed speed along the travel direction
  its scene authored, so no direction is sent: a negative velocity reverses it and an omitted one
  runs it at the authored speed. Both authorings are driven -- a `PhysxSurfaceVelocityAPI` on the
  belt, or an `IsaacConveyor` node, whose graph velocity variable is written because the node
  overwrites the belt's own attribute every tick. `cargo_root` names the prim whose sleeping rigid
  bodies each start wakes, without which a belt cannot pick up a box that came to rest while it was
  stopped. Registering a conveyor plays the timeline, like every other device's bind: a belt
  carries nothing while physics is stopped, and `POST .../start` logs a warning if it is issued
  then, since the speed is written but moves nothing until the timeline plays.
- Lightbeam sensors are a device registry of their own: `PUT /lightbeams {prim_path}` hands back a
  `lightbeam_id`, then `GET /lightbeams/{id}/reading` answers
  `{num_rays, broken, beam_hit, linear_depth, hit_pos}`,
  `PATCH /lightbeams/{id}/configuration` sets the beam layout and detection range,
  `POST /lightbeams/{id}/pause` / `.../resume` switch the sensor's computation, and
  `DELETE /lightbeams/{id}` unregisters it. The reading route answers 409 while the timeline is
  stopped, because the sensor's buffers then hold a stale reading that looks like a clear beam.
  Registering a sensor enables it if the scene left it disabled, since a disabled sensor never
  reports a hit.
- `examples/conveyors/` and `examples/lightbeams/`, one runnable script per route plus a
  `smoke_all.py` for each.

## [0.4.0] - 2026-08-18
### Changed
- **Breaking:** the camera image routes (`POST /cameras/{id}/capture`, `GET /cameras/{id}/rgb`,
  `.../rgba`, `.../depth`, `.../pointcloud`) answer `application/octet-stream` instead of JSON. One
  response is a binary frame: a `TKB1` magic, a length-prefixed JSON manifest naming each array's
  shape, dtype and byte range, then the arrays' raw bytes. Every other camera route stays JSON, and
  errors still answer `{"detail": ...}`, so a client picks how to read a response by its content
  type. `docs/README.md` documents the layout and `examples/cameras/capture.py` has a decoder.
  Encoding one 1280x720 RGB frame went from 4.8 s and 58 MB to 0.45 ms and 2.8 MB; because the
  bridge serves requests on Isaac Sim's own main-thread loop, that time was time in which nothing
  rendered or stepped, so a capture no longer stalls the simulation.
- Depth and pointcloud values that are `inf` now arrive as `inf` rather than `null`. A depth pixel
  that hit nothing was indistinguishable from missing data before, because JSON has no `inf`.
- **Breaking:** `PUT /cameras` no longer accepts `data_types`. Render outputs are activated on
  demand: a new camera produces `rgb`/`rgba`, and asking `POST /cameras/{id}/capture` for any other
  supported output activates it, at the cost of a few frames of annotator warmup on that one call.
  Every attached annotator costs a render pass per frame for as long as it stays attached, so this
  stops a camera paying for outputs nobody reads. The camera's response reports `active_data_types`
  (produced now) and `supported_data_types` (everything `capture` accepts) in place of
  `data_types`.
- **Breaking:** a pointcloud now comes back relative to the camera unless `world_frame` is set,
  matching the frame a physical depth camera reports in. `POST /cameras/{id}/capture` accepts
  `world_frame` for the same reason, and `GET /cameras/{id}/pointcloud?world_frame` defaults to
  false rather than true.
- `POST /cameras/{id}/capture` answers 422 when an output it just activated never produced data,
  mirroring a failed bind.

### Fixed
- `PUT /cameras` for a prim that is already registered now keeps and reconfigures the camera
  bound to it instead of building a second one. Isaac Sim hands a second camera over the same
  prim the same render product, so freeing the first one afterwards took the second one's
  annotators with it and every following capture answered `Annotator rgb is not attached to any
  render products.` Connecting to the same simulated camera again -- a second client session, or
  a second run of a script -- hit this on its first capture.
- An empty pointcloud reports shape `(0, 3)` float32, the shape and type a pointcloud has. Isaac Sim
  answers a flat empty array whenever it has no points to give, whatever the reason, so a client had
  to special-case a `(0,)` float64 result.
- Activating an output whose first result is legitimately empty no longer spends the whole warmup
  budget waiting for it, which delayed that capture by 60 render frames and filled the log with
  Isaac Sim's "a few render frames may be required" warning. Warmup now asks whether the annotator
  has produced a result rather than whether the result has anything in it — for a pointcloud those
  differ, since a camera pointed at empty space produces an empty one every frame.

## [0.3.0] - 2026-08-14
### Added
- Suction (surface) gripper support as its own device registry, mirroring articulations and
  cameras: `PUT`/`GET`/`DELETE /surface_grippers` and `GET /surface_grippers` to register, look up,
  drop and list them.
- `POST /surface_grippers/{id}/close` and `.../open`: actuate the gripper. Both block by default
  and return the settled status, so callers never have to sleep before reading it — the gripper
  acts on the next physics step, and a status read taken straight after the command still reports
  the previous value. `{"asynchronous": true}` issues the command and returns immediately.
- `GET /surface_grippers/{id}/status`: status (`Open`/`Closing`/`Closed`), gripped objects and grip
  distance.
- `GET`/`PATCH /surface_grippers/{id}/properties`: the gripper's force limits, reach, retry
  interval and forward axis. The rotation and translation limits are accepted here too and written
  to every attachment point, since USD stores them per attachment point rather than on the gripper.
- `GET`/`PATCH /surface_grippers/{id}/attachment_points`: per-suction-cup local poses, Z axis
  translation drive gains, rotation and translation limits, clearance offset and forward axis.
- `POST /articulations/{id}/assemble_robot` now accepts a suction gripper. It places the gripper at
  the arm's flange, joins the two with a fixed joint excluded from the articulation, and re-parks
  every attachment point onto the arm's mount link so the gripper can grip. Nothing is merged: the
  arm's DOF are unchanged and the gripper keeps its own id and its own close/open routes. The
  response reports which path was taken as `gripper_kind`, plus the `fixed_joint` it created.

### Changed
- **Breaking:** `POST /articulations/{id}/assemble_robot`'s `gripper_articulation_id` field is now
  `gripper_id`, because it accepts either an `articulation_id` or a `surface_gripper_id`. The old
  name is not accepted; update clients when upgrading.
- `assemble_robot` gained `mask_collisions` (default true), which stops the arm and the gripper
  colliding with each other. It only applies to a suction gripper — an articulated one settles
  collisions through the articulation merge.

### Fixed
- `assemble_robot` with a suction gripper no longer snaps the gripper onto the arm and drags the
  arm with it when the timeline plays. Three things fed into it:
  - The placement and the collision mask were authored through `RobotAssembler`'s variant machinery,
    into a session sublayer that was torn down again, leaving the fixed joint and the attachment
    points baked against a pose the gripper no longer had. The gripper is now placed at the mount
    pose directly, in the stage's own edit layer.
  - Assembly read the arm's pose in the same update that stopped the timeline, before stopping had
    restored the arm's joints, so the gripper was mounted against the last simulated pose and the
    arm then moved out from under it. Assembly now waits for the stop to land.
  - Re-assembling a gripper left the previous assembly's fixed joint in place, so two joints fought
    over the same body. Stale mount joints are now removed first.
- The mount joint's local frames are written from the requested offset rather than measured back off
  the stage, so the joint holds the pose that was asked for regardless of where the arm and the
  gripper stood when it was created.

## [0.1.3] - 2026-08-04
### Added
- `GET /articulations/{id}/articulation_state`: every per-frame quantity of one articulation in a
  single snapshot (joint state and efforts, measured joint forces, last applied action, root world
  pose and velocity).
- `ws /articulations/{id}/stream_articulation_state`: the same snapshot pushed once per simulator
  update, so a client can follow an articulation without polling.

### Changed
- `ws /articulations/{id}/stream_joint_positions` now applies only the newest queued frame per
  simulator update instead of every frame received. A client streaming faster than the simulator
  updates gets coarser motion rather than motion that lags behind.

## [0.1.1] - 2026-07-22
### Changed
- Improved the extension and repository README content for better clarity for first-time users and GitHub visitors.

## [0.1.0] - 2026-07-16
### Added
- Initial version of TelekinesisIsaacSimBridge Extension
