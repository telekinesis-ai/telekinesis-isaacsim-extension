# SPDX-License-Identifier: Apache-2.0
"""FastAPI dependency providers for the bridge routers.

Reference:
- https://github.com/fastapi/full-stack-fastapi-template/blob/master/backend/app/api/deps.py
- https://github.com/zhanymkanov/fastapi-best-practices

Each provider pulls one service off ``app.state``, where :class:`BridgeServer`
stashed it when it built the app. The routers declare exactly the service they
need via ``Depends(get_<name>_service)``, which keeps them thin and free of any
closure over the server instance. These read ``app.state`` at call time, so this
module imports no ``services`` (no import cycle: comm -> services is one-way).
"""

from fastapi import Request


def get_articulation_service(request: Request):
    """The shared :class:`..services.articulations.ArticulationService`."""
    return request.app.state.articulation_service


def get_asset_library_service(request: Request):
    """The shared :class:`..services.asset_library.AssetLibraryService`."""
    return request.app.state.asset_library_service


def get_stage_service(request: Request):
    """The shared :class:`..services.stage.StageService`."""
    return request.app.state.stage_service


def get_simulation_service(request: Request):
    """The shared :class:`..services.simulation.SimulationService`."""
    return request.app.state.simulation_service


def get_viewport_service(request: Request):
    """The shared :class:`..services.viewport.ViewportService`."""
    return request.app.state.viewport_service


def get_prim_service(request: Request):
    """The shared :class:`..services.prims.PrimService`."""
    return request.app.state.prim_service


def get_general_service(request: Request):
    """The shared :class:`..services.general.GeneralService`."""
    return request.app.state.general_service


def get_camera_service(request: Request):
    """The shared :class:`..services.cameras.CameraService`."""
    return request.app.state.camera_service


def get_lidar_service(request: Request):
    """The shared :class:`..services.lidars.LidarService`."""
    return request.app.state.lidar_service


def get_surface_gripper_service(request: Request):
    """The shared :class:`..services.surface_grippers.SurfaceGripperService`."""
    return request.app.state.surface_gripper_service


def get_conveyor_service(request: Request):
    """The shared :class:`..services.conveyors.ConveyorService`."""
    return request.app.state.conveyor_service


def get_lightbeam_service(request: Request):
    """The shared :class:`..services.lightbeams.LightBeamService`."""
    return request.app.state.lightbeam_service


def get_pose_service(request: Request):
    """The shared :class:`..services.poses.PoseService`."""
    return request.app.state.pose_service


def get_robot_io_service(request: Request):
    """The shared :class:`..services.robot_ios.RobotIOService`."""
    return request.app.state.robot_io_service
