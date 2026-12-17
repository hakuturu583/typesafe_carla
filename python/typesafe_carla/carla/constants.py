# Enumerations of the Python API. The values are the official module's
# (CARLA 0.10.0 / ue5-dev).


from __future__ import annotations

from ._enum import _Enum, _finish


@_finish
class AttachmentType(_Enum):
    """How a spawned actor attaches to its parent (carla.AttachmentType), for
    World.spawn_actor / try_spawn_actor's attachment_type.

    A distinct type, as the Python API's enum: passing an int is a compile error.
    """

    Rigid = 0
    SpringArm = 1
    SpringArmGhost = 2


# Integer constants that no typesafe_carla call takes yet.


@_finish
class GBufferTextureID(_Enum):
    """Unreal G-buffer textures of a camera (carla.GBufferTextureID), for
    Sensor.listen_to_gbuffer / is_listening_gbuffer / stop_gbuffer."""

    SceneColor = 0
    SceneDepth = 1
    SceneStencil = 2
    GBufferA = 3
    GBufferB = 4
    GBufferC = 5
    GBufferD = 6
    GBufferE = 7
    GBufferF = 8
    Velocity = 9
    SSAO = 10
    CustomDepth = 11
    CustomStencil = 12
