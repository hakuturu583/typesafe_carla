# Walkers (pedestrians) and their AI controllers.
#
#     walker = world.spawn_actor(walker_bp, transform).as_walker()
#     ai = world.spawn_actor(lib.find("controller.ai.walker"), carla.Transform(),
#                            attach_to=walker).as_walker_ai_controller()
#     ai.start()
#     ai.go_to_location(world.get_random_location_from_navigation())


from __future__ import annotations

from collections.abc import Sequence
from ctypes import (
    addressof,
    c_int32,
    c_void_p,
    create_string_buffer,
)
from typing import Optional

from ._eq import _copies, _fields_eq
from ._ffi import (
    TSC_KIND_WALKER,
    CBoneTransform,
    CBoneTransformOut,
    CString,
    CVector3D,
    CWalkerControl,
    Handle,
    take_string,
    tsc_actor_as_walker,
    tsc_actor_as_walker_ai_controller,
    tsc_bone_list_get,
    tsc_bone_list_size,
    tsc_handle_kind,
    tsc_walker_ai_controller_go_to_location,
    tsc_walker_ai_controller_set_max_speed,
    tsc_walker_ai_controller_start,
    tsc_walker_ai_controller_stop,
    tsc_walker_apply_control,
    tsc_walker_blend_pose,
    tsc_walker_get_bones,
    tsc_walker_get_control,
    tsc_walker_get_pose_from_animation,
    tsc_walker_hide_pose,
    tsc_walker_set_bones,
    tsc_walker_show_pose,
    tsc_world_get_random_location_from_navigation,
)
from ._rt import _cstr
from .actor import Actor
from .control import WalkerControl
from .errors import _check
from .geometry import Location, Transform, Vector3D, _location_ref
from .world import World


class bone_transform:
    """One bone of a custom pose, as carla.bone_transform: a bone name and its
    transform relative to the parent bone."""

    name: str
    _transform: Transform
    __slots__ = ("name", "_transform")

    def __init__(self, name: str = "", transform: Optional[Transform] = None) -> None:
        self.name = name
        self._transform = transform._copy() if transform is not None else Transform()

    @property
    def transform(self) -> Transform:
        return self._transform

    @transform.setter
    def transform(self, v: Transform) -> None:
        self._transform = v._copy()

    def _copy(self) -> bone_transform:
        return bone_transform(self.name, self._transform)

    def __repr__(self) -> str:
        # The Python API prints the underlying std::pair: "(name,Transform(...))".
        return f"({self.name},{self.transform})"


class bone_transform_out:
    """One bone of Walker.get_bones(), as carla.bone_transform_out."""

    name: str
    _world: Transform
    _component: Transform
    _relative: Transform
    __slots__ = ("name", "_world", "_component", "_relative")

    def __init__(
        self,
        name: str = "",
        world: Optional[Transform] = None,
        component: Optional[Transform] = None,
        relative: Optional[Transform] = None,
    ) -> None:
        self.name = name
        self._world = world._copy() if world is not None else Transform()
        self._component = component._copy() if component is not None else Transform()
        self._relative = relative._copy() if relative is not None else Transform()

    @property
    def world(self) -> Transform:
        return self._world

    @world.setter
    def world(self, v: Transform) -> None:
        self._world = v._copy()

    @property
    def component(self) -> Transform:
        return self._component

    @component.setter
    def component(self, v: Transform) -> None:
        self._component = v._copy()

    @property
    def relative(self) -> Transform:
        return self._relative

    @relative.setter
    def relative(self, v: Transform) -> None:
        self._relative = v._copy()

    def _copy(self) -> bone_transform_out:
        return bone_transform_out(self.name, self._world, self._component, self._relative)

    def __eq__(self, other: object) -> bool:
        """The name and the three transforms, as LibCarla."""
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return (
            f"BoneTransformDataOut(name={self.name}, world={self.world}, "
            f"component={self.component}, relative={self.relative})"
        )


class WalkerBoneControlIn:
    """A custom pose for Walker.set_bones(), as carla.WalkerBoneControlIn.

    Built from bone_transform values or, as in the Python API, from
    (name, Transform) pairs. bone_transforms is a value, as in the Python API
    (issue #84): the constructor and the setter store copies, and each read
    gives a new list of copies (change it and assign it back)."""

    _bone_transforms: list[bone_transform]
    __slots__ = ("_bone_transforms",)

    def __init__(self, bone_transforms: Sequence[bone_transform | tuple[str, Transform]] = ()) -> None:
        # Copies, as the Python API converts the list to a std::vector.
        self._bone_transforms = [
            b._copy() if isinstance(b, bone_transform) else bone_transform(b[0], b[1])
            for b in bone_transforms
        ]

    @property
    def bone_transforms(self) -> list[bone_transform]:
        """A new list of copies, as the official getter (by value)."""
        return _copies(self._bone_transforms)

    @bone_transforms.setter
    def bone_transforms(self, v: list[bone_transform]) -> None:
        """Stored as a copy (new bones, new transforms), as the official setter."""
        self._bone_transforms = _copies(v)

    def __repr__(self) -> str:
        bones = "".join([f"(name={b.name}, transform={b.transform})" for b in self._bone_transforms])
        return "WalkerBoneControlIn(bone_transforms(" + bones + "))"


class WalkerBoneControlOut:
    """Walker.get_bones(), as carla.WalkerBoneControlOut. bone_transforms is
    read-only, as in the Python API, and each read gives a new list of copies
    (issue #84); the constructor stores a copy of its list."""

    _bone_transforms: list[bone_transform_out]
    __slots__ = ("_bone_transforms",)

    def __init__(self, bone_transforms: Optional[list[bone_transform_out]] = None) -> None:
        self._bone_transforms = _copies(bone_transforms) if bone_transforms is not None else []

    @property
    def bone_transforms(self) -> list[bone_transform_out]:
        """A new list of copies, as the official getter (by value)."""
        return _copies(self._bone_transforms)

    def __repr__(self) -> str:
        bones = "".join(
            [
                f"(name={b.name}, world={b.world}, component={b.component}, relative={b.relative})"
                for b in self._bone_transforms
            ]
        )
        return "WalkerBoneControlOut(bone_transforms(" + bones + "))"


class Walker(Actor):
    def __init__(self, h: Handle) -> None:
        super().__init__(h)

    def apply_control(self, control: WalkerControl) -> None:  # ty: ignore[incompatible-method-override]  # narrower than Actor's compatibility shortcut
        c = (CWalkerControl * (1))()
        c[0] = control._to_c()
        _check(tsc_walker_apply_control(self._h.ptr, c))

    def get_control(self) -> WalkerControl:  # ty: ignore[incompatible-method-override]  # narrower than Actor's compatibility shortcut
        out = (CWalkerControl * (1))()
        _check(tsc_walker_get_control(self._h.ptr, out))
        return WalkerControl._from_c(out[0])

    # Bones and poses (issue #20). A custom pose set with set_bones() shows
    # once it is blended in: blend_pose(1.0) / show_pose().

    def get_bones(self) -> WalkerBoneControlOut:
        """Every bone's world, component and relative transform (one RPC)."""
        out = (c_void_p * (1))()
        _check(tsc_walker_get_bones(self._h.ptr, out))
        bones = Handle(out[0])
        n = tsc_bone_list_size(bones.ptr)
        result = []
        b = (CBoneTransformOut * (1))()
        name = (CString * (1))()
        for i in range(n):
            _check(tsc_bone_list_get(bones.ptr, i, b))
            name[0] = b[0].name
            # Built directly: the transforms are fresh, so they need no copies.
            bone = bone_transform_out.__new__(bone_transform_out)
            bone.name = take_string(name)
            bone._world = Transform._from_c(b[0].world)
            bone._component = Transform._from_c(b[0].component)
            bone._relative = Transform._from_c(b[0].relative)
            result.append(bone)
        bones.release()
        # Built directly: the bones are fresh, so they need no copies.
        control = WalkerBoneControlOut.__new__(WalkerBoneControlOut)
        control._bone_transforms = result
        return control

    def set_bones(self, bones: WalkerBoneControlIn) -> None:
        """Sets the custom pose: each bone's transform relative to its parent."""
        n = len(bones._bone_transforms)
        buf = (CBoneTransform * (n if n > 0 else 1))()
        names = []  # the name buffers, alive until the call returns
        for i in range(n):
            b = bones._bone_transforms[i]
            data, size = _cstr(b.name)
            name = create_string_buffer(data, size or 1)
            names.append(name)
            buf[i] = CBoneTransform(addressof(name), size, b.transform._to_c())
        _check(tsc_walker_set_bones(self._h.ptr, buf, n))

    def blend_pose(self, blend: float) -> None:
        """0 shows the animation, 1 the custom pose."""
        _check(tsc_walker_blend_pose(self._h.ptr, blend))

    def show_pose(self) -> None:
        """blend_pose(1.0)"""
        _check(tsc_walker_show_pose(self._h.ptr))

    def hide_pose(self) -> None:
        """blend_pose(0.0)"""
        _check(tsc_walker_hide_pose(self._h.ptr))

    def get_pose_from_animation(self) -> None:
        """Copies the current animation frame into the custom pose."""
        _check(tsc_walker_get_pose_from_animation(self._h.ptr))


class WalkerAIController(Actor):
    """Steers the walker it is attached to (spawn with attach_to=walker)."""

    def __init__(self, h: Handle) -> None:
        super().__init__(h)

    def start(self) -> None:
        _check(tsc_walker_ai_controller_start(self._h.ptr))

    def stop(self) -> None:
        _check(tsc_walker_ai_controller_stop(self._h.ptr))

    def go_to_location(self, destination: Vector3D) -> None:
        """destination: Location (a Vector3D is accepted as in the Python API)."""
        p = (CVector3D * (1))()
        p[0] = _location_ref(
            destination, "[tsc-compat] a Vector3D passed as a Location to WalkerAIController.go_to_location"
        )._to_c()
        _check(tsc_walker_ai_controller_go_to_location(self._h.ptr, p))

    def set_max_speed(self, speed: float) -> None:
        """m/s"""
        _check(tsc_walker_ai_controller_set_max_speed(self._h.ptr, speed))


def _Actor__is_walker(self: Actor) -> bool:
    return int(tsc_handle_kind(self._h.ptr)) == TSC_KIND_WALKER


def _Actor__as_walker(self: Actor) -> Walker:
    """Checked conversion. Raises ActorTypeError if this actor is not a walker."""
    out = (c_void_p * (1))()
    _check(tsc_actor_as_walker(self._h.ptr, out))
    return Walker(Handle(out[0]))


def _Actor__as_walker_ai_controller(self: Actor) -> WalkerAIController:
    """Checked conversion. Raises ActorTypeError otherwise."""
    out = (c_void_p * (1))()
    _check(tsc_actor_as_walker_ai_controller(self._h.ptr, out))
    return WalkerAIController(Handle(out[0]))


def _World__get_random_location_from_navigation(self: World) -> Optional[Location]:
    """A random point on the pedestrian navigation mesh, or None."""
    out = (CVector3D * (1))()
    found = (c_int32 * (1))()
    _check(tsc_world_get_random_location_from_navigation(self._h.ptr, out, found))
    if int(found[0]) == 0:
        return None
    return Location._from_c(out[0])
