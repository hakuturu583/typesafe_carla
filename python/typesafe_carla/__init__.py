"""typesafe_carla: a statically typed CARLA (UE5) client.

``import typesafe_carla.carla as carla`` is the client, with the CARLA Python
API's names, fully annotated (``py.typed``) for a type checker. It calls
LibCarla through a C ABI (``libtypesafe_carla_ffi``, loaded with ctypes);
:mod:`typesafe_carla.paths` locates that native library.
"""

__version__ = "0.16.0"
