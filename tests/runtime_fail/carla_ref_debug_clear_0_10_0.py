# Built for CARLA 0.10.0, whose LibCarla has no DebugHelper::ClearShapes: with a
# library built for it, the call raises NotImplementedError (_carla_ref.py).
# carla-ref: 0.10.0
# expect-error: DebugHelper.clear_debug_shape is not in LibCarla 0.10.0
import typesafe_carla.carla as carla

def clear(world: carla.World):
    world.debug.clear_debug_shape()

clear(carla.Client("localhost", 2000).get_world())
