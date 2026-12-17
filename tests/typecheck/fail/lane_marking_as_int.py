# A lane marking is a LaneMarking (or None), not its type code.
from _support import unwrap
import typesafe_carla.carla as carla

def marking(wp: carla.Waypoint) -> int:
    kind: int = wp.left_lane_marking  # E: invalid-assignment
    return kind

marking(unwrap(carla.Client("localhost", 2000).get_world().get_map().get_waypoint(carla.Location())))
