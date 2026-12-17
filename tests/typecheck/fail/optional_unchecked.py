# Lookups that can miss return Optional, as in the CARLA Python API. `is None`
# and truthiness checks narrow them; direct use without a check is an error.
from _support import unwrap
import typesafe_carla.carla as carla

def lane_id_of(w: carla.Waypoint) -> int:
    return w.lane_id

def lane_id(w):
    return w.lane_id

def checks(world: carla.World, actor_id: int) -> int:
    if world.get_actor(actor_id) is None:
        return -1
    actor = world.get_actor(actor_id)
    if actor is not None and actor.is_alive:
        return actor.id
    if (found := world.get_actors().find(actor_id)) is not None:
        return found.id
    return 0

def truthiness(m: carla.Map, loc: carla.Location) -> int:
    wp = m.get_waypoint(loc)
    if wp:
        left = wp.get_left_lane()
        if not left:
            return wp.lane_id
        return lane_id(left)
    return lane_id_of(wp)  # E: invalid-argument-type

def direct(world: carla.World, bp: carla.ActorBlueprint, spot: carla.Transform) -> float:
    a = world.try_spawn_actor(bp, spot)
    a.destroy()  # E: missing-union-attribute
    m = world.get_map()
    loc = spot.location
    ahead = m.get_waypoint(loc).next(2.0)  # E: missing-union-attribute
    s = m.get_waypoint(loc).get_right_lane().s  # E: missing-union-attribute
    j = m.get_waypoint(loc).get_junction()  # E: missing-union-attribute
    v = world.get_actor(1).as_vehicle()  # E: missing-union-attribute
    light = v.get_traffic_light()
    state = light.get_state() if light is not None else carla.TrafficLightState.Unknown
    snap = world.get_snapshot().find(v.id)
    nav = world.get_random_location_from_navigation()
    child = world.spawn_actor(bp, carla.Transform(nav), attach_to=world.get_actor(1))
    child.destroy()
    return s + ahead[0].s + float(state) + (0.0 if j is None else 1.0) + snap.get_velocity().x  # E: missing-union-attribute

def unwrapped(m: carla.Map, loc: carla.Location) -> int:
    # A method returning Optional, called on an Optional receiver.
    wp = m.get_waypoint(loc)
    return lane_id_of(unwrap(wp.get_right_lane())) + lane_id_of(unwrap(wp).get_right_lane())  # E: missing-union-attribute, invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
_bp = _world.get_blueprint_library().find("vehicle.audi.tt")
_loc = carla.Location(12.0, 0.4, 0.0)
print(checks(_world, 1))
print(truthiness(_world.get_map(), _loc))
print(direct(_world, _bp, carla.Transform(_loc)))
print(unwrapped(_world.get_map(), _loc))
