# project_point's direction is a Vector3D, not a Rotation.
import typesafe_carla.carla as carla

def look(world: carla.World):
    print(world.project_point(carla.Location(0.0, 0.0, 10.0), carla.Rotation(-90.0, 0.0, 0.0)))  # E: invalid-argument-type

look(carla.Client("localhost", 2000).get_world())
