import typesafe_carla.carla as carla

def drive(vehicle: carla.Vehicle):
    vehicle.apply_control(carla.Transform())  # E: invalid-argument-type

_world = carla.Client("localhost", 2000).get_world()
drive(_world.get_actors()[0].as_vehicle())
