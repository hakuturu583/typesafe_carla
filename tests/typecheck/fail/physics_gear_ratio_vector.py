# A gear ratio is a float; a Vector2D cannot go into forward_gear_ratios.
import typesafe_carla.carla as carla

def gears(vehicle: carla.Vehicle):
    pc = vehicle.get_physics_control()
    pc.forward_gear_ratios[0] = carla.Vector2D(1.0, 2.0)  # E: invalid-assignment
    vehicle.apply_physics_control(pc)

gears(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
