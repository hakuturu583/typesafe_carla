# A torque curve (a list of Vector2D) is not a scalar physics field.
import typesafe_carla.carla as carla

def stiffer(vehicle: carla.Vehicle):
    pc = vehicle.get_physics_control()
    pc.max_torque = pc.torque_curve  # E: invalid-assignment
    vehicle.apply_physics_control(pc)

stiffer(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
