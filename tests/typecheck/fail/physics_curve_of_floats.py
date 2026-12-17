# Curves are lists of (x, y) Vector2D points, not flat lists of floats.
import typesafe_carla.carla as carla

def flat_curve(vehicle: carla.Vehicle):
    pc = vehicle.get_physics_control()
    pc.torque_curve = [0.0, 500.0, 5000.0, 500.0]  # E: invalid-assignment
    vehicle.apply_physics_control(pc)

flat_curve(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
