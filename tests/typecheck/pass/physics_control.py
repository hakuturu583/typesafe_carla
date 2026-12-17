import typesafe_carla.carla as carla

def heavier(vehicle: carla.Vehicle) -> carla.BoundingBox:
    pc: carla.VehiclePhysicsControl = vehicle.get_physics_control()
    pc.mass *= 1.5
    wheels: list[carla.WheelPhysicsControl] = pc.wheels  # a copy (issue #84)
    wheel: carla.WheelPhysicsControl = wheels[0]
    wheel.max_steer_angle = 50.0
    pc.wheels = wheels
    pc.center_of_mass = carla.Location(0.0, 0.0, -0.3)
    vehicle.apply_physics_control(pc)
    return vehicle.bounding_box

def every_kind(vehicle: carla.Vehicle) -> carla.VehiclePhysicsControl:
    pc = vehicle.get_physics_control()
    curve: list[carla.Vector2D] = pc.torque_curve
    curve.append(carla.Vector2D(7000.0, 200.0))
    pc.torque_curve = curve
    pc.steering_curve = [carla.Vector2D(0.0, 1.0), carla.Vector2D(20.0, 0.6)]
    ratios: list[float] = pc.forward_gear_ratios
    ratios[0] = 3.2
    pc.forward_gear_ratios = ratios
    pc.reverse_gear_ratios = [3.0]
    pc.differential_type = 1
    pc.use_sweep_wheel_collision = True
    pc.inertia_tensor_scale = carla.Vector3D(1.0, 1.2, 1.0)
    wheels = pc.wheels
    w = wheels[0]
    w.axle_type = 1
    w.abs_enabled = True
    w.suspension_smoothing = 2
    w.offset = carla.Vector3D(1.0, 0.0, 0.0)
    w.old_location = carla.Location()
    w.velocity = carla.Vector3D()
    w.lateral_slip_graph = [carla.Vector2D(0.0, 0.0), carla.Vector2D(3.0, 1.0)]
    w.lateral_slip_graph.append(carla.Vector2D(6.0, 1.0))
    wheels[1] = carla.WheelPhysicsControl(wheel_radius=32.0, max_brake_torque=2000.0)
    pc.wheels = wheels
    vehicle.apply_physics_control(pc)
    fresh = carla.VehiclePhysicsControl(mass=1200.0, torque_curve=[carla.Vector2D(0.0, 300.0)],
                                        wheels=pc.wheels)
    return fresh if fresh != pc else pc

_world = carla.Client("localhost", 2000).get_world()
print(heavier(_world.get_actors()[0].as_vehicle()))
print(every_kind(_world.get_actors()[0].as_vehicle()))
