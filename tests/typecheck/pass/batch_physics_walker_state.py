import typesafe_carla.carla as carla

def batch(client: carla.Client, vehicle: carla.Vehicle, walker: carla.Walker,
          bp: carla.ActorBlueprint, point: carla.Transform) -> list[carla.CommandResponse]:
    pc: carla.VehiclePhysicsControl = vehicle.get_physics_control()
    pc.mass = 1500.0
    commands = [carla.command.ApplyVehiclePhysicsControl(vehicle.id, pc),
                carla.command.ApplyWalkerState(walker.id, walker.get_transform(), 1.4),
                # An Actor, or the official keywords (#76 style).
                carla.command.ApplyVehiclePhysicsControl(vehicle, pc),
                carla.command.ApplyVehiclePhysicsControl(actor_id=vehicle.id, physics_control=pc),
                carla.command.ApplyVehiclePhysicsControl(actor=vehicle, physics_control=pc),
                carla.command.ApplyWalkerState(walker, walker.get_transform(), 1.4),
                carla.command.ApplyWalkerState(actor_id=walker.id, transform=walker.get_transform(),
                                               speed=1.4),
                carla.command.ApplyWalkerState(actor=walker, transform=walker.get_transform(),
                                               speed=1.4),
                carla.command.SpawnActor(bp, point).then(
                    carla.command.ApplyVehiclePhysicsControl(carla.command.FutureActor,
                                                             carla.VehiclePhysicsControl()))]
    client.apply_batch(commands)
    return client.apply_batch_sync(commands, True)

_client = carla.Client("localhost", 2000)
_world = _client.get_world()
_actors = _world.get_actors()
print(batch(_client, _actors[0].as_vehicle(), _actors[1].as_walker(),
            _world.get_blueprint_library().find("vehicle.audi.tt"),
            _world.get_map().get_spawn_points()[0]))
