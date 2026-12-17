# Batch command constructors take an Actor of any kind or its id, as the
# Python API does (issue #76); SpawnActor's parent too. The official keywords
# work: actor_id= / actor= (SpawnActor: parent_id= / parent=).
from typing import Optional
import typesafe_carla.carla as carla

def by_id(client: carla.Client, bp: carla.ActorBlueprint, i: int):
    v = carla.Vector3D(1.0, 0.0, 0.0)
    batch = [carla.command.SpawnActor(bp, carla.Transform(), i).then(
                 carla.command.DestroyActor(carla.command.FutureActor)),
             carla.command.SpawnActor(bp, carla.Transform(), parent_id=i),
             carla.command.DestroyActor(i),
             carla.command.DestroyActor(actor_id=i),
             carla.command.ApplyVehicleControl(i, carla.VehicleControl(throttle=0.5)),
             carla.command.ApplyVehicleAckermannControl(i, carla.VehicleAckermannControl(speed=1.0)),
             carla.command.ApplyWalkerControl(i, carla.WalkerControl()),
             carla.command.ApplyTransform(i, carla.Transform()),
             carla.command.ApplyLocation(i, carla.Location()),
             carla.command.ApplyTargetVelocity(i, v),
             carla.command.ApplyTargetAngularVelocity(i, v),
             carla.command.ApplyImpulse(i, v),
             carla.command.ApplyForce(i, v),
             carla.command.ApplyAngularImpulse(i, v),
             carla.command.ApplyTorque(i, v),
             carla.command.SetAutopilot(i, True),
             carla.command.SetAutopilot(i, True, 8000),
             carla.command.SetSimulatePhysics(i, False),
             carla.command.SetEnableGravity(i, False),
             carla.command.SetVehicleLightState(i, int(carla.VehicleLightState.Position)),
             carla.command.SetTrafficLightState(i, carla.TrafficLightState.Green),
             carla.command.ShowDebugTelemetry(i, True)]
    responses: list[carla.CommandResponse] = client.apply_batch_sync(batch)

def by_actor(client: carla.Client, bp: carla.ActorBlueprint, actor: carla.Actor,
             vehicle: carla.Vehicle, walker: carla.Walker, sensor: carla.Sensor,
             light: carla.TrafficLight, maybe: Optional[carla.Actor]):
    v = carla.Vector3D(1.0, 0.0, 0.0)
    batch = [carla.command.SpawnActor(bp, carla.Transform(), vehicle),
             carla.command.SpawnActor(bp, carla.Transform(), parent_id=actor).then(
                 carla.command.SetSimulatePhysics(carla.command.FutureActor, False)),
             carla.command.DestroyActor(actor),
             carla.command.DestroyActor(sensor),
             carla.command.DestroyActor(actor=walker),
             carla.command.ApplyVehicleControl(vehicle, carla.VehicleControl(throttle=0.5)),
             carla.command.ApplyVehicleAckermannControl(vehicle, carla.VehicleAckermannControl(speed=1.0)),
             carla.command.ApplyWalkerControl(walker, carla.WalkerControl()),
             carla.command.ApplyTransform(sensor, carla.Transform()),
             carla.command.ApplyLocation(actor, carla.Location()),
             carla.command.ApplyTargetVelocity(vehicle, v),
             carla.command.ApplyTargetAngularVelocity(vehicle, v),
             carla.command.ApplyImpulse(vehicle, v),
             carla.command.ApplyForce(walker, v),
             carla.command.ApplyAngularImpulse(vehicle, v),
             carla.command.ApplyTorque(vehicle, v),
             carla.command.SetAutopilot(vehicle, True),
             carla.command.SetAutopilot(vehicle, True, tm_port=8000),
             carla.command.SetSimulatePhysics(actor, False),
             carla.command.SetEnableGravity(walker, False),
             carla.command.SetVehicleLightState(vehicle, int(carla.VehicleLightState.Position)),
             carla.command.SetTrafficLightState(light, carla.TrafficLightState.Green),
             carla.command.ShowDebugTelemetry(vehicle, True)]
    # The official keywords.
    batch.append(carla.command.SpawnActor(bp, carla.Transform(), parent=vehicle))
    batch.append(carla.command.SpawnActor(bp, carla.Transform(), parent_id=vehicle.id))
    batch.append(carla.command.DestroyActor(actor=vehicle))
    batch.append(carla.command.DestroyActor(actor_id=vehicle.id))
    batch.append(carla.command.SetAutopilot(actor=vehicle, enabled=True))
    batch.append(carla.command.SetAutopilot(actor=vehicle, enabled=True, tm_port=8000))
    batch.append(carla.command.SetAutopilot(actor_id=vehicle.id, enabled=False))
    batch.append(carla.command.ApplyVehicleControl(actor=vehicle, control=carla.VehicleControl()))
    batch.append(carla.command.ApplyVehicleAckermannControl(
        actor=vehicle, control=carla.VehicleAckermannControl()))
    batch.append(carla.command.ApplyWalkerControl(actor=walker, control=carla.WalkerControl()))
    batch.append(carla.command.ApplyTransform(actor=sensor, transform=carla.Transform()))
    batch.append(carla.command.ApplyLocation(actor=actor, location=carla.Location()))
    batch.append(carla.command.ApplyTargetVelocity(actor=vehicle, velocity=v))
    batch.append(carla.command.ApplyTargetAngularVelocity(actor=vehicle, angular_velocity=v))
    batch.append(carla.command.ApplyImpulse(actor=vehicle, impulse=v))
    batch.append(carla.command.ApplyForce(actor=walker, force=v))
    batch.append(carla.command.ApplyAngularImpulse(actor=vehicle, impulse=v))
    batch.append(carla.command.ApplyTorque(actor=vehicle, torque=v))
    batch.append(carla.command.SetSimulatePhysics(actor=actor, enabled=False))
    batch.append(carla.command.SetEnableGravity(actor=walker, enabled=False))
    batch.append(carla.command.SetVehicleLightState(
        actor=vehicle, light_state=int(carla.VehicleLightState.Position)))
    batch.append(carla.command.SetTrafficLightState(actor=light, state=carla.TrafficLightState.Red))
    batch.append(carla.command.ShowDebugTelemetry(actor=vehicle, enabled=True))
    # An Optional actor (world.get_actor) needs a None check first (None
    # raises CarlaError at run time; fail/command_actor_none.py).
    if maybe is not None:
        batch.append(carla.command.DestroyActor(actor=maybe))
        batch.append(carla.command.DestroyActor(maybe))
    # Both forms mix in one batch.
    batch.append(carla.command.DestroyActor(vehicle.id))
    responses: list[carla.CommandResponse] = client.apply_batch_sync(batch)

_client = carla.Client("localhost", 2000)
_world = _client.get_world()
_actors = _world.get_actors()
_bp = _world.get_blueprint_library().find("vehicle.audi.tt")
by_id(_client, _bp, _actors[0].id)
by_actor(_client, _bp, _actors[0], _actors[0].as_vehicle(), _actors[1].as_walker(),
         _actors[5].as_sensor(), _actors[2].as_traffic_light(), _world.get_actor(7))
