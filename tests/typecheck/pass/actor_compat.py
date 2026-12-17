# Python API compatibility: the subclass methods of Vehicle, Walker,
# WalkerAIController, TrafficLight, TrafficSign and Sensor can be called on the plain Actor
# that world.get_actor() returns. Each converts at run time (ActorTypeError on
# the wrong kind); argument and return types are checked statically.
from typing import Optional
from _support import unwrap
import typesafe_carla.carla as carla

def vehicle_methods(actor: carla.Actor):
    actor.apply_control(carla.VehicleControl(throttle=0.5))  # E: deprecated
    control: carla.VehicleControl = actor.get_control()  # E: deprecated
    physics: carla.VehiclePhysicsControl = actor.get_physics_control()  # E: deprecated
    actor.apply_physics_control(physics)  # E: deprecated
    actor.set_light_state(carla.VehicleLightState.LowBeam)  # E: deprecated
    lights: int = actor.get_light_state()  # E: deprecated
    limit: float = actor.get_speed_limit()  # E: deprecated
    state: int = actor.get_traffic_light_state()  # E: deprecated
    at_light: bool = actor.is_at_traffic_light()  # E: deprecated
    light: Optional[carla.TrafficLight] = actor.get_traffic_light()  # E: deprecated
    actor.set_autopilot(True)  # E: deprecated
    actor.set_autopilot(enabled=False, tm_port=8000)  # E: deprecated
    print(control, lights, limit, state, at_light, light)
    # issue #20
    actor.apply_ackermann_control(carla.VehicleAckermannControl(speed=3.0))  # E: deprecated
    settings: carla.AckermannControllerSettings = actor.get_ackermann_controller_settings()  # E: deprecated
    actor.apply_ackermann_controller_settings(settings)  # E: deprecated
    actor.open_door(carla.VehicleDoor.All)  # E: deprecated
    actor.close_door(carla.VehicleDoor.FL)  # E: deprecated
    failure: carla.VehicleFailureState = actor.get_failure_state()  # E: deprecated
    telemetry: carla.VehicleTelemetryData = actor.get_telemetry_data()  # E: deprecated
    actor.show_debug_telemetry(False)  # E: deprecated
    angle: float = actor.get_wheel_steer_angle(carla.VehicleWheelLocation.FL_Wheel)  # E: deprecated
    actor.set_wheel_steer_direction(carla.VehicleWheelLocation.FR_Wheel, 5.0)  # E: deprecated
    actor.set_wheel_animation_override(True)  # E: deprecated
    actor.set_wheel_pitch_angle(carla.VehicleWheelLocation.FR_Wheel, 30.0)  # E: deprecated
    pitch: float = actor.get_wheel_pitch_angle(carla.VehicleWheelLocation.FR_Wheel)  # E: deprecated
    actor.set_wheel_suspension_offset(carla.VehicleWheelLocation.FR_Wheel, 0.02)  # E: deprecated
    offset: float = actor.get_wheel_suspension_offset(carla.VehicleWheelLocation.FR_Wheel)  # E: deprecated
    bones: list[carla.Transform] = actor.get_vehicle_bone_world_transforms()  # E: deprecated
    actor.enable_carsim("sim.par")  # E: deprecated
    actor.use_carsim_road(True)  # E: deprecated
    actor.enable_chrono_physics(max_substeps=10)  # E: deprecated
    print(settings, failure, telemetry, angle, bones)

def walker_methods(actor: carla.Actor):
    # Same name as Vehicle.apply_control; the argument type picks the overload.
    actor.apply_control(carla.WalkerControl(carla.Vector3D(1.0, 0.0, 0.0), 1.5))  # E: deprecated
    walker_control: carla.WalkerControl = actor.as_walker().get_control()
    print(walker_control)
    # issue #20
    pose: carla.WalkerBoneControlOut = actor.get_bones()  # E: deprecated
    actor.set_bones(carla.WalkerBoneControlIn([("crl_hips__C", carla.Transform())]))  # E: deprecated
    actor.blend_pose(0.5)  # E: deprecated
    actor.show_pose()  # E: deprecated
    actor.hide_pose()  # E: deprecated
    actor.get_pose_from_animation()  # E: deprecated
    print(pose)

def walker_ai_methods(actor: carla.Actor):
    actor.start()  # E: deprecated
    actor.go_to_location(carla.Location(1.0, 2.0, 0.0))  # E: deprecated
    actor.set_max_speed(1.4)  # E: deprecated
    actor.stop()  # E: deprecated

def traffic_light_methods(actor: carla.Actor):
    actor.set_state(carla.TrafficLightState.Green)  # E: deprecated
    state: int = actor.get_state()  # E: deprecated
    actor.set_green_time(10.0)  # E: deprecated
    actor.set_yellow_time(3.0)  # E: deprecated
    actor.set_red_time(5.0)  # E: deprecated
    times: float = actor.get_green_time() + actor.get_yellow_time() + actor.get_red_time()  # E: deprecated
    elapsed: float = actor.get_elapsed_time()  # E: deprecated
    actor.freeze(True)  # E: deprecated
    frozen: bool = actor.is_frozen()  # E: deprecated
    pole: int = actor.get_pole_index()  # E: deprecated
    actor.reset_group()  # E: deprecated
    print(state, times, elapsed, frozen, pole)
    # Issue #22.
    odr: str = actor.get_opendrive_id()  # E: deprecated
    affected: list[carla.Waypoint] = actor.get_affected_lane_waypoints()  # E: deprecated
    stops: list[carla.Waypoint] = actor.get_stop_waypoints()  # E: deprecated
    group: list[carla.TrafficLight] = actor.get_group_traffic_lights()  # E: deprecated
    boxes: list[carla.BoundingBox] = actor.get_light_boxes()  # E: deprecated
    trigger: carla.BoundingBox = actor.trigger_volume  # E: deprecated
    print(odr, len(affected), len(stops), len(group), len(boxes), trigger)
    # Issue #33.
    current: int = actor.state  # E: deprecated
    print(current)

def traffic_sign_methods(actor: carla.Actor):
    volume: carla.BoundingBox = actor.trigger_volume  # E: deprecated
    print(volume)

def sensor_methods(actor: carla.Actor):
    actor.listen()  # E: deprecated
    actor.listen(queue_size=8)  # E: deprecated
    listening: bool = actor.is_listening  # E: deprecated
    dropped: int = actor.dropped_count  # E: deprecated
    data: Optional[carla.SensorData] = actor.poll()  # E: deprecated
    waited: carla.SensorData = actor.wait_for_data(2.0)  # E: deprecated
    actor.send("hello")  # issue #42  # E: deprecated
    actor.stop()  # E: deprecated
    print(listening, dropped, data, waited)
    # Issue #33.
    actor.enable_for_ros()  # E: deprecated
    actor.disable_for_ros()  # E: deprecated
    ros: bool = actor.is_enabled_for_ros()  # E: deprecated
    actor.listen_to_gbuffer(carla.GBufferTextureID.SceneDepth, lambda data: print(data.frame))  # E: deprecated
    gbuffer: bool = actor.is_listening_gbuffer(carla.GBufferTextureID.SceneDepth)  # E: deprecated
    actor.stop_gbuffer(carla.GBufferTextureID.SceneDepth)  # E: deprecated
    print(ros, gbuffer)

world = carla.Client("localhost", 2000).get_world()
vehicle_methods(unwrap(world.get_actor(1)))
walker_methods(unwrap(world.get_actor(2)))
walker_ai_methods(unwrap(world.get_actor(3)))
traffic_light_methods(unwrap(world.get_actor(4)))
traffic_sign_methods(unwrap(world.get_actor(6)))
sensor_methods(unwrap(world.get_actor(5)))
