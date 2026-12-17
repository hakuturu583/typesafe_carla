# CARLA ue58-dev left the failure state out of the per-tick actor records and
# dropped Vehicle::GetFailureState with it: built for that ref, a program that
# reads the failure state raises.
# carla-ref: ue58-dev
# expect-error: Vehicle.get_failure_state is not in LibCarla ue58-dev
import typesafe_carla.carla as carla

def rolled_over(vehicle: carla.Vehicle) -> bool:
    return vehicle.get_failure_state() == carla.VehicleFailureState.Rollover

rolled_over(carla.Client("localhost", 2000).get_world().get_actors()[0].as_vehicle())
