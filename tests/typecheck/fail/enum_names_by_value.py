# Enumeration `names` are keyed by name; `values` by value (as in the Python API).
import typesafe_carla.carla as carla

def door(i: int) -> carla.VehicleDoor:
    return carla.VehicleDoor.names[i]  # E: invalid-argument-type

print(door(0))
