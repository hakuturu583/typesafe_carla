# An Optional value used as an operand without a None check.
from typing import Optional
import typesafe_carla.carla as carla

def optional_operand(v: carla.Vector3D, o: Optional[carla.Location]) -> carla.Vector3D:
    return v + o  # E: unsupported-operator
