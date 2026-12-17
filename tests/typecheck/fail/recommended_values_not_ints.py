# ActorAttribute.recommended_values are strings, whatever the attribute type.
import typesafe_carla.carla as carla

def wheel_counts(bp: carla.ActorBlueprint) -> list[int]:
    return bp.get_attribute("number_of_wheels").recommended_values  # E: invalid-explicit-return

lib = carla.Client("localhost", 2000).get_world().get_blueprint_library()
print(wheel_counts(lib.find("vehicle.tesla.model3")))
