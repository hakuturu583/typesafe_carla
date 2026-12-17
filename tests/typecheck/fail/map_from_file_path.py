# carla.Map takes the OpenDRIVE text, not a file object or a parsed document:
# both arguments are str.
import typesafe_carla.carla as carla

def load(xodr: list[str]) -> carla.Map:
    return carla.Map("copy", xodr)  # E: invalid-argument-type

print(load(["<OpenDRIVE/>"]).name)
