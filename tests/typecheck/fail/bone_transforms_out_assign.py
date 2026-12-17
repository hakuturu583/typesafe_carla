# WalkerBoneControlOut.bone_transforms is read-only, as in the Python API
# (issue #84: each read gives a new list of copies).
import typesafe_carla.carla as carla

def clear(walker: carla.Walker):
    bones = walker.get_bones()
    bones.bone_transforms = []  # E: invalid-assignment

clear(carla.Client("localhost", 2000).get_world().get_actors()[0].as_walker())
