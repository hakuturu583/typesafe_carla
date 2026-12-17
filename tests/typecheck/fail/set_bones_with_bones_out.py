# set_bones takes a WalkerBoneControlIn; get_bones returns a WalkerBoneControlOut.
import typesafe_carla.carla as carla

def copy_pose(walker: carla.Walker):
    walker.set_bones(walker.get_bones())  # E: invalid-argument-type

copy_pose(carla.Client("localhost", 2000).get_world().get_actors()[0].as_walker())
