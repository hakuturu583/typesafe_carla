# A custom pose is built from (name, Transform) pairs or bone_transform values.
import typesafe_carla.carla as carla

def pose(walker: carla.Walker):
    walker.set_bones(carla.WalkerBoneControlIn([("crl_hips__C", carla.Location(0.0, 0.0, 1.0))]))  # E: invalid-argument-type

pose(carla.Client("localhost", 2000).get_world().get_actors()[0].as_walker())
