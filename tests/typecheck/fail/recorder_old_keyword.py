# The recorder takes the official keyword `name`, not `filename`.
import typesafe_carla.carla as carla

def record(client: carla.Client):
    client.start_recorder(filename="run.log")  # E: missing-argument, unknown-argument

record(carla.Client("localhost", 2000))
