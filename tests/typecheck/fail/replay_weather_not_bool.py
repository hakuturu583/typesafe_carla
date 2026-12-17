# replay_weather is a bool, not a string.
import typesafe_carla.carla as carla

def replay(client: carla.Client):
    client.replay_file("run.log", replay_weather="yes")  # E: invalid-argument-type

replay(carla.Client("localhost", 2000))
