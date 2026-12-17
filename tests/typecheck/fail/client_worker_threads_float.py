# worker_threads is a thread count (an int).
import typesafe_carla.carla as carla

client = carla.Client("localhost", 2000, worker_threads=1.5)  # E: invalid-argument-type
