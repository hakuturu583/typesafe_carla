# Issue #86: wait_queue_signal takes the count from queue_signal_count() and a timeout in seconds.
import typesafe_carla.carla as carla

def use():
    carla.wait_queue_signal(carla.queue_signal_count(), "1s")  # E: invalid-argument-type

use()
