# CustomV2XBytes.set_bytes takes a list of byte values; strings go through set_string.
import typesafe_carla.carla as carla

def payload() -> carla.CustomV2XBytes:
    b = carla.CustomV2XBytes()
    b.set_bytes("hello")  # E: invalid-argument-type
    return b

print(payload())
