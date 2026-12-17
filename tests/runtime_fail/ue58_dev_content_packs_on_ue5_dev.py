# Client.get_content_packs is CARLA ue58-dev only: built for ue5-dev, whose
# LibCarla has no content packs, the call raises.
# carla-ref: ue5-dev
# expect-error: Client.get_content_packs is not in LibCarla ue5-dev
import typesafe_carla.carla as carla

def packs(client: carla.Client):
    for pack in client.get_content_packs():
        print(pack.name)

packs(carla.Client("localhost", 2000))
