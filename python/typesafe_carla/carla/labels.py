# Semantic labels of the simulator's objects (carla.CityObjectLabel), as
# integer constants like the other enumerations. Values of LibCarla ue5-dev's
# rpc::CityObjectLabel (CARLA 0.10.0 has every value but Rock).


from __future__ import annotations

from ._enum import _Enum, _finish


@_finish
class CityObjectLabel(_Enum):
    NONE = 0
    Roads = 1
    Sidewalks = 2
    Buildings = 3
    Walls = 4
    Fences = 5
    Poles = 6
    TrafficLight = 7
    TrafficSigns = 8
    Vegetation = 9
    Terrain = 10
    Sky = 11
    Pedestrians = 12
    Rider = 13
    Car = 14
    Truck = 15
    Bus = 16
    Train = 17
    Motorcycle = 18
    Bicycle = 19
    Static = 20
    Dynamic = 21
    Other = 22
    Water = 23
    RoadLines = 24
    Ground = 25
    Bridge = 26
    RailTrack = 27
    GuardRail = 28
    Rock = 29
    Any = 255
