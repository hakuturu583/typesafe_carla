# Weather.


from __future__ import annotations

from ctypes import (
    c_int32,
)
from typing import ClassVar

from ._eq import _fields_eq
from ._ffi import (
    CWeather,
    tsc_weather_preset,
    tsc_world_get_weather,
    tsc_world_is_weather_enabled,
    tsc_world_set_weather,
)
from ._fmt import fmt_fields
from ._rt import _cstr, _f32
from .errors import _check
from .world import World


class WeatherParameters:
    """Weather of the simulation. Presets: the class attributes
    (WeatherParameters.ClearNoon, ...) or WeatherParameters.preset("ClearNoon")."""

    _cloudiness: float
    _precipitation: float
    _precipitation_deposits: float
    _wind_intensity: float
    _sun_azimuth_angle: float
    _sun_altitude_angle: float
    _fog_density: float
    _fog_distance: float
    _fog_falloff: float
    _wetness: float
    _scattering_intensity: float
    _mie_scattering_scale: float
    _rayleigh_scattering_scale: float
    _dust_storm: float
    __slots__ = (
        "_cloudiness",
        "_precipitation",
        "_precipitation_deposits",
        "_wind_intensity",
        "_sun_azimuth_angle",
        "_sun_altitude_angle",
        "_fog_density",
        "_fog_distance",
        "_fog_falloff",
        "_wetness",
        "_scattering_intensity",
        "_mie_scattering_scale",
        "_rayleigh_scattering_scale",
        "_dust_storm",
    )

    # LibCarla's 23 named presets (issue #33), read from the LibCarla the
    # library was built with. As in the Python API, each is one shared object:
    # changing a field of WeatherParameters.ClearNoon changes the preset for
    # the whole program; copy it first (WeatherParameters.preset("ClearNoon")
    # returns a new object).
    ClearNight: ClassVar[WeatherParameters]
    ClearNoon: ClassVar[WeatherParameters]
    ClearSunset: ClassVar[WeatherParameters]
    CloudyNight: ClassVar[WeatherParameters]
    CloudyNoon: ClassVar[WeatherParameters]
    CloudySunset: ClassVar[WeatherParameters]
    Default: ClassVar[WeatherParameters]
    DustStorm: ClassVar[WeatherParameters]
    HardRainNight: ClassVar[WeatherParameters]
    HardRainNoon: ClassVar[WeatherParameters]
    HardRainSunset: ClassVar[WeatherParameters]
    MidRainSunset: ClassVar[WeatherParameters]
    MidRainyNight: ClassVar[WeatherParameters]
    MidRainyNoon: ClassVar[WeatherParameters]
    SoftRainNight: ClassVar[WeatherParameters]
    SoftRainNoon: ClassVar[WeatherParameters]
    SoftRainSunset: ClassVar[WeatherParameters]
    WetCloudyNight: ClassVar[WeatherParameters]
    WetCloudyNoon: ClassVar[WeatherParameters]
    WetCloudySunset: ClassVar[WeatherParameters]
    WetNight: ClassVar[WeatherParameters]
    WetNoon: ClassVar[WeatherParameters]
    WetSunset: ClassVar[WeatherParameters]

    def __init__(
        self,
        cloudiness: float = 0.0,
        precipitation: float = 0.0,
        precipitation_deposits: float = 0.0,
        wind_intensity: float = 0.0,
        sun_azimuth_angle: float = 0.0,
        sun_altitude_angle: float = 0.0,
        fog_density: float = 0.0,
        fog_distance: float = 0.0,
        fog_falloff: float = 0.0,
        wetness: float = 0.0,
        scattering_intensity: float = 0.0,
        mie_scattering_scale: float = 0.0,
        rayleigh_scattering_scale: float = 0.0331,
        dust_storm: float = 0.0,
    ) -> None:
        self.cloudiness = cloudiness
        self.precipitation = precipitation
        self.precipitation_deposits = precipitation_deposits
        self.wind_intensity = wind_intensity
        self.sun_azimuth_angle = sun_azimuth_angle
        self.sun_altitude_angle = sun_altitude_angle
        self.fog_density = fog_density
        self.fog_distance = fog_distance
        self.fog_falloff = fog_falloff
        self.wetness = wetness
        self.scattering_intensity = scattering_intensity
        self.mie_scattering_scale = mie_scattering_scale
        self.rayleigh_scattering_scale = rayleigh_scattering_scale
        self.dust_storm = dust_storm

    @property
    def cloudiness(self) -> float:
        return self._cloudiness

    @cloudiness.setter
    def cloudiness(self, v: float) -> None:
        self._cloudiness = _f32(v)

    @property
    def precipitation(self) -> float:
        return self._precipitation

    @precipitation.setter
    def precipitation(self, v: float) -> None:
        self._precipitation = _f32(v)

    @property
    def precipitation_deposits(self) -> float:
        return self._precipitation_deposits

    @precipitation_deposits.setter
    def precipitation_deposits(self, v: float) -> None:
        self._precipitation_deposits = _f32(v)

    @property
    def wind_intensity(self) -> float:
        return self._wind_intensity

    @wind_intensity.setter
    def wind_intensity(self, v: float) -> None:
        self._wind_intensity = _f32(v)

    @property
    def sun_azimuth_angle(self) -> float:
        return self._sun_azimuth_angle

    @sun_azimuth_angle.setter
    def sun_azimuth_angle(self, v: float) -> None:
        self._sun_azimuth_angle = _f32(v)

    @property
    def sun_altitude_angle(self) -> float:
        return self._sun_altitude_angle

    @sun_altitude_angle.setter
    def sun_altitude_angle(self, v: float) -> None:
        self._sun_altitude_angle = _f32(v)

    @property
    def fog_density(self) -> float:
        return self._fog_density

    @fog_density.setter
    def fog_density(self, v: float) -> None:
        self._fog_density = _f32(v)

    @property
    def fog_distance(self) -> float:
        return self._fog_distance

    @fog_distance.setter
    def fog_distance(self, v: float) -> None:
        self._fog_distance = _f32(v)

    @property
    def fog_falloff(self) -> float:
        return self._fog_falloff

    @fog_falloff.setter
    def fog_falloff(self, v: float) -> None:
        self._fog_falloff = _f32(v)

    @property
    def wetness(self) -> float:
        return self._wetness

    @wetness.setter
    def wetness(self, v: float) -> None:
        self._wetness = _f32(v)

    @property
    def scattering_intensity(self) -> float:
        return self._scattering_intensity

    @scattering_intensity.setter
    def scattering_intensity(self, v: float) -> None:
        self._scattering_intensity = _f32(v)

    @property
    def mie_scattering_scale(self) -> float:
        return self._mie_scattering_scale

    @mie_scattering_scale.setter
    def mie_scattering_scale(self, v: float) -> None:
        self._mie_scattering_scale = _f32(v)

    @property
    def rayleigh_scattering_scale(self) -> float:
        return self._rayleigh_scattering_scale

    @rayleigh_scattering_scale.setter
    def rayleigh_scattering_scale(self, v: float) -> None:
        self._rayleigh_scattering_scale = _f32(v)

    @property
    def dust_storm(self) -> float:
        return self._dust_storm

    @dust_storm.setter
    def dust_storm(self, v: float) -> None:
        self._dust_storm = _f32(v)

    @staticmethod
    def preset(name: str) -> WeatherParameters:
        """LibCarla's named preset, e.g. "HardRainNoon". Raises IndexError if unknown."""
        out = (CWeather * (1))()
        _check(tsc_weather_preset(*_cstr(name), out))
        return WeatherParameters._from_c(out[0])

    def __eq__(self, other: object) -> bool:
        """Every field, exact in float32, as LibCarla."""
        return _fields_eq(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return fmt_fields("WeatherParameters", self)

    def _to_c(self) -> CWeather:
        return CWeather(
            self.cloudiness,
            self.precipitation,
            self.precipitation_deposits,
            self.wind_intensity,
            self.sun_azimuth_angle,
            self.sun_altitude_angle,
            self.fog_density,
            self.fog_distance,
            self.fog_falloff,
            self.wetness,
            self.scattering_intensity,
            self.mie_scattering_scale,
            self.rayleigh_scattering_scale,
            self.dust_storm,
        )

    @staticmethod
    def _from_c(c: CWeather) -> WeatherParameters:
        return WeatherParameters(
            c.cloudiness,
            c.precipitation,
            c.precipitation_deposits,
            c.wind_intensity,
            c.sun_azimuth_angle,
            c.sun_altitude_angle,
            c.fog_density,
            c.fog_distance,
            c.fog_falloff,
            c.wetness,
            c.scattering_intensity,
            c.mie_scattering_scale,
            c.rayleigh_scattering_scale,
            c.dust_storm,
        )


# The presets: one shared object each, as in the Python API (see above).
for _name in (
    "ClearNight",
    "ClearNoon",
    "ClearSunset",
    "CloudyNight",
    "CloudyNoon",
    "CloudySunset",
    "Default",
    "DustStorm",
    "HardRainNight",
    "HardRainNoon",
    "HardRainSunset",
    "MidRainSunset",
    "MidRainyNight",
    "MidRainyNoon",
    "SoftRainNight",
    "SoftRainNoon",
    "SoftRainSunset",
    "WetCloudyNight",
    "WetCloudyNoon",
    "WetCloudySunset",
    "WetNight",
    "WetNoon",
    "WetSunset",
):
    setattr(WeatherParameters, _name, WeatherParameters.preset(_name))
del _name


def _World__get_weather(self: World) -> WeatherParameters:
    out = (CWeather * (1))()
    _check(tsc_world_get_weather(self._h.ptr, out))
    return WeatherParameters._from_c(out[0])


def _World__is_weather_enabled(self: World) -> bool:
    """False when the server does not simulate weather (set_weather is then ignored)."""
    out = (c_int32 * (1))()
    _check(tsc_world_is_weather_enabled(self._h.ptr, out))
    return int(out[0]) != 0


def _World__set_weather(self: World, weather: WeatherParameters) -> None:
    w = (CWeather * (1))()
    w[0] = weather._to_c()
    _check(tsc_world_set_weather(self._h.ptr, w))
