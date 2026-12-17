# Geo-referencing (issue #22): GeoLocation, and the geo projections of CARLA
# ue5-dev (geom::GeoProjection). Map.get_geoprojection returns one of the four
# projection classes as a GeoProjection (a Union); isinstance() tells which.


from __future__ import annotations

from ctypes import (
    Array,
)
from math import cos, inf, sin
from typing import Optional, Union

from ._eq import _fields_eq_exact
from ._ffi import CGeoLocation, CGeoProjection
from ._fmt import fmt_f
from ._rt import _unwrap
from .geometry import Location, Vector3D, _location_ref

TSC_GEO_PROJECTION_TM = 0
TSC_GEO_PROJECTION_UTM = 1
TSC_GEO_PROJECTION_WEB_MERC = 2
TSC_GEO_PROJECTION_LCC2SP = 3


class GeoLocation:
    latitude: float
    longitude: float
    altitude: float
    __slots__ = ("latitude", "longitude", "altitude")

    def __init__(self, latitude: float = 0.0, longitude: float = 0.0, altitude: float = 0.0) -> None:
        self.latitude = latitude
        self.longitude = longitude
        self.altitude = altitude

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, GeoLocation):
            return NotImplemented
        return (
            self.latitude == other.latitude
            and self.longitude == other.longitude
            and self.altitude == other.altitude
        )

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def _to_c(self) -> CGeoLocation:
        return CGeoLocation(self.latitude, self.longitude, self.altitude)

    @staticmethod
    def _from_c(c: CGeoLocation) -> GeoLocation:
        return GeoLocation(c.latitude, c.longitude, c.altitude)

    def __repr__(self) -> str:
        return (
            f"GeoLocation(latitude={fmt_f(self.latitude)}, longitude={fmt_f(self.longitude)}, "
            f"altitude={fmt_f(self.altitude)})"
        )


class GeoEllipsoid:
    """Semi-major axis `a` (m) and inverse flattening `f_inv` (inf: a sphere)."""

    a: float
    f_inv: float
    __slots__ = ("a", "f_inv")

    def __init__(self, a: float = 6378137.0, f_inv: float = inf) -> None:
        self.a = a
        self.f_inv = f_inv

    def __eq__(self, other: object) -> bool:
        return _fields_eq_exact(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return f"GeoEllipsoid(a={self.a}, f_inv={self.f_inv})"


class GeoOffsetTransform:
    """The offset of a UTM projection (OpenDRIVE <offset>)."""

    offset_x: float
    offset_y: float
    offset_z: float
    offset_cos_h: float
    offset_sin_h: float
    __slots__ = ("offset_x", "offset_y", "offset_z", "offset_cos_h", "offset_sin_h")

    def __init__(
        self, offset_x: float = 0.0, offset_y: float = 0.0, offset_z: float = 0.0, offset_hdg: float = 0.0
    ) -> None:
        self.offset_x = offset_x
        self.offset_y = offset_y
        self.offset_z = offset_z
        self.offset_cos_h = cos(-offset_hdg)
        self.offset_sin_h = sin(-offset_hdg)

    def ApplyTransformation(self, location: Vector3D) -> Location:
        """As LibCarla's OffsetTransform::ApplyTransformation (float results).

        location: Location (a Vector3D is accepted as in the Python API)."""
        loc = _location_ref(
            location, "[tsc-compat] a Vector3D passed as a Location to GeoOffsetTransform.ApplyTransformation"
        )
        tx = loc.x + self.offset_x
        ty = -loc.y + self.offset_y
        x = tx * self.offset_cos_h - ty * self.offset_sin_h
        y = tx * self.offset_sin_h + ty * self.offset_cos_h
        return Location(x, y, loc.z + self.offset_z)  # rounded to float32 by Location

    def __eq__(self, other: object) -> bool:
        return _fields_eq_exact(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return (
            f"GeoOffsetTransform(offset_x={self.offset_x}, offset_y={self.offset_y}, "
            f"offset_z={self.offset_z}, offset_cos_h={self.offset_cos_h}, "
            f"offset_sin_h={self.offset_sin_h})"
        )


def _offset_eq(a: Optional[GeoOffsetTransform], b: Optional[GeoOffsetTransform]) -> bool:
    if a is None or b is None:
        return a is None and b is None
    return _unwrap(a) == _unwrap(b)


def _ellipsoid_or_default(ellps: Optional[GeoEllipsoid]) -> GeoEllipsoid:
    return GeoEllipsoid() if ellps is None else _unwrap(ellps)


def _c_projection(
    kind: int,
    ellps: GeoEllipsoid,
    lat_0: float = 0.0,
    lat_1: float = 0.0,
    lat_2: float = 0.0,
    lon_0: float = 0.0,
    k: float = 0.0,
    x_0: float = 0.0,
    y_0: float = 0.0,
    zone: int = 0,
    north: bool = False,
    offset: Optional[GeoOffsetTransform] = None,
) -> CGeoProjection:
    o = GeoOffsetTransform() if offset is None else _unwrap(offset)
    return CGeoProjection(
        int(kind),
        int(zone),
        int(int(north)),
        int(int(offset is not None)),
        ellps.a,
        ellps.f_inv,
        lat_0,
        lat_1,
        lat_2,
        lon_0,
        k,
        x_0,
        y_0,
        o.offset_x,
        o.offset_y,
        o.offset_z,
        o.offset_cos_h,
        o.offset_sin_h,
    )


class GeoProjectionTM:
    """Transverse Mercator."""

    lat_0: float
    lon_0: float
    k: float
    x_0: float
    y_0: float
    ellps: GeoEllipsoid
    __slots__ = ("lat_0", "lon_0", "k", "x_0", "y_0", "ellps")

    def __init__(
        self,
        lat_0: float = 0.0,
        lon_0: float = 0.0,
        k: float = 1.0,
        x_0: float = 0.0,
        y_0: float = 0.0,
        ellps: Optional[GeoEllipsoid] = None,
    ) -> None:
        self.lat_0 = lat_0
        self.lon_0 = lon_0
        self.k = k
        self.x_0 = x_0
        self.y_0 = y_0
        self.ellps = _ellipsoid_or_default(ellps)

    def _to_c(self) -> CGeoProjection:
        return _c_projection(
            TSC_GEO_PROJECTION_TM,
            self.ellps,
            lat_0=self.lat_0,
            lon_0=self.lon_0,
            k=self.k,
            x_0=self.x_0,
            y_0=self.y_0,
        )

    def __eq__(self, other: object) -> bool:
        return _fields_eq_exact(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return (
            f"GeoProjectionTM(lat_0={self.lat_0}, lon_0={self.lon_0}, k={self.k}, "
            f"x_0={self.x_0}, y_0={self.y_0}, ellps={self.ellps})"
        )


class GeoProjectionUTM:
    """Universal Transverse Mercator."""

    zone: int
    north: bool
    ellps: GeoEllipsoid
    offset: Optional[GeoOffsetTransform]
    __slots__ = ("zone", "north", "ellps", "offset")

    def __init__(
        self,
        zone: int = 31,
        north: bool = True,
        ellps: Optional[GeoEllipsoid] = None,
        offset: Optional[GeoOffsetTransform] = None,
    ) -> None:
        self.zone = zone
        self.north = north
        self.ellps = _ellipsoid_or_default(ellps)
        self.offset = offset

    def _to_c(self) -> CGeoProjection:
        return _c_projection(
            TSC_GEO_PROJECTION_UTM, self.ellps, zone=self.zone, north=self.north, offset=self.offset
        )

    def __eq__(self, other: object) -> bool:
        """The offsets match if both are None or both are equal."""
        if not isinstance(other, GeoProjectionUTM):
            return NotImplemented
        return (
            self.zone == other.zone
            and self.north == other.north
            and self.ellps == other.ellps
            and _offset_eq(self.offset, other.offset)
        )

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return f"GeoProjectionUTM(zone={self.zone}, north={self.north}, ellps={self.ellps})"


class GeoProjectionWebMerc:
    """Web Mercator."""

    ellps: GeoEllipsoid
    __slots__ = ("ellps",)

    def __init__(self, ellps: Optional[GeoEllipsoid] = None) -> None:
        self.ellps = _ellipsoid_or_default(ellps)

    def _to_c(self) -> CGeoProjection:
        return _c_projection(TSC_GEO_PROJECTION_WEB_MERC, self.ellps)

    def __eq__(self, other: object) -> bool:
        return _fields_eq_exact(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return f"GeoProjectionWebMerc(ellps={self.ellps})"


class GeoProjectionLCC2SP:
    """Lambert Conformal Conic with two standard parallels."""

    lat_0: float
    lat_1: float
    lat_2: float
    lon_0: float
    x_0: float
    y_0: float
    ellps: GeoEllipsoid
    __slots__ = ("lat_0", "lat_1", "lat_2", "lon_0", "x_0", "y_0", "ellps")

    def __init__(
        self,
        lat_0: float = 0.0,
        lat_1: float = 0.0,
        lat_2: float = 0.0,
        lon_0: float = 0.0,
        x_0: float = 0.0,
        y_0: float = 0.0,
        ellps: Optional[GeoEllipsoid] = None,
    ) -> None:
        self.lat_0 = lat_0
        self.lat_1 = lat_1
        self.lat_2 = lat_2
        self.lon_0 = lon_0
        self.x_0 = x_0
        self.y_0 = y_0
        self.ellps = _ellipsoid_or_default(ellps)

    def _to_c(self) -> CGeoProjection:
        return _c_projection(
            TSC_GEO_PROJECTION_LCC2SP,
            self.ellps,
            lat_0=self.lat_0,
            lat_1=self.lat_1,
            lat_2=self.lat_2,
            lon_0=self.lon_0,
            x_0=self.x_0,
            y_0=self.y_0,
        )

    def __eq__(self, other: object) -> bool:
        return _fields_eq_exact(self, other)

    def __ne__(self, other: object) -> bool:
        return not (self == other)

    __hash__ = object.__hash__  # identity, as the Python API's

    def __repr__(self) -> str:
        return (
            f"GeoProjectionLCC2SP(lat_0={self.lat_0}, lat_1={self.lat_1}, "
            f"lat_2={self.lat_2}, lon_0={self.lon_0}, x_0={self.x_0}, y_0={self.y_0}, "
            f"ellps={self.ellps})"
        )


# What Map.get_geoprojection returns.
GeoProjection = Union[GeoProjectionTM, GeoProjectionUTM, GeoProjectionWebMerc, GeoProjectionLCC2SP]


def _projection_arg(p: GeoProjection) -> CGeoProjection:
    """A projection argument: one of the four classes."""
    if isinstance(p, (GeoProjectionTM, GeoProjectionUTM, GeoProjectionWebMerc, GeoProjectionLCC2SP)):
        return p._to_c()
    raise TypeError(
        "a geo projection must be a GeoProjectionTM, GeoProjectionUTM, GeoProjectionWebMerc or GeoProjectionLCC2SP"
    )


def _projection_ptr(projection: Optional[GeoProjection]) -> Optional[Array[CGeoProjection]]:
    """An optional projection argument for the C ABI: NULL (the map's) for None."""
    if projection is None:
        return None
    p = (CGeoProjection * 1)()
    p[0] = _projection_arg(projection)
    return p


def _projection_from_c(c: CGeoProjection) -> GeoProjection:
    e = GeoEllipsoid(c.ellipsoid_a, c.ellipsoid_f_inv)
    kind = int(c.type)
    if kind == TSC_GEO_PROJECTION_UTM:
        offset: Optional[GeoOffsetTransform] = None
        if int(c.utm_has_offset) != 0:
            o = GeoOffsetTransform(c.offset_x, c.offset_y, c.offset_z)
            o.offset_cos_h = c.offset_cos_h
            o.offset_sin_h = c.offset_sin_h
            offset = o
        return GeoProjectionUTM(int(c.utm_zone), int(c.utm_north) != 0, e, offset)
    if kind == TSC_GEO_PROJECTION_WEB_MERC:
        return GeoProjectionWebMerc(e)
    if kind == TSC_GEO_PROJECTION_LCC2SP:
        return GeoProjectionLCC2SP(c.lat_0, c.lat_1, c.lat_2, c.lon_0, c.x_0, c.y_0, e)
    return GeoProjectionTM(c.lat_0, c.lon_0, c.k, c.x_0, c.y_0, e)
