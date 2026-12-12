// Issue #22: geo-reference and geo projections of the map.
//
// CARLA ue5-dev converts between locations and geo locations with the map's
// geom::GeoProjection (or one given by the caller). CARLA 0.10.0 has no
// projections: only the geo-reference's Mercator approximation
// (GeoLocation::Transform), and no inverse.
//
// Handedness: CARLA locations are left-handed, north is -y (the OpenDRIVE y
// negated), and the C ABI keeps to that on every LibCarla. Not every LibCarla
// does (carla-simulator/carla#10128 and #10382):
//   - ue5-dev's GeoProjection passes y to every projection as the northing,
//     so latitudes come out mirrored north-south about the origin;
//   - 1.0's negates y in GeoProjection's dispatchers (#10128) and again in a
//     UTM projection's <offset> (OffsetTransform): mirrored for UTM with an
//     offset only (#10382, not in 1.0);
//   - ue58-dev's is right; 0.10.0's GeoLocation::Transform is too.
// A LibCarla patch cannot backport the fix: 0.10.0, which CI builds, has no
// GeoProjection.cpp, so the patch would neither apply nor be in it
// (cmake/carla-patches/README.md). Instead the shim asks the linked LibCarla
// how it handles y for a projection of the same kind, and negates y around
// the conversion where it mirrors: right for any LibCarla, whatever its ref.
#include "internal.hpp"

#include <type_traits>

using namespace tsc;

namespace {

#ifdef TSC_HAS_GEO_PROJECTION
namespace cg = carla::geom;

cg::Ellipsoid ellipsoid_of(const tsc_geo_projection_t &p) {
  return cg::Ellipsoid(p.ellipsoid_a, p.ellipsoid_f_inv);
}

cg::GeoProjection projection_to_carla(const tsc_geo_projection_t &p) {
  switch (p.type) {
    case TSC_GEO_PROJECTION_TM:
      return cg::GeoProjection::Make(
          cg::TransverseMercatorParams(p.lat_0, p.lon_0, p.k, p.x_0, p.y_0, ellipsoid_of(p)));
    case TSC_GEO_PROJECTION_UTM: {
      if (p.utm_has_offset == 0) {
        return cg::GeoProjection::Make(
            cg::UniversalTransverseMercatorParams(p.utm_zone, p.utm_north != 0, ellipsoid_of(p)));
      }
      cg::OffsetTransform offset;
      offset.offset_x = p.offset_x;
      offset.offset_y = p.offset_y;
      offset.offset_z = p.offset_z;
      offset.offset_cos_h = p.offset_cos_h;
      offset.offset_sin_h = p.offset_sin_h;
      // Constructed with the offset (rather than assigned): GCC's
      // -Wmaybe-uninitialized misreads an assigned optional once inlined.
      return cg::GeoProjection::Make(
          cg::UniversalTransverseMercatorParams(p.utm_zone, p.utm_north != 0, ellipsoid_of(p), offset));
    }
    case TSC_GEO_PROJECTION_WEB_MERC:
      return cg::GeoProjection::Make(cg::WebMercatorParams(ellipsoid_of(p)));
    case TSC_GEO_PROJECTION_LCC2SP:
      return cg::GeoProjection::Make(cg::LambertConformalConicParams(
          p.lat_0, p.lat_1, p.lat_2, p.lon_0, p.x_0, p.y_0, ellipsoid_of(p)));
    default:
      fail(TSC_INVALID_ARGUMENT, "invalid geo projection type " + std::to_string(p.type));
  }
}

void set_ellipsoid(tsc_geo_projection_t &out, const cg::Ellipsoid &e) {
  out.ellipsoid_a = e.a;
  out.ellipsoid_f_inv = e.f_inv;
}

// One overload per alternative of geom::ProjectionParams.
void fill(tsc_geo_projection_t &out, const cg::TransverseMercatorParams &p) {
  out.type = TSC_GEO_PROJECTION_TM;
  out.lat_0 = p.lat_0;
  out.lon_0 = p.lon_0;
  out.k = p.k;
  out.x_0 = p.x_0;
  out.y_0 = p.y_0;
  set_ellipsoid(out, p.ellps);
}

void fill(tsc_geo_projection_t &out, const cg::UniversalTransverseMercatorParams &p) {
  out.type = TSC_GEO_PROJECTION_UTM;
  out.utm_zone = p.zone;
  out.utm_north = p.north ? 1 : 0;
  set_ellipsoid(out, p.ellps);
  if (p.offset) {
    out.utm_has_offset = 1;
    out.offset_x = p.offset->offset_x;
    out.offset_y = p.offset->offset_y;
    out.offset_z = p.offset->offset_z;
    out.offset_cos_h = p.offset->offset_cos_h;
    out.offset_sin_h = p.offset->offset_sin_h;
  }
}

void fill(tsc_geo_projection_t &out, const cg::WebMercatorParams &p) {
  out.type = TSC_GEO_PROJECTION_WEB_MERC;
  set_ellipsoid(out, p.ellps);
}

void fill(tsc_geo_projection_t &out, const cg::LambertConformalConicParams &p) {
  out.type = TSC_GEO_PROJECTION_LCC2SP;
  out.lat_0 = p.lat_0;
  out.lat_1 = p.lat_1;
  out.lat_2 = p.lat_2;
  out.lon_0 = p.lon_0;
  out.x_0 = p.x_0;
  out.y_0 = p.y_0;
  set_ellipsoid(out, p.ellps);
}

// The caller's projection, or the map's.
cg::GeoProjection projection_or_map(const tsc_map_t *map, const tsc_geo_projection_t *projection) {
  return projection != nullptr ? projection_to_carla(*projection) : map_of(map).GetGeoProjection();
}

cg::Location swap_handedness(cg::Location location) {
  location.y = -location.y;
  return location;
}

// Whether LibCarla's projection takes y as the northing (latitude grows with
// +y): the opposite of CARLA's left-handed locations. Probed at (x, 0) and
// (x, -100).
bool takes_y_as_northing(const cg::GeoProjection &probe, float x) {
  const double origin = probe.TransformToGeoLocation(cg::Location(x, 0.0f, 0.0f)).latitude;
  const double minus_y = probe.TransformToGeoLocation(cg::Location(x, -100.0f, 0.0f)).latitude;
  return !(minus_y > origin);
}

// Whether LibCarla mirrors `projection` north-south, asked of a fixed
// projection of the same kind (UTM with and without an offset apart, as they
// take different paths in GeoProjection.cpp), so a LibCarla that fixes the
// kinds one at a time is still right. Not cached: it is two projections, and
// the mock's handling of y can change at run time (tsc_mock_set_geo_handedness).
bool libcarla_mirrors(const cg::GeoProjection &projection) {
  static const cg::Ellipsoid wgs84(6378137.0, 298.257223563);
  static const cg::GeoProjection tm =
      cg::GeoProjection::Make(cg::TransverseMercatorParams(0.0, 0.0, 1.0, 0.0, 0.0, wgs84));
  static const cg::GeoProjection utm =
      cg::GeoProjection::Make(cg::UniversalTransverseMercatorParams(31, true, wgs84));
  static const cg::GeoProjection utm_with_offset = [] {
    cg::OffsetTransform offset;
    offset.offset_x = 500000.0;
    offset.offset_y = 4000000.0;
    return cg::GeoProjection::Make(cg::UniversalTransverseMercatorParams(31, true, wgs84, offset));
  }();
  static const cg::GeoProjection web_mercator = cg::GeoProjection::Make(cg::WebMercatorParams(wgs84));
  static const cg::GeoProjection lambert = cg::GeoProjection::Make(
      cg::LambertConformalConicParams(45.0, 40.0, 50.0, 0.0, 0.0, 0.0, wgs84));
  return visit(
      [](const auto &params) {
        using T = std::decay_t<decltype(params)>;
        if constexpr (std::is_same_v<T, cg::TransverseMercatorParams>) {
          return takes_y_as_northing(tm, 0.0f);
        } else if constexpr (std::is_same_v<T, cg::UniversalTransverseMercatorParams>) {
          // Without an offset, x is the easting: probe on the central meridian.
          return params.offset ? takes_y_as_northing(utm_with_offset, 0.0f)
                               : takes_y_as_northing(utm, 500000.0f);
        } else if constexpr (std::is_same_v<T, cg::WebMercatorParams>) {
          return takes_y_as_northing(web_mercator, 0.0f);
        } else {
          return takes_y_as_northing(lambert, 0.0f);
        }
      },
      projection.params);
}
#else
[[noreturn]] void no_projections(const char *what) {
  fail(TSC_ERROR, std::string(what) + " needs geo projections, which this LibCarla (" +
                      carla::version() + ") does not have; they are in CARLA ue5-dev");
}
#endif

}  // namespace

extern "C" {

tsc_status_t tsc_map_get_geoprojection(const tsc_map_t *map, tsc_geo_projection_t *out) {
  return TSC_GUARD({
    require_ptr(out, "out");
#ifdef TSC_HAS_GEO_PROJECTION
    tsc_geo_projection_t r{};
    // visit by ADL: boost::variant2 in LibCarla, std::variant in the mock.
    visit([&](const auto &params) { fill(r, params); }, map_of(map).GetGeoProjection().params);
    *out = r;
#else
    map_of(map);
    no_projections("Map.get_geoprojection");
#endif
  });
}

tsc_status_t tsc_map_transform_to_geolocation(const tsc_map_t *map,
                                              const tsc_location_t *location,
                                              const tsc_geo_projection_t *projection,
                                              tsc_geo_location_t *out) {
  return TSC_GUARD({
    require_ptr(out, "out");
    const auto loc = to_carla(*require_ptr(location, "location"));
#ifdef TSC_HAS_GEO_PROJECTION
    const cg::GeoProjection p = projection_or_map(map, projection);
    *out = from_carla(p.TransformToGeoLocation(libcarla_mirrors(p) ? swap_handedness(loc) : loc));
#else
    const auto &m = map_of(map);
    if (projection != nullptr) no_projections("Map.transform_to_geolocation with a projection");
    *out = from_carla(m.GetGeoReference().Transform(loc));
#endif
  });
}

tsc_status_t tsc_map_geolocation_to_transform(const tsc_map_t *map,
                                              const tsc_geo_location_t *geolocation,
                                              const tsc_geo_projection_t *projection,
                                              tsc_location_t *out) {
  return TSC_GUARD({
    require_ptr(out, "out");
    const auto geo = to_carla(*require_ptr(geolocation, "geolocation"));
#ifdef TSC_HAS_GEO_PROJECTION
    const cg::GeoProjection p = projection_or_map(map, projection);
    const cg::Location loc = p.GeoLocationToTransform(geo);
    *out = from_carla(libcarla_mirrors(p) ? swap_handedness(loc) : loc);
#else
    map_of(map);
    (void)geo;
    (void)projection;
    no_projections("Map.geolocation_to_transform");
#endif
  });
}

}  // extern "C"
