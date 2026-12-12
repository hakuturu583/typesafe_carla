// In-memory stand-in for the subset of LibCarla used by typesafe_carla.
//
// Class names, member names and signatures mirror LibCarla (CARLA UE5, ue5-dev) so that the
// shim in native/src compiles unchanged against either. The "server" is a
// process-wide in-memory episode keyed by host:port with a toy vehicle model.
// It exists for tests and for developing without a running CARLA server; it is
// not a simulator.
#pragma once

#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "carla/rpc/CustomV2XBytes.h"  // issue #42

#define TSC_MOCK_LIBCARLA 1

// Mock-only test hooks (not in ffi.h; exported by the mock build only, as
// tsc_* symbols): what the shim last passed to LibCarla where the server has
// nothing to read it back. Tests declare them themselves.
#define TSC_MOCK_HOOK extern "C" __attribute__((visibility("default")))
TSC_MOCK_HOOK size_t tsc_mock_last_worker_threads(void);  // Client(host, port, worker_threads)
TSC_MOCK_HOOK uint16_t tsc_mock_last_map_layers(void);    // LoadWorld / LoadWorldIfDifferent
// Live G-buffer subscriptions of the process (ListenToGBuffer minus a
// successful StopGBuffer), leaked ones included.
TSC_MOCK_HOOK size_t tsc_mock_gbuffer_subscriptions(void);
// Issue #86: deliver each tick's measurements and OnTick snapshots that many
// milliseconds after the tick, on a worker thread (0, the default: in the
// ticking call). Models LibCarla's streaming threads, whose data can arrive
// after World::Tick has returned.
TSC_MOCK_HOOK void tsc_mock_set_delivery_delay_ms(uint32_t milliseconds);
// Issue #122: World::Tick, World::WaitForTick and Client::LoadWorld /
// ReloadWorld take that many milliseconds more (0, the default: none), as
// they do on a real server, outside any lock of the mock.
TSC_MOCK_HOOK void tsc_mock_set_call_delay_ms(uint32_t milliseconds);
// How GeoProjection handles CARLA's left-handed y (native/src/geo.cpp), as
// the LibCarla of a CARLA ref does: 0 (the default) ue5-dev, which takes y as
// the northing (mirrored but for UTM with an offset); 1 CARLA 1.0, which
// negates it, twice for UTM with an offset (mirrored there only); 2 ue58-dev,
// right everywhere.
TSC_MOCK_HOOK void tsc_mock_set_geo_handedness(uint32_t libcarla);
#undef TSC_MOCK_HOOK

namespace carla {

template <typename T>
using SharedPtr = std::shared_ptr<T>;

constexpr const char *version() { return "0.10.0-mock"; }

class time_duration {
 public:
  static constexpr time_duration milliseconds(size_t timeout) {
    return time_duration(std::chrono::milliseconds(timeout));
  }
  constexpr time_duration() noexcept : _milliseconds(0) {}
  template <typename Rep, typename Period>
  constexpr time_duration(std::chrono::duration<Rep, Period> d) noexcept
      : _milliseconds(std::chrono::duration_cast<std::chrono::milliseconds>(d)) {}
  constexpr size_t milliseconds() const noexcept {
    return static_cast<size_t>(_milliseconds.count());
  }

 private:
  std::chrono::milliseconds _milliseconds;
};

namespace geom {

class Vector3D {
 public:
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  Vector3D() = default;
  Vector3D(float ix, float iy, float iz) : x(ix), y(iy), z(iz) {}
};

struct Vector2D {
  float x = 0.0f;
  float y = 0.0f;
  Vector2D() = default;
  Vector2D(float ix, float iy) : x(ix), y(iy) {}
};

class Location : public Vector3D {
 public:
  Location() = default;
  using Vector3D::Vector3D;
  Location(const Vector3D &v) : Vector3D(v) {}
};

class Rotation {
 public:
  float pitch = 0.0f;
  float yaw = 0.0f;
  float roll = 0.0f;
  Rotation() = default;
  Rotation(float p, float y, float r) : pitch(p), yaw(y), roll(r) {}
};

class Transform {
 public:
  Location location;
  Rotation rotation;
  Transform() = default;
  Transform(const Location &l) : location(l) {}
  Transform(const Location &l, const Rotation &r) : location(l), rotation(r) {}
  // Row major, with ue5-dev's rotation sign convention (CARLA 0.10.0 has the
  // opposite sign on the pitch and roll terms).
  std::array<float, 16> GetMatrix() const {
    const auto r = RotationMatrix();
    return {r[0], r[1], r[2], location.x, r[3], r[4], r[5], location.y,
            r[6], r[7], r[8], location.z, 0.0f, 0.0f, 0.0f, 1.0f};
  }
  std::array<float, 16> GetInverseMatrix() const {
    const auto r = RotationMatrix();  // the inverse rotation is the transpose
    const float l[3] = {location.x, location.y, location.z};
    float a[3];
    for (int i = 0; i < 3; ++i) a[i] = -(r[i] * l[0] + r[3 + i] * l[1] + r[6 + i] * l[2]);
    return {r[0], r[3], r[6], a[0], r[1], r[4], r[7], a[1],
            r[2], r[5], r[8], a[2], 0.0f, 0.0f, 0.0f, 1.0f};
  }

 private:
  std::array<float, 9> RotationMatrix() const {
    constexpr float k = 3.14159265358979323846f / 180.0f;
    const float cy = std::cos(rotation.yaw * k), sy = std::sin(rotation.yaw * k);
    const float cr = std::cos(rotation.roll * k), sr = std::sin(rotation.roll * k);
    const float cp = std::cos(rotation.pitch * k), sp = std::sin(rotation.pitch * k);
    return {cp * cy, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
            cp * sy, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
            -sp,     cp * sr,                cp * cr};
  }
};

class BoundingBox {
 public:
  BoundingBox() = default;
  BoundingBox(const Location &l, const Vector3D &e, const Rotation &r = Rotation())
      : location(l), extent(e), rotation(r) {}
  Location location;
  Vector3D extent;
  Rotation rotation;
};

// Issue #22: geo-reference and projections, mirroring LibCarla ue5-dev
// (carla/geom/GeoLocation.h, GeoProjection.h, GeoProjectionsParams.h). The
// mock's projections are a local equirectangular approximation, not the real
// ones: they only need to round-trip, and to handle y as LibCarla does
// (tsc_mock_set_geo_handedness).
class GeoLocation {
 public:
  double latitude = 0.0;
  double longitude = 0.0;
  double altitude = 0.0;
  GeoLocation() = default;
  GeoLocation(double latitude, double longitude, double altitude)
      : latitude(latitude), longitude(longitude), altitude(altitude) {}
};

class Ellipsoid {
 public:
  Ellipsoid() = default;
  Ellipsoid(double a, double f_inv) : a(a), f_inv(f_inv) {}
  double a = 6378137.0;
  double f_inv = std::numeric_limits<double>::infinity();
};

class OffsetTransform {
 public:
  OffsetTransform() = default;
  double offset_x = 0.0;
  double offset_y = 0.0;
  double offset_z = 0.0;
  double offset_cos_h = 1.0;
  double offset_sin_h = 0.0;
  // As in LibCarla: from a (left-handed) CARLA location to the projected
  // easting/northing, y negated, and back.
  Location ApplyTransformation(const Location &location) const;
  Location ApplyInverseTransformation(const Location &location) const;
};

class TransverseMercatorParams {
 public:
  TransverseMercatorParams() = default;
  TransverseMercatorParams(double lat_0, double lon_0, double k, double x_0, double y_0,
                           Ellipsoid ellps)
      : lat_0(lat_0), lon_0(lon_0), k(k), x_0(x_0), y_0(y_0), ellps(ellps) {}
  double lat_0 = 0.0;
  double lon_0 = 0.0;
  double k = 1.0;
  double x_0 = 0.0;
  double y_0 = 0.0;
  Ellipsoid ellps = Ellipsoid();
};

class UniversalTransverseMercatorParams {
 public:
  UniversalTransverseMercatorParams() = default;
  UniversalTransverseMercatorParams(int zone, bool north, Ellipsoid ellps,
                                    std::optional<OffsetTransform> offset = std::nullopt)
      : zone(zone), north(north), ellps(ellps), offset(offset) {}
  int zone = 31;
  bool north = true;
  Ellipsoid ellps = Ellipsoid();
  std::optional<OffsetTransform> offset;  // boost::optional in LibCarla
};

class WebMercatorParams {
 public:
  WebMercatorParams() = default;
  WebMercatorParams(Ellipsoid ellps) : ellps(ellps) {}
  Ellipsoid ellps = Ellipsoid();
};

class LambertConformalConicParams {
 public:
  LambertConformalConicParams() = default;
  LambertConformalConicParams(double lat_0, double lat_1, double lat_2, double lon_0, double x_0,
                              double y_0, Ellipsoid ellps)
      : lat_0(lat_0), lat_1(lat_1), lat_2(lat_2), lon_0(lon_0), x_0(x_0), y_0(y_0), ellps(ellps) {}
  double lat_0 = 0.0;
  double lat_1 = -5.0;
  double lat_2 = 5.0;
  double lon_0 = 0.0;
  double x_0 = 0.0;
  double y_0 = 0.0;
  Ellipsoid ellps = Ellipsoid();
};

// boost::variant2::variant in LibCarla.
using ProjectionParams = std::variant<TransverseMercatorParams, UniversalTransverseMercatorParams,
                                      WebMercatorParams, LambertConformalConicParams>;

struct GeoProjection {
  template <typename T>
  static GeoProjection Make(T &&args) {
    GeoProjection r = {};
    r.params = ProjectionParams(std::forward<T>(args));
    return r;
  }
  ProjectionParams params;
  Location GeoLocationToTransform(const GeoLocation &geolocation) const;
  GeoLocation TransformToGeoLocation(const Location &location) const;
};

}  // namespace geom

class FileSystem {
 public:
  static void ValidateFilePath(std::string &filepath, const std::string &ext = "");
};

namespace road {

using RoadId = uint32_t;
using LaneId = int32_t;
using SectionId = uint32_t;
using JuncId = int32_t;
using SignId = std::string;

struct LaneValidity {
 public:
  LaneValidity(LaneId from_lane, LaneId to_lane) : _from_lane(from_lane), _to_lane(to_lane) {}
  road::LaneId _from_lane;
  road::LaneId _to_lane;
};

namespace element {

// road::element::LaneMarking (constructed from a RoadInfoMarkRecord in LibCarla).
struct LaneMarking {
  enum class Type {
    Other,
    Broken,
    Solid,
    SolidSolid,
    SolidBroken,
    BrokenSolid,
    BrokenBroken,
    BottsDots,
    Grass,
    Curb,
    None
  };
  enum class Color : uint8_t {
    Standard = 0u,
    Blue = 1u,
    Green = 2u,
    Red = 3u,
    White = Standard,
    Yellow = 4u,
    Other = 5u
  };
  enum class LaneChange : uint8_t { None = 0x00, Right = 0x01, Left = 0x02, Both = 0x03 };
  LaneMarking(Type t, Color c, LaneChange l, double w) : type(t), color(c), lane_change(l), width(w) {}
  Type type = Type::None;
  Color color = Color::Standard;
  LaneChange lane_change = LaneChange::None;
  double width = 0.0;
};

}  // namespace element

class Lane {
 public:
  enum class LaneType : int32_t {
    None = 0x1,
    Driving = 0x1 << 1,
    Sidewalk = 0x1 << 5,
    Any = -2
  };
};

}  // namespace road

namespace sensor { namespace data { struct Color; } }

namespace rpc {

using ActorId = uint32_t;

enum class ActorState : uint8_t { Invalid, Active, Dormant, PendingKill };

enum class MaterialParameter {
  Tex_Normal,
  Tex_Ao_Roughness_Metallic_Emissive,
  Tex_Diffuse,
  Tex_Emissive
};

struct FloatColor {
  float r = 0.f;
  float g = 0.f;
  float b = 0.f;
  float a = 1.f;
  FloatColor() = default;
  FloatColor(float ir, float ig, float ib, float ia = 1.f) : r(ir), g(ig), b(ib), a(ia) {}
};

template <typename T>
class Texture {
 public:
  Texture() = default;
  Texture(uint32_t width, uint32_t height) : _width(width), _height(height) {
    _texture_data.resize(_width * _height);
  }
  uint32_t GetWidth() const { return _width; }
  uint32_t GetHeight() const { return _height; }
  void SetDimensions(uint32_t width, uint32_t height) {
    _width = width;
    _height = height;
    _texture_data.resize(_width * _height);
  }
  T &At(uint32_t x, uint32_t y) { return _texture_data[y * _width + x]; }
  const T &At(uint32_t x, uint32_t y) const { return _texture_data[y * _width + x]; }
  const T *GetDataPtr() const { return _texture_data.data(); }

 private:
  uint32_t _width = 0;
  uint32_t _height = 0;
  std::vector<T> _texture_data;
};

using TextureColor = Texture<sensor::data::Color>;
using TextureFloatColor = Texture<FloatColor>;

enum class ActorAttributeType : uint8_t { Bool, Int, Float, String, RGBColor, SIZE, INVALID };

enum class AttachmentType : uint8_t { Rigid, SpringArm, SpringArmGhost, SIZE, INVALID };

enum class MapLayer : uint16_t { None = 0, All = 0xFFFF };

class VehicleControl {
 public:
  VehicleControl() = default;
  VehicleControl(float in_throttle, float in_steer, float in_brake, bool in_hand_brake,
                 bool in_reverse, bool in_manual_gear_shift, int32_t in_gear)
      : throttle(in_throttle), steer(in_steer), brake(in_brake), hand_brake(in_hand_brake),
        reverse(in_reverse), manual_gear_shift(in_manual_gear_shift), gear(in_gear) {}
  float throttle = 0.0f;
  float steer = 0.0f;
  float brake = 0.0f;
  bool hand_brake = false;
  bool reverse = false;
  bool manual_gear_shift = false;
  int32_t gear = 0;
};

class EpisodeSettings {
 public:
  bool synchronous_mode = false;
  bool no_rendering_mode = false;
  std::optional<double> fixed_delta_seconds;
  bool substepping = true;
  double max_substep_delta_time = 0.01;
  int max_substeps = 10;
  float max_culling_distance = 0.0f;
  bool deterministic_ragdolls = true;
  float tile_stream_distance = 3000.f;
  float actor_active_distance = 2000.f;
  bool spectator_as_ego = true;
  bool adjust_signs_height_to_ground = false;  // ue58-dev
};

// rpc::WheelPhysicsControl and rpc::VehiclePhysicsControl: the same fields,
// types, order and defaults as LibCarla UE5 (identical in 0.10.0 and ue5-dev).
struct WheelPhysicsControl {
  uint8_t axle_type = 0;
  geom::Vector3D offset = geom::Vector3D(0, 0, 0);
  float wheel_radius = 30.0f;
  float wheel_width = 30.0f;
  float wheel_mass = 30.0f;
  float cornering_stiffness = 1000.0f;
  float friction_force_multiplier = 3.0f;
  float side_slip_modifier = 1.0f;
  float slip_threshold = 20.0f;
  float skid_threshold = 20.0f;
  float max_steer_angle = 70.0f;
  bool affected_by_steering = true;
  bool affected_by_brake = true;
  bool affected_by_handbrake = true;
  bool affected_by_engine = true;
  bool abs_enabled = false;
  bool traction_control_enabled = false;
  float max_wheelspin_rotation = 30;
  uint8_t external_torque_combine_method = 0;
  std::vector<geom::Vector2D> lateral_slip_graph = {};
  geom::Vector3D suspension_axis = geom::Vector3D(0, 0, -1);
  geom::Vector3D suspension_force_offset = geom::Vector3D(0, 0, 0);
  float suspension_max_raise = 10.0f;
  float suspension_max_drop = 10.0f;
  float suspension_damping_ratio = 0.5f;
  float wheel_load_ratio = 0.5f;
  float spring_rate = 250.0f;
  float spring_preload = 50.0f;
  int suspension_smoothing = 0;
  float rollbar_scaling = 0.15f;
  uint8_t sweep_shape = 0;
  uint8_t sweep_type = 0;
  float max_brake_torque = 1500.0f;
  float max_hand_brake_torque = 3000.0f;
  int32_t wheel_index = -1;
  geom::Location location = geom::Location(0, 0, 0);
  geom::Location old_location = geom::Location(0, 0, 0);
  geom::Location velocity = geom::Location(0, 0, 0);
};

struct VehiclePhysicsControl {
  std::vector<geom::Vector2D> torque_curve = {geom::Vector2D(0.0f, 500.0f),
                                              geom::Vector2D(5000.0f, 500.0f)};
  float max_torque = 300.0f;
  float max_rpm = 5000.0f;
  float idle_rpm = 1.0f;
  float brake_effect = 1.0f;
  float rev_up_moi = 1.0f;
  float rev_down_rate = 600.0f;
  uint8_t differential_type = 0;
  float front_rear_split = 0.5f;
  bool use_automatic_gears = true;
  float gear_change_time = 0.5f;
  float final_ratio = 4.0f;
  std::vector<float> forward_gear_ratios = {2.85, 2.02, 1.35, 1.0, 2.85, 2.02, 1.35, 1.0};
  std::vector<float> reverse_gear_ratios = {2.86, 2.86};
  float change_up_rpm = 4500.0f;
  float change_down_rpm = 2000.0f;
  float transmission_efficiency = 0.9f;
  float mass = 1000.0f;
  float drag_coefficient = 0.3f;
  geom::Location center_of_mass = geom::Location(0, 0, 0);
  float chassis_width = 180.f;
  float chassis_height = 140.f;
  float downforce_coefficient = 0.3f;
  float drag_area = 0.0f;
  geom::Vector3D inertia_tensor_scale = geom::Vector3D(1, 1, 1);
  float sleep_threshold = 10.0f;
  float sleep_slope_limit = 0.866f;
  std::vector<geom::Vector2D> steering_curve = {geom::Vector2D(0.0f, 1.0f),
                                                geom::Vector2D(10.0f, 0.5f)};
  std::vector<WheelPhysicsControl> wheels;
  bool use_sweep_wheel_collision = false;
};

enum class TrafficLightState : uint8_t { Red, Yellow, Green, Off, Unknown, SIZE };

class VehicleLightState {
 public:
  using flag_type = uint32_t;
  enum class LightState : flag_type {
    None = 0, Position = 0x1, LowBeam = 0x1 << 1, HighBeam = 0x1 << 2, Brake = 0x1 << 3,
    RightBlinker = 0x1 << 4, LeftBlinker = 0x1 << 5, Reverse = 0x1 << 6, Fog = 0x1 << 7,
    Interior = 0x1 << 8, Special1 = 0x1 << 9, Special2 = 0x1 << 10, All = 0xFFFFFFFF
  };
};

class WalkerControl {
 public:
  WalkerControl() = default;
  WalkerControl(geom::Vector3D in_direction, float in_speed, bool in_jump)
      : direction(in_direction), speed(in_speed), jump(in_jump) {}
  geom::Vector3D direction = {1.0f, 0.0f, 0.0f};
  float speed = 0.0f;
  bool jump = false;
};

// Issue #20: Ackermann control, doors, failure state, telemetry, walker bones.
class VehicleAckermannControl {
 public:
  VehicleAckermannControl() = default;
  VehicleAckermannControl(float in_steer, float in_steer_speed, float in_speed,
                          float in_acceleration, float in_jerk)
      : steer(in_steer), steer_speed(in_steer_speed), speed(in_speed),
        acceleration(in_acceleration), jerk(in_jerk) {}
  float steer = 0.0f;
  float steer_speed = 0.0f;
  float speed = 0.0f;
  float acceleration = 0.0f;
  float jerk = 0.0f;
};

class AckermannControllerSettings {
 public:
  AckermannControllerSettings() = default;
  AckermannControllerSettings(float speed_kp, float speed_ki, float speed_kd, float accel_kp,
                              float accel_ki, float accel_kd)
      : speed_kp(speed_kp), speed_ki(speed_ki), speed_kd(speed_kd), accel_kp(accel_kp),
        accel_ki(accel_ki), accel_kd(accel_kd) {}
  float speed_kp = 0.0f;
  float speed_ki = 0.0f;
  float speed_kd = 0.0f;
  float accel_kp = 0.0f;
  float accel_ki = 0.0f;
  float accel_kd = 0.0f;
};

enum class VehicleDoor : uint8_t { FL = 0, FR = 1, RL = 2, RR = 3, Hood = 4, Trunk = 5, All = 6 };

enum class VehicleWheelLocation : uint8_t {
  FL_Wheel = 0, FR_Wheel = 1, BL_Wheel = 2, BR_Wheel = 3, Front_Wheel = 0, Back_Wheel = 1,
};

enum class VehicleFailureState : uint8_t { None, Rollover, Engine, TirePuncture };

// ue5-dev only (not in CARLA 0.10.0); the mock mirrors ue5-dev.
class WheelTelemetryData {
 public:
  WheelTelemetryData() = default;
  WheelTelemetryData(float lat_slip, float long_slip, float omega)
      : lat_slip(lat_slip), long_slip(long_slip), omega(omega) {}
  float lat_slip = 0.0f;
  float long_slip = 0.0f;
  float omega = 0.0f;
};

class VehicleTelemetryData {
 public:
  float speed = 0.0f;
  float steer = 0.0f;
  float throttle = 0.0f;
  float brake = 0.0f;
  float engine_rpm = 0.0f;
  int32_t gear = 0;
  std::vector<WheelTelemetryData> wheels = {};
};

using BoneTransformDataIn = std::pair<std::string, geom::Transform>;

class BoneTransformDataOut {
 public:
  std::string bone_name;
  geom::Transform world;
  geom::Transform component;
  geom::Transform relative;
};

class WalkerBoneControlIn {
 public:
  WalkerBoneControlIn() = default;
  explicit WalkerBoneControlIn(std::vector<BoneTransformDataIn> bone_transforms)
      : bone_transforms(bone_transforms) {}
  std::vector<BoneTransformDataIn> bone_transforms;
};

class WalkerBoneControlOut {
 public:
  WalkerBoneControlOut() = default;
  explicit WalkerBoneControlOut(std::vector<BoneTransformDataOut> bone_transforms)
      : bone_transforms(bone_transforms) {}
  std::vector<BoneTransformDataOut> bone_transforms;
};

class WeatherParameters {
 public:
  static WeatherParameters Default, ClearNoon, CloudyNoon, WetNoon, WetCloudyNoon, MidRainyNoon,
      HardRainNoon, SoftRainNoon, ClearSunset, CloudySunset, WetSunset, WetCloudySunset,
      MidRainSunset, HardRainSunset, SoftRainSunset, ClearNight, CloudyNight, WetNight,
      WetCloudyNight, SoftRainNight, MidRainyNight, HardRainNight, DustStorm;
  WeatherParameters() = default;
  WeatherParameters(float in_cloudiness, float in_precipitation, float in_precipitation_deposits,
                    float in_wind_intensity, float in_sun_azimuth_angle,
                    float in_sun_altitude_angle, float in_fog_density, float in_fog_distance,
                    float in_fog_falloff, float in_wetness, float in_scattering_intensity,
                    float in_mie_scattering_scale, float in_rayleigh_scattering_scale,
                    float in_dust_storm)
      : cloudiness(in_cloudiness), precipitation(in_precipitation),
        precipitation_deposits(in_precipitation_deposits), wind_intensity(in_wind_intensity),
        sun_azimuth_angle(in_sun_azimuth_angle), sun_altitude_angle(in_sun_altitude_angle),
        fog_density(in_fog_density), fog_distance(in_fog_distance), fog_falloff(in_fog_falloff),
        wetness(in_wetness), scattering_intensity(in_scattering_intensity),
        mie_scattering_scale(in_mie_scattering_scale),
        rayleigh_scattering_scale(in_rayleigh_scattering_scale), dust_storm(in_dust_storm) {}
  float cloudiness = 0.0f;
  float precipitation = 0.0f;
  float precipitation_deposits = 0.0f;
  float wind_intensity = 0.0f;
  float sun_azimuth_angle = 0.0f;
  float sun_altitude_angle = 0.0f;
  float fog_density = 0.0f;
  float fog_distance = 0.0f;
  float fog_falloff = 0.0f;
  float wetness = 0.0f;
  float scattering_intensity = 0.0f;
  float mie_scattering_scale = 0.0f;
  float rayleigh_scattering_scale = 0.0331f;
  float dust_storm = 0.0f;
};

class OpendriveGenerationParameters {
 public:
  OpendriveGenerationParameters() = default;
  OpendriveGenerationParameters(double v_distance, double max_road_len, double w_height,
                                double a_width, bool smooth_junc, bool e_visibility,
                                bool e_pedestrian)
      : vertex_distance(v_distance), max_road_length(max_road_len), wall_height(w_height),
        additional_width(a_width), smooth_junctions(smooth_junc),
        enable_mesh_visibility(e_visibility), enable_pedestrian_navigation(e_pedestrian) {}
  double vertex_distance = 2.0;
  double max_road_length = 50.0;
  double wall_height = 1.0;
  double additional_width = 0.6;
  bool smooth_junctions = true;
  bool enable_mesh_visibility = true;
  bool enable_pedestrian_navigation = true;
};

// CARLA ue58-dev.
class ContentPackInfo {
 public:
  ContentPackInfo() = default;
  std::string name;
  std::string version;
  std::string base_release;
  std::string path;
  bool mounted = false;
  std::vector<std::string> maps;
};

class ActorDescription {
 public:
  std::string id;
  std::map<std::string, std::string> attributes;
};

class ResponseError {
 public:
  ResponseError() = default;
  explicit ResponseError(std::string message) : _what(std::move(message)) {}
  const std::string &What() const { return _what; }

 private:
  std::string _what;
};

template <typename T>
class Response {
 public:
  using value_type = T;
  using error_type = ResponseError;
  Response() = default;
  Response(T value) : _data(std::move(value)) {}
  Response(ResponseError error) : _data(std::move(error)) {}
  bool HasError() const { return _data.index() == 0; }
  const error_type &GetError() const { return std::get<ResponseError>(_data); }
  value_type &Get() { return std::get<T>(_data); }
  const value_type &Get() const { return std::get<T>(_data); }

 private:
  std::variant<ResponseError, T> _data;
};

using CommandResponse = Response<ActorId>;

class Command {
 private:
  template <typename T>
  struct CommandBase {
    operator Command() const { return Command{*static_cast<const T *>(this)}; }
  };

 public:
  struct SpawnActor : CommandBase<SpawnActor> {
    SpawnActor() = default;
    SpawnActor(ActorDescription d, const geom::Transform &t) : description(std::move(d)), transform(t) {}
    SpawnActor(ActorDescription d, const geom::Transform &t, ActorId p)
        : description(std::move(d)), transform(t), parent(p) {}
    ActorDescription description;
    geom::Transform transform;
    std::optional<ActorId> parent;
    std::vector<Command> do_after;
  };
  struct DestroyActor : CommandBase<DestroyActor> {
    DestroyActor(ActorId id) : actor(id) {}
    ActorId actor;
  };
  struct ApplyVehicleControl : CommandBase<ApplyVehicleControl> {
    ApplyVehicleControl(ActorId id, const VehicleControl &value) : actor(id), control(value) {}
    ActorId actor;
    VehicleControl control;
  };
  struct ApplyTransform : CommandBase<ApplyTransform> {
    ApplyTransform(ActorId id, const geom::Transform &value) : actor(id), transform(value) {}
    ActorId actor;
    geom::Transform transform;
  };
  struct ApplyTargetVelocity : CommandBase<ApplyTargetVelocity> {
    ApplyTargetVelocity(ActorId id, const geom::Vector3D &value) : actor(id), velocity(value) {}
    ActorId actor;
    geom::Vector3D velocity;
  };
  struct SetSimulatePhysics : CommandBase<SetSimulatePhysics> {
    SetSimulatePhysics(ActorId id, bool value) : actor(id), enabled(value) {}
    ActorId actor;
    bool enabled;
  };
  struct ApplyWalkerControl : CommandBase<ApplyWalkerControl> {
    ApplyWalkerControl(ActorId id, const WalkerControl &value) : actor(id), control(value) {}
    ActorId actor;
    WalkerControl control;
  };
  // Vector-valued physics commands share one shape.
  struct ApplyTargetAngularVelocity : CommandBase<ApplyTargetAngularVelocity> {
    ApplyTargetAngularVelocity(ActorId id, const geom::Vector3D &value) : actor(id), angular_velocity(value) {}
    ActorId actor;
    geom::Vector3D angular_velocity;
  };
  struct ApplyImpulse : CommandBase<ApplyImpulse> {
    ApplyImpulse(ActorId id, const geom::Vector3D &value) : actor(id), impulse(value) {}
    ActorId actor;
    geom::Vector3D impulse;
  };
  struct ApplyForce : CommandBase<ApplyForce> {
    ApplyForce(ActorId id, const geom::Vector3D &value) : actor(id), force(value) {}
    ActorId actor;
    geom::Vector3D force;
  };
  struct ApplyAngularImpulse : CommandBase<ApplyAngularImpulse> {
    ApplyAngularImpulse(ActorId id, const geom::Vector3D &value) : actor(id), impulse(value) {}
    ActorId actor;
    geom::Vector3D impulse;
  };
  struct ApplyTorque : CommandBase<ApplyTorque> {
    ApplyTorque(ActorId id, const geom::Vector3D &value) : actor(id), torque(value) {}
    ActorId actor;
    geom::Vector3D torque;
  };
  struct SetEnableGravity : CommandBase<SetEnableGravity> {
    SetEnableGravity(ActorId id, bool value) : actor(id), enabled(value) {}
    ActorId actor;
    bool enabled;
  };
  struct SetVehicleLightState : CommandBase<SetVehicleLightState> {
    SetVehicleLightState(ActorId id, VehicleLightState::flag_type value) : actor(id), light_state(value) {}
    ActorId actor;
    VehicleLightState::flag_type light_state;
  };
  struct ApplyLocation : CommandBase<ApplyLocation> {
    ApplyLocation(ActorId id, const geom::Location &value) : actor(id), location(value) {}
    ActorId actor;
    geom::Location location;
  };
  struct SetTrafficLightState : CommandBase<SetTrafficLightState> {
    SetTrafficLightState(ActorId id, TrafficLightState state) : actor(id), traffic_light_state(state) {}
    ActorId actor;
    TrafficLightState traffic_light_state;
  };
  struct ApplyVehicleAckermannControl : CommandBase<ApplyVehicleAckermannControl> {
    ApplyVehicleAckermannControl(ActorId id, const VehicleAckermannControl &value)
        : actor(id), control(value) {}
    ActorId actor;
    VehicleAckermannControl control;
  };
  struct ShowDebugTelemetry : CommandBase<ShowDebugTelemetry> {
    ShowDebugTelemetry(ActorId id, bool value) : actor(id), enabled(value) {}
    ActorId actor;
    bool enabled;
  };
  struct ApplyVehiclePhysicsControl : CommandBase<ApplyVehiclePhysicsControl> {
    ApplyVehiclePhysicsControl(ActorId id, const VehiclePhysicsControl &value)
        : actor(id), physics_control(value) {}
    ActorId actor;
    VehiclePhysicsControl physics_control;
  };
  struct ApplyWalkerState : CommandBase<ApplyWalkerState> {
    ApplyWalkerState(ActorId id, const geom::Transform &value, const float speed)
        : actor(id), transform(value), speed(speed) {}
    ActorId actor;
    geom::Transform transform;
    float speed;
  };
  struct SetAutopilot : CommandBase<SetAutopilot> {
    SetAutopilot(ActorId id, bool value, uint16_t port) : actor(id), enabled(value), tm_port(port) {}
    ActorId actor;
    bool enabled;
    uint16_t tm_port;
  };

  using CommandType =
      std::variant<SpawnActor, DestroyActor, ApplyVehicleControl, ApplyTransform, ApplyTargetVelocity,
                   SetSimulatePhysics, SetAutopilot, ApplyWalkerControl, ApplyTargetAngularVelocity,
                   ApplyImpulse, ApplyForce, ApplyAngularImpulse, ApplyTorque, SetEnableGravity,
                   SetVehicleLightState, ApplyLocation, SetTrafficLightState,
                   ApplyVehicleAckermannControl, ShowDebugTelemetry, ApplyVehiclePhysicsControl,
                   ApplyWalkerState>;
  CommandType command;
};

}  // namespace rpc
}  // namespace carla

#include "carla/mock/WorldExtras.h"  // issue #21

namespace carla {

namespace sensor {
class SensorData;
}  // namespace sensor

namespace client {

class TimeoutException : public std::runtime_error {
 public:
  TimeoutException(const std::string &endpoint, time_duration timeout);
};

namespace mock {
struct Episode;
struct ActorData;
}  // namespace mock

class Junction;
class Landmark;
class World;
// CARLA ue58-dev's road model (below Junction).
class Road;
class LaneSection;
class Lane;
class LightManager;

class Timestamp {
 public:
  std::size_t frame = 0u;
  double elapsed_seconds = 0.0;
  double delta_seconds = 0.0;
  double platform_timestamp = 0.0;
};

struct ActorSnapshot {
  rpc::ActorId id = 0u;
  geom::Transform transform;
  geom::Vector3D velocity;
  geom::Vector3D angular_velocity;
  geom::Vector3D acceleration;
};

class WorldSnapshot {
 public:
  WorldSnapshot(uint64_t id, Timestamp timestamp, std::vector<ActorSnapshot> actors)
      : _id(id), _timestamp(timestamp), _actors(std::move(actors)) {}
  uint64_t GetId() const { return _id; }
  size_t GetFrame() const { return _timestamp.frame; }
  const Timestamp &GetTimestamp() const { return _timestamp; }
  bool Contains(rpc::ActorId id) const { return Find(id).has_value(); }
  std::optional<ActorSnapshot> Find(rpc::ActorId id) const;
  size_t size() const { return _actors.size(); }
  auto begin() const { return _actors.begin(); }
  auto end() const { return _actors.end(); }

 private:
  uint64_t _id;
  Timestamp _timestamp;
  std::vector<ActorSnapshot> _actors;
};

// The mock map: one straight road (id 1) along +x from x=0 to x=200 with two
// driving lanes, lane -1 at y=0 and lane -2 at y=3.5.
class Waypoint : public std::enable_shared_from_this<Waypoint> {
 public:
  Waypoint(int32_t lane_id, double s);
  uint64_t GetId() const;
  uint32_t GetRoadId() const { return 1u; }
  uint32_t GetSectionId() const { return 0u; }
  int32_t GetLaneId() const { return _lane_id; }
  double GetDistance() const { return _s; }
  const geom::Transform &GetTransform() const { return _transform; }
  int32_t GetJunctionId() const { return -1; }
  bool IsJunction() const { return false; }
  double GetLaneWidth() const { return 3.5; }
  road::Lane::LaneType GetType() const { return road::Lane::LaneType::Driving; }
  std::vector<SharedPtr<Waypoint>> GetNext(double distance) const;
  std::vector<SharedPtr<Waypoint>> GetPrevious(double distance) const;
  std::vector<SharedPtr<Waypoint>> GetNextUntilLaneEnd(double distance) const;
  std::vector<SharedPtr<Waypoint>> GetPreviousUntilLaneStart(double distance) const;
  SharedPtr<Waypoint> GetRight() const;
  SharedPtr<Waypoint> GetLeft() const;
  SharedPtr<Junction> GetJunction() const { return nullptr; }  // the mock road has none
  // CARLA ue58-dev.
  SharedPtr<Road> GetRoad() const;
  SharedPtr<Lane> GetLane() const;
  // Issue #22. Lane -1 has the yellow center line on its left; a broken line
  // separates the lanes; lane -2 has a solid edge line on its right.
  std::optional<road::element::LaneMarking> GetRightLaneMarking() const;
  std::optional<road::element::LaneMarking> GetLeftLaneMarking() const;
  road::element::LaneMarking::LaneChange GetLaneChange() const;
  std::vector<SharedPtr<Landmark>> GetAllLandmarksInDistance(double distance,
                                                             bool stop_at_junction = false) const;
  std::vector<SharedPtr<Landmark>> GetLandmarksOfTypeInDistance(
      double distance, std::string filter_type, bool stop_at_junction = false) const;
  // Left-hand traffic beyond s = 150, so the tests can tell a working
  // IsRHT() call from the 0.10.0 fallback (always true).
  bool IsRHT() const { return _s <= 150.0; }

 private:
  int32_t _lane_id;
  double _s;
  geom::Transform _transform;
};

class Map : public std::enable_shared_from_this<Map> {
 public:
  Map();
  // carla.Map(name, xodr_content) (issue #39); throws a plain std::exception,
  // as LibCarla does, when the document does not parse (see mock.cpp).
  explicit Map(std::string name, std::string xodr_content);
  const std::string &GetName() const { return _name; }
  const std::string &GetOpenDrive() const { return _xodr; }
  const std::vector<geom::Transform> &GetRecommendedSpawnPoints() const { return _spawn_points; }
  SharedPtr<Waypoint> GetWaypoint(const geom::Location &location, bool project_to_road = true,
                                  int32_t lane_type = static_cast<int32_t>(road::Lane::LaneType::Driving)) const;
  std::vector<SharedPtr<Waypoint>> GenerateWaypoints(double distance) const;
  std::vector<std::pair<SharedPtr<Waypoint>, SharedPtr<Waypoint>>> GetTopology() const;
  std::vector<geom::Location> GetAllCrosswalkZones() const;
  std::vector<SharedPtr<Landmark>> GetAllLandmarks() const;
  std::vector<SharedPtr<Landmark>> GetAllLandmarksOfType(std::string type) const;
  // Issue #22.
  SharedPtr<Waypoint> GetWaypointXODR(road::RoadId road_id, road::LaneId lane_id, float s) const;
  const geom::GeoLocation &GetGeoReference() const { return _geo_reference; }
  const geom::GeoProjection &GetGeoProjection() const { return _geo_projection; }
  std::vector<SharedPtr<Landmark>> GetLandmarksFromId(std::string id) const;
  std::vector<SharedPtr<Landmark>> GetLandmarkGroup(const Landmark &landmark) const;
  void CookInMemoryMap(const std::string &path) const;
  // CARLA ue58-dev's road model: the mock road is road 1 with one lane
  // section (0) and the driving lanes -1 and -2; it has no junction.
  std::vector<SharedPtr<Road>> GetRoads() const;
  SharedPtr<Road> GetRoad(road::RoadId road_id) const;
  SharedPtr<LaneSection> GetLaneSection(road::RoadId road_id, road::SectionId section_id) const;
  SharedPtr<Lane> GetLane(road::RoadId road_id, road::SectionId section_id,
                          road::LaneId lane_id) const;
  std::vector<SharedPtr<Junction>> GetJunctions() const { return {}; }
  SharedPtr<Junction> GetJunctionById(road::JuncId) const { return nullptr; }
  const road::Map &GetMap() const { return _road_map; }

 private:
  road::Map _road_map;
  std::string _name;
  geom::GeoLocation _geo_reference;
  geom::GeoProjection _geo_projection;
  std::string _xodr;
  std::vector<geom::Transform> _spawn_points;
};

class ActorAttribute {
 public:
  ActorAttribute(std::string id, rpc::ActorAttributeType type, std::string value,
                 bool is_modifiable, std::vector<std::string> recommended_values = {})
      : _id(std::move(id)), _type(type), _value(std::move(value)), _modifiable(is_modifiable),
        _recommended_values(std::move(recommended_values)) {}
  const std::string &GetId() const { return _id; }
  rpc::ActorAttributeType GetType() const { return _type; }
  const std::string &GetValue() const { return _value; }
  const std::vector<std::string> &GetRecommendedValues() const { return _recommended_values; }
  bool IsModifiable() const { return _modifiable; }
  // Throws std::invalid_argument when not modifiable or not parseable.
  void Set(std::string value);

 private:
  std::string _id;
  rpc::ActorAttributeType _type;
  std::string _value;
  bool _modifiable;
  std::vector<std::string> _recommended_values;
};

class ActorBlueprint {
 public:
  explicit ActorBlueprint(std::string id, std::vector<std::string> tags = {},
                          std::vector<ActorAttribute> attributes = {});
  const std::string &GetId() const { return _id; }
  bool ContainsTag(const std::string &tag) const;
  bool MatchTags(const std::string &wildcard_pattern) const;
  std::vector<std::string> GetTags() const { return _tags; }
  bool ContainsAttribute(const std::string &id) const { return _attributes.count(id) > 0; }
  // Throws std::out_of_range for an unknown attribute.
  const ActorAttribute &GetAttribute(const std::string &id) const;
  void SetAttribute(const std::string &id, std::string value);
  size_t size() const { return _attributes.size(); }
  // Iterates the attributes (ActorAttribute values), as LibCarla's
  // make_map_values_const_iterator over its attribute map.
  class const_iterator {
   public:
    explicit const_iterator(std::map<std::string, ActorAttribute>::const_iterator it) : _it(it) {}
    const ActorAttribute &operator*() const { return _it->second; }
    const ActorAttribute *operator->() const { return &_it->second; }
    const_iterator &operator++() { ++_it; return *this; }
    bool operator==(const const_iterator &other) const { return _it == other._it; }
    bool operator!=(const const_iterator &other) const { return _it != other._it; }

   private:
    std::map<std::string, ActorAttribute>::const_iterator _it;
  };
  const_iterator begin() const { return const_iterator(_attributes.begin()); }
  const_iterator end() const { return const_iterator(_attributes.end()); }
  rpc::ActorDescription MakeActorDescription() const;

 private:
  std::string _id;
  std::vector<std::string> _tags;
  std::map<std::string, ActorAttribute> _attributes;
};

class BlueprintLibrary : public std::enable_shared_from_this<BlueprintLibrary> {
 public:
  using value_type = ActorBlueprint;
  using size_type = size_t;
  using const_pointer = const ActorBlueprint *;
  using const_reference = const ActorBlueprint &;

  explicit BlueprintLibrary(std::vector<ActorBlueprint> blueprints)
      : _blueprints(std::move(blueprints)) {}
  SharedPtr<BlueprintLibrary> Filter(const std::string &wildcard_pattern) const;
  // As LibCarla: matches a recommended value, or the value when there are none.
  SharedPtr<BlueprintLibrary> FilterByAttribute(const std::string &name,
                                                const std::string &value) const;
  const_pointer Find(const std::string &key) const;
  const_reference at(size_type pos) const { return _blueprints.at(pos); }
  size_type size() const { return _blueprints.size(); }

 private:
  std::vector<ActorBlueprint> _blueprints;
};

// An attribute of a spawned actor (LibCarla's client::ActorAttributeValue).
class ActorAttributeValue {
 public:
  ActorAttributeValue(std::string id, rpc::ActorAttributeType type, std::string value)
      : _id(std::move(id)), _type(type), _value(std::move(value)) {}
  const std::string &GetId() const { return _id; }
  rpc::ActorAttributeType GetType() const { return _type; }
  const std::string &GetValue() const { return _value; }

 private:
  std::string _id;
  rpc::ActorAttributeType _type;
  std::string _value;
};

class Actor : public std::enable_shared_from_this<Actor> {
 public:
  Actor(std::shared_ptr<mock::Episode> episode, rpc::ActorId id);
  virtual ~Actor() = default;
  rpc::ActorId GetId() const { return _id; }
  const std::string &GetTypeId() const { return _type_id; }
  bool IsAlive() const;
  geom::Location GetLocation() const;
  geom::Transform GetTransform() const;
  geom::Vector3D GetVelocity() const;
  geom::Vector3D GetAngularVelocity() const;
  geom::Vector3D GetAcceleration() const;
  void SetLocation(const geom::Location &location);
  void SetTransform(const geom::Transform &transform);
  void SetTargetVelocity(const geom::Vector3D &vector);
  void SetTargetAngularVelocity(const geom::Vector3D &vector);
  void AddImpulse(const geom::Vector3D &vector);
  void AddForce(const geom::Vector3D &force);
  void AddAngularImpulse(const geom::Vector3D &vector);
  void AddTorque(const geom::Vector3D &vector);
  void SetSimulatePhysics(bool enabled = true);
  void SetEnableGravity(bool enabled = true);
  const geom::BoundingBox &GetBoundingBox() const { return _bounding_box; }
  virtual bool Destroy();

  // Issue #19 (LibCarla UE5 signatures; the skeleton queries are ue5-dev's).
  SharedPtr<Actor> GetParent() const;
  const std::vector<uint8_t> &GetSemanticTags() const { return _semantic_tags; }
  const std::vector<ActorAttributeValue> &GetAttributes() const { return _attributes; }
  std::string GetActorName() const;
  std::string GetActorClassName() const;
  rpc::ActorState GetActorState() const;
  bool IsDormant() const;
  bool IsActive() const;
  void EnableConstantVelocity(const geom::Vector3D &vector);
  void DisableConstantVelocity();
  // CARLA ue58-dev only.
  void EnableConstantAcceleration(const geom::Vector3D &vector);
  void DisableConstantAcceleration();
  void AddImpulse(const geom::Vector3D &impulse, const geom::Vector3D &location);
  void AddForce(const geom::Vector3D &force, const geom::Vector3D &location);
  void SetCollisions(bool enabled = true);
  void ApplyTexture(const rpc::MaterialParameter &MaterialParameter,
                    const rpc::TextureColor &Texture);
  void ApplyTexture(const rpc::MaterialParameter &MaterialParameter,
                    const rpc::TextureFloatColor &Texture);
  geom::Transform GetComponentWorldTransform(const std::string &component_name) const;
  geom::Transform GetComponentRelativeTransform(const std::string &component_name) const;
  std::vector<geom::Transform> GetBoneWorldTransforms() const;
  std::vector<geom::Transform> GetBoneRelativeTransforms() const;
  std::vector<std::string> GetComponentNames() const;
  std::vector<std::string> GetBoneNames() const;
  std::vector<geom::Transform> GetSocketWorldTransforms() const;
  std::vector<geom::Transform> GetSocketRelativeTransforms() const;
  std::vector<std::string> GetSocketNames() const;
  // Issue #33: the world the actor lives in (ActorState::GetWorld in LibCarla).
  World GetWorld() const;

 protected:
  // Locks the episode and returns the live actor record, or throws.
  template <typename F>
  auto WithData(F &&fn) const;

  std::shared_ptr<mock::Episode> _episode;
  rpc::ActorId _id;
  std::string _type_id;
  geom::BoundingBox _bounding_box;
  // Client-side state captured at construction, like LibCarla's ActorState.
  rpc::ActorId _parent_id = 0u;
  std::vector<uint8_t> _semantic_tags;
  std::vector<ActorAttributeValue> _attributes;
};

class TrafficLight;

class Vehicle : public Actor {
 public:
  using Control = rpc::VehicleControl;
  using Actor::Actor;
  void SetAutopilot(bool enabled = true, uint16_t tm_port = 8000);
  void ApplyControl(const Control &control);
  Control GetControl() const;
  using PhysicsControl = rpc::VehiclePhysicsControl;
  void ApplyPhysicsControl(const PhysicsControl &physics_control);
  PhysicsControl GetPhysicsControl() const;
  using LightState = rpc::VehicleLightState::LightState;
  void SetLightState(const LightState &light_state);
  LightState GetLightState() const;
  float GetSpeedLimit() const { return 30.0f; }
  // The mock's traffic light controls vehicles within 15 m of it.
  rpc::TrafficLightState GetTrafficLightState() const;
  bool IsAtTrafficLight();
  SharedPtr<TrafficLight> GetTrafficLight() const;
  // Issue #20. Ackermann control drives towards the target speed (see mock.cpp).
  using AckermannControl = rpc::VehicleAckermannControl;
  using VehicleDoor = rpc::VehicleDoor;
  using WheelLocation = rpc::VehicleWheelLocation;
  using TelemetryData = rpc::VehicleTelemetryData;
  void ShowDebugTelemetry(bool enabled = true);
  void ApplyAckermannControl(const AckermannControl &control);
  rpc::AckermannControllerSettings GetAckermannControllerSettings() const;
  void ApplyAckermannControllerSettings(const rpc::AckermannControllerSettings &settings);
  void OpenDoor(const VehicleDoor door_idx);
  void CloseDoor(const VehicleDoor door_idx);
  // Visual only, as on the server: GetWheelSteerAngle reports the physics angle.
  void SetWheelSteerDirection(WheelLocation wheel_location, float angle_in_deg);
  float GetWheelSteerAngle(WheelLocation wheel_location);
  // CARLA ue58-dev only (the mock has the union of the supported refs' API).
  void SetWheelAnimationOverride(bool enabled);
  void SetWheelPitchAngle(WheelLocation wheel_location, float angle_in_deg);
  float GetWheelPitchAngle(WheelLocation wheel_location);
  void SetWheelSuspensionOffset(WheelLocation wheel_location, float offset);
  float GetWheelSuspensionOffset(WheelLocation wheel_location);
  TelemetryData GetTelemetryData() const;
  // No CarSim / Chrono on the mock "server": accepted and recorded, like the
  // asynchronous RPCs a server without the plugins ignores.
  void EnableCarSim(std::string simfile_path);
  void UseCarSimRoad(bool enabled);
  void EnableChronoPhysics(uint64_t MaxSubsteps, float MaxSubstepDeltaTime,
                           std::string VehicleJSON = "", std::string PowertrainJSON = "",
                           std::string TireJSON = "", std::string BaseJSONPath = "");
  rpc::VehicleFailureState GetFailureState() const;
  std::vector<geom::Transform> GetVehicleBoneWorldTransforms() const;
};

// Mock sensors produce synthetic measurements on every tick (see mock.cpp).
class Sensor : public Actor {
 public:
  using CallbackFunctionType = std::function<void(SharedPtr<sensor::SensorData>)>;
  using Actor::Actor;
  ~Sensor() override;  // stops listening, like LibCarla's ServerSideSensor
  void Listen(CallbackFunctionType callback);
  void Stop();
  // As LibCarla's ServerSideSensor: also true after ListenToGBuffer, until Stop().
  bool IsListening() const;

 protected:
  bool _listening_gbuffer = false;  // LibCarla's listening_mask bit 0 set by a G-buffer
};

// Issue #33: the sensors the server simulates (every "sensor.*" but lane
// invasion), with LibCarla UE5's ROS2 and G-buffer methods. The mock server
// publishes to "ROS2" (it records the flag) and sends G-buffer textures of
// RGB cameras: one Image per tick, every pixel (id, id, id, 255).
class ServerSideSensor : public Sensor {
 public:
  using Sensor::Sensor;
  ~ServerSideSensor() override;  // stops the G-buffer streams, as LibCarla
  bool Destroy() override;
  void ListenToGBuffer(uint32_t GBufferId, CallbackFunctionType callback);
  void StopGBuffer(uint32_t GBufferId);
  bool IsListeningGBuffer(uint32_t id) const;
  void EnableForROS();
  void DisableForROS();
  bool IsEnabledForROS();
  // ue5-dev (issue #42): queues a message on a custom V2X sensor
  // (sensor.other.v2x_custom) for the next tick. On any other sensor it only
  // logs a warning, as LibCarla does.
  void Send(const rpc::CustomV2XBytes &data);

 private:
  std::vector<uint32_t> OwnGBuffers() const;  // the textures this object listens to
};

// Sensors LibCarla computes on the client (lane invasion).
class ClientSideSensor : public Sensor {
 public:
  using Sensor::Sensor;
};

class ActorList : public std::enable_shared_from_this<ActorList> {
 public:
  explicit ActorList(std::vector<SharedPtr<Actor>> actors) : _actors(std::move(actors)) {}
  SharedPtr<Actor> Find(rpc::ActorId actor_id) const;
  SharedPtr<ActorList> Filter(const std::string &wildcard_pattern) const;
  SharedPtr<Actor> operator[](size_t pos) const { return _actors[pos]; }
  SharedPtr<Actor> at(size_t pos) const { return _actors.at(pos); }
  bool empty() const { return _actors.empty(); }
  size_t size() const { return _actors.size(); }

 private:
  std::vector<SharedPtr<Actor>> _actors;
};

class Walker : public Actor {
 public:
  using Control = rpc::WalkerControl;
  using Actor::Actor;
  void ApplyControl(const Control &control);
  Control GetWalkerControl() const;
  // Issue #20: a fixed mock skeleton; set bones form a custom pose that
  // get_bones reports while it is blended in (blend > 0).
  using BoneControlIn = rpc::WalkerBoneControlIn;
  using BoneControlOut = rpc::WalkerBoneControlOut;
  BoneControlOut GetBonesTransform();
  void SetBonesTransform(const BoneControlIn &bones);
  void BlendPose(float blend);
  void ShowPose() { BlendPose(1.0f); };
  void HidePose() { BlendPose(0.0f); };
  void GetPoseFromAnimation();
};

// Moves its parent walker towards the destination at up to max speed.
class WalkerAIController : public Actor {
 public:
  using Actor::Actor;
  void Start();
  void Stop();
  void GoToLocation(const geom::Location &destination);
  void SetMaxSpeed(float max_speed);
};

// Traffic signs ("traffic.*" other than traffic lights). The trigger volume
// is the actor's bounding box, as in LibCarla.
class TrafficSign : public Actor {
 public:
  using Actor::Actor;
  const geom::BoundingBox &GetTriggerVolume() const { return GetBoundingBox(); }
  road::SignId GetSignId() const;  // issue #21 (world_extras.cpp)
  // On TrafficSign in CARLA ue58-dev, on TrafficLight in ue5-dev and 0.10.0.
  // The mock's signal "1000" controls both lanes at s = 100.
  std::vector<SharedPtr<Waypoint>> GetAffectedLaneWaypoints() const;
  std::vector<SharedPtr<Waypoint>> GetStopWaypoints() const;
};

// Cycles Green -> Yellow -> Red with the configured times unless frozen.
class TrafficLight : public TrafficSign {
 public:
  using TrafficSign::TrafficSign;
  void SetState(rpc::TrafficLightState state);
  rpc::TrafficLightState GetState() const;
  void SetGreenTime(float t);
  float GetGreenTime() const;
  void SetYellowTime(float t);
  float GetYellowTime() const;
  void SetRedTime(float t);
  float GetRedTime() const;
  float GetElapsedTime() const;
  void Freeze(bool freeze);
  bool IsFrozen() const;
  uint32_t GetPoleIndex() { return 0u; }
  void ResetGroup();
  // Issue #22. The mock's light controls both lanes at s = 100 (OpenDRIVE
  // signal "1000"); it is alone in its group.
  std::vector<SharedPtr<TrafficLight>> GetGroupTrafficLights();
  std::vector<geom::BoundingBox> GetLightBoxes() const;
  road::SignId GetOpenDRIVEID() const { return "1000"; }
};

class Landmark {
 public:
  Landmark(std::string id, std::string name, std::string type, double s, geom::Transform t,
           SharedPtr<Waypoint> waypoint = nullptr, double distance = 0.0)
      : _id(std::move(id)), _name(std::move(name)), _type(std::move(type)), _s(s), _transform(t),
        _waypoint(std::move(waypoint)), _distance(distance) {}
  std::string GetId() const { return _id; }
  std::string GetName() const { return _name; }
  std::string GetType() const { return _type; }
  std::string GetSubType() const { return "-1"; }
  std::string GetCountry() const { return "OpenDRIVE"; }
  std::string GetUnit() const { return ""; }
  std::string GetText() const { return ""; }
  uint32_t GetRoadId() const { return 1u; }
  int32_t GetOrientation() const { return 0; }
  double GetS() const { return _s; }
  double GetT() const { return 3.0; }
  double GetDistance() const { return _distance; }
  double GetZOffset() const { return 0.0; }
  double GetValue() const { return -1.0; }
  double GetHeight() const { return 1.0; }
  double GetWidth() const { return 0.5; }
  const geom::Transform &GetTransform() const { return _transform; }
  // Issue #22.
  SharedPtr<Waypoint> GetWaypoint() const { return _waypoint; }
  bool IsDynamic() const { return false; }
  double GethOffset() const { return 0.25; }
  double GetPitch() const { return 0.0; }
  double GetRoll() const { return 0.0; }
  const std::vector<road::LaneValidity> &GetValidities() const { return _validities; }

 private:
  std::string _id, _name, _type;
  double _s;
  geom::Transform _transform;
  SharedPtr<Waypoint> _waypoint;
  double _distance;
  std::vector<road::LaneValidity> _validities{road::LaneValidity(-1, -2)};
};

class Junction {
 public:
  int32_t GetId() const { return -1; }
  std::vector<std::pair<SharedPtr<Waypoint>, SharedPtr<Waypoint>>> GetWaypoints(
      road::Lane::LaneType = road::Lane::LaneType::Driving) const {
    return {};
  }
  geom::BoundingBox GetBoundingBox() const { return {}; }
  // CARLA ue58-dev (the mock has no junction to call them on).
  std::vector<SharedPtr<Road>> GetConnectingRoads() const { return {}; }
  std::vector<SharedPtr<Road>> GetAdjacentRoads() const { return {}; }
  std::vector<SharedPtr<Lane>> GetEntryLanes(
      road::Lane::LaneType = road::Lane::LaneType::Driving) const {
    return {};
  }
  std::vector<SharedPtr<Lane>> GetExitLanes(
      road::Lane::LaneType = road::Lane::LaneType::Driving) const {
    return {};
  }
  std::vector<SharedPtr<Waypoint>> GetEntryWaypoints(
      road::Lane::LaneType = road::Lane::LaneType::Driving) const {
    return {};
  }
  std::vector<SharedPtr<Waypoint>> GetExitWaypoints(
      road::Lane::LaneType = road::Lane::LaneType::Driving) const {
    return {};
  }
};

// CARLA ue58-dev's road model, as LibCarla's client::Road / LaneSection /
// Lane, over the mock road (Map). LibCarla's constructors are private.
class Road {
 public:
  explicit Road(road::RoadId id) : _id(id) {}
  road::RoadId GetId() const { return _id; }
  std::string GetName() const { return "MockRoad"; }
  double GetLength() const;
  bool IsJunction() const { return false; }
  road::JuncId GetJunctionId() const { return -1; }
  bool IsRHT() const { return true; }
  road::RoadId GetSuccessorId() const { return 0u; }    // the road ends: no successor
  road::RoadId GetPredecessorId() const { return 0u; }
  std::vector<SharedPtr<Road>> GetNextRoads() const { return {}; }
  std::vector<SharedPtr<Road>> GetPreviousRoads() const { return {}; }
  std::vector<SharedPtr<Lane>> GetLanes(
      double s, road::Lane::LaneType type = road::Lane::LaneType::Driving) const;
  SharedPtr<Lane> GetLane(road::SectionId section_id, road::LaneId lane_id) const;
  SharedPtr<Lane> GetLaneAt(double s, road::LaneId lane_id) const;
  std::vector<SharedPtr<LaneSection>> GetSections() const;
  SharedPtr<LaneSection> GetSection(road::SectionId section_id) const;
  SharedPtr<LaneSection> GetSectionAt(double s) const;
  SharedPtr<Junction> GetJunction() const { return nullptr; }
  // On the road's reference line, the left edge of lane -1.
  geom::Transform GetTransformAt(double s) const;
  std::vector<SharedPtr<Waypoint>> GetWaypointsAt(
      double s, road::Lane::LaneType type = road::Lane::LaneType::Driving) const;
  std::vector<SharedPtr<Waypoint>> GetWaypoints(
      double distance, road::Lane::LaneType type = road::Lane::LaneType::Driving) const;
  bool operator==(const Road &rhs) const { return _id == rhs._id; }
  bool operator!=(const Road &rhs) const { return !(*this == rhs); }

 private:
  road::RoadId _id;
};

class LaneSection {
 public:
  LaneSection(road::RoadId road_id, road::SectionId id) : _road_id(road_id), _id(id) {}
  road::SectionId GetId() const { return _id; }
  road::RoadId GetRoadId() const { return _road_id; }
  uint64_t GetUniqueId() const { return (static_cast<uint64_t>(_road_id) << 32) | _id; }
  SharedPtr<Road> GetRoad() const { return std::make_shared<Road>(_road_id); }
  double GetDistance() const { return 0.0; }
  double GetLength() const;
  std::vector<SharedPtr<Lane>> GetLanes(
      road::Lane::LaneType type = road::Lane::LaneType::Driving) const;
  SharedPtr<Lane> GetLane(road::LaneId lane_id) const;
  bool ContainsLane(road::LaneId lane_id) const;
  SharedPtr<LaneSection> GetNextSection() const { return nullptr; }  // one section
  SharedPtr<LaneSection> GetPreviousSection() const { return nullptr; }
  bool operator==(const LaneSection &rhs) const {
    return _road_id == rhs._road_id && _id == rhs._id;
  }
  bool operator!=(const LaneSection &rhs) const { return !(*this == rhs); }

 private:
  road::RoadId _road_id;
  road::SectionId _id;
};

class Lane {
 public:
  Lane(road::RoadId road_id, road::SectionId section_id, road::LaneId id)
      : _road_id(road_id), _section_id(section_id), _id(id) {}
  road::LaneId GetId() const { return _id; }
  road::RoadId GetRoadId() const { return _road_id; }
  road::SectionId GetSectionId() const { return _section_id; }
  uint64_t GetUniqueId() const;
  road::Lane::LaneType GetType() const { return road::Lane::LaneType::Driving; }
  SharedPtr<Road> GetRoad() const { return std::make_shared<Road>(_road_id); }
  SharedPtr<LaneSection> GetSection() const {
    return std::make_shared<LaneSection>(_road_id, _section_id);
  }
  double GetLength() const;
  double GetDistance() const { return 0.0; }
  bool GetLevel() const { return false; }
  bool IsStraight() const { return true; }
  bool IsPositiveDirection() const { return _id < 0; }  // right-hand lanes run along s
  double GetWidth(double s) const;
  geom::Transform GetTransform(double s) const;
  SharedPtr<Lane> GetRightLane() const;
  SharedPtr<Lane> GetLeftLane() const;
  std::vector<SharedPtr<Lane>> GetNextLanes() const { return {}; }  // the road ends
  std::vector<SharedPtr<Lane>> GetPreviousLanes() const { return {}; }
  SharedPtr<Waypoint> GetWaypoint(double s) const;
  std::vector<SharedPtr<Waypoint>> GetWaypoints(double distance) const;
  bool operator==(const Lane &rhs) const {
    return _road_id == rhs._road_id && _section_id == rhs._section_id && _id == rhs._id;
  }
  bool operator!=(const Lane &rhs) const { return !(*this == rhs); }

 private:
  road::RoadId _road_id;
  road::SectionId _section_id;
  road::LaneId _id;
};

}  // namespace client
namespace sensor { namespace data { struct Color; } }
namespace client {

// Debug drawing is accepted and counted (see mock::Episode::debug_shapes).
class DebugHelper {
 public:
  explicit DebugHelper(std::shared_ptr<mock::Episode> episode) : _episode(std::move(episode)) {}
  void DrawPoint(const geom::Location &location, float size, sensor::data::Color color,
                 float life_time, bool persistent_lines = true);
  void DrawLine(const geom::Location &begin, const geom::Location &end, float thickness,
                sensor::data::Color color, float life_time, bool persistent_lines = true);
  void DrawArrow(const geom::Location &begin, const geom::Location &end, float thickness,
                 float arrow_size, sensor::data::Color color, float life_time,
                 bool persistent_lines = true);
  void DrawBox(const geom::BoundingBox &box, const geom::Rotation &rotation, float thickness,
               sensor::data::Color color, float life_time, bool persistent_lines = true);
  void DrawString(const geom::Location &location, const std::string &text, bool draw_shadow,
                  sensor::data::Color color, float life_time, bool persistent_lines = true);
  void ClearDebugShape();
  void ClearDebugString();

 private:
  std::shared_ptr<mock::Episode> _episode;
};

namespace detail {
// LibCarla's EpisodeProxy: Lock() gives the client's Simulator (here, the
// mock server's episode). Issue #21 uses its address as the client identity.
class EpisodeProxy {
 public:
  explicit EpisodeProxy(std::shared_ptr<mock::Episode> episode) : _episode(std::move(episode)) {}
  std::shared_ptr<mock::Episode> Lock() const { return _episode; }

 private:
  std::shared_ptr<mock::Episode> _episode;
};
}  // namespace detail

class World {
 public:
  explicit World(std::shared_ptr<mock::Episode> episode) : _episode(std::move(episode)) {}
  uint64_t GetId() const;
  SharedPtr<BlueprintLibrary> GetBlueprintLibrary() const;
  SharedPtr<ActorList> GetActors() const;
  SharedPtr<ActorList> GetActors(const std::vector<rpc::ActorId> &actor_ids) const;
  // CARLA ue58-dev only: the actors that are not in the per-tick snapshot.
  SharedPtr<ActorList> GetStaticActors() const;
  SharedPtr<Actor> GetActor(rpc::ActorId id) const;
  SharedPtr<Actor> SpawnActor(const ActorBlueprint &blueprint, const geom::Transform &transform,
                              Actor *parent = nullptr,
                              rpc::AttachmentType attachment_type = rpc::AttachmentType::Rigid);
  SharedPtr<Actor> TrySpawnActor(const ActorBlueprint &blueprint,
                                 const geom::Transform &transform, Actor *parent = nullptr,
                                 rpc::AttachmentType attachment_type = rpc::AttachmentType::Rigid) noexcept;
  uint64_t Tick(time_duration timeout);
  SharedPtr<Map> GetMap() const;
  WorldSnapshot GetSnapshot() const;
  // Asynchronous mode: the mock server "ticks on its own", so this steps once.
  // Synchronous mode: nobody else ticks, so this times out.
  WorldSnapshot WaitForTick(time_duration timeout) const;
  std::optional<geom::Location> GetRandomLocationFromNavigation() const;
  rpc::WeatherParameters GetWeather() const;
  void SetWeather(const rpc::WeatherParameters &weather);
  bool IsWeatherEnabled() const { return true; }
  DebugHelper MakeDebugHelper() const { return DebugHelper(_episode); }
  rpc::EpisodeSettings GetSettings() const;
  uint64_t ApplySettings(const rpc::EpisodeSettings &settings, time_duration timeout);

  // Issue #21 (see mock/src/world_extras.cpp).
  detail::EpisodeProxy GetEpisode() const { return detail::EpisodeProxy(_episode); }
  SharedPtr<Actor> GetSpectator() const;
  SharedPtr<Actor> GetTrafficLightFromOpenDRIVE(const road::SignId &sign_id) const;
  SharedPtr<Actor> GetTrafficSign(const Landmark &landmark) const;
  SharedPtr<Actor> GetTrafficLight(const Landmark &landmark) const;
  std::vector<SharedPtr<Actor>> GetTrafficLightsFromWaypoint(const Waypoint &waypoint,
                                                             double distance) const;
  std::vector<SharedPtr<Actor>> GetTrafficLightsInJunction(const road::JuncId junc_id) const;
  void ResetAllTrafficLights();
  void FreezeAllTrafficLights(bool frozen);
  rpc::VehicleLightStateList GetVehiclesLightStates() const;
  std::vector<geom::BoundingBox> GetLevelBBs(uint8_t queried_tag) const;
  std::vector<rpc::EnvironmentObject> GetEnvironmentObjects(uint8_t queried_tag) const;
  void EnableEnvironmentObjects(std::vector<uint64_t> env_objects_ids, bool enable) const;
  std::vector<std::string> GetNamesOfAllObjects() const;
  std::optional<rpc::LabelledPoint> ProjectPoint(geom::Location location, geom::Vector3D direction,
                                                 float search_distance = 10000.f) const;
  std::optional<rpc::LabelledPoint> GroundProjection(geom::Location location,
                                                     float search_distance = 10000.0) const;
  std::vector<rpc::LabelledPoint> CastRay(geom::Location start_location,
                                          geom::Location end_location) const;
  void LoadLevelLayer(rpc::MapLayer map_layers) const;
  void UnloadLevelLayer(rpc::MapLayer map_layers) const;
  void SetPedestriansCrossFactor(float percentage);
  void SetPedestriansSeed(unsigned int seed);
  float GetIMUSensorGravity() const;  // ue5-dev only
  void SetIMUSensorGravity(float gravity);
  // CARLA ue58-dev only.
  std::vector<geom::Transform> GetEgoSpawnPoints() const;
  bool GetPublishTF() const;
  void SetPublishTF(bool publish_tf);
  void SpawnCustomMesh(const std::vector<float> &vertices, const std::vector<uint32_t> &triangles,
                       const std::string &material);
  void SetSkyLightMap(const rpc::TextureFloatColor &panorama, float intensity = 1.0f,
                      int32_t face_size = 512);
  void ClearSkyLightMap();
  bool HasSkyLightMap() const;
  SharedPtr<LightManager> GetLightManager() const;
  size_t OnTick(std::function<void(WorldSnapshot)> callback);
  void RemoveOnTick(size_t callback_id);
  void ApplyColorTextureToObjects(const std::vector<std::string> &objects_names,
                                  const rpc::MaterialParameter &parameter,
                                  const rpc::TextureColor &Texture);
  void ApplyFloatColorTextureToObjects(const std::vector<std::string> &objects_names,
                                       const rpc::MaterialParameter &parameter,
                                       const rpc::TextureFloatColor &Texture);
  void ApplyTexturesToObjects(const std::vector<std::string> &objects_names,
                              const rpc::TextureColor &diffuse_texture,
                              const rpc::TextureFloatColor &emissive_texture,
                              const rpc::TextureFloatColor &normal_texture,
                              const rpc::TextureFloatColor &ao_roughness_metallic_emissive_texture);

 private:
  std::shared_ptr<mock::Episode> _episode;
};

}  // namespace client

namespace traffic_manager {

enum class RoadOption : uint8_t {
  Void = 0,
  Left = 1,
  Right = 2,
  Straight = 3,
  LaneFollow = 4,
  ChangeLaneLeft = 5,
  ChangeLaneRight = 6,
  RoadEnd = 7
};

using ActorPtr = SharedPtr<client::Actor>;
using ActorId = rpc::ActorId;
using Path = std::vector<geom::Location>;
using Route = std::vector<uint8_t>;
using WaypointPtr = SharedPtr<client::Waypoint>;
using Action = std::pair<RoadOption, WaypointPtr>;
using ActionBuffer = std::vector<Action>;

// Records settings; the mock's autopilot drives straight at 0.5 throttle,
// scaled by the global percentage speed difference. Its plan for a vehicle
// is the imported route (or one LaneFollow), one action every 10 m ahead.
class TrafficManager {
 public:
  using ActorPtr = traffic_manager::ActorPtr;
  TrafficManager(std::shared_ptr<client::mock::Episode> episode, uint16_t port)
      : _episode(std::move(episode)), _port(port) {}
  uint16_t Port() const { return _port; }
  void SetSynchronousMode(bool mode);
  void SetRandomDeviceSeed(uint64_t seed);
  void SetHybridPhysicsMode(bool mode);
  void SetGlobalPercentageSpeedDifference(float percentage);
  void SetGlobalDistanceToLeadingVehicle(float distance);
  void SetPercentageSpeedDifference(const ActorPtr &actor, float percentage);
  void SetDistanceToLeadingVehicle(const ActorPtr &actor, float distance);
  void SetRandomLeftLaneChangePercentage(const ActorPtr &actor, float percentage);
  void SetRandomRightLaneChangePercentage(const ActorPtr &actor, float percentage);
  void SetPercentageRunningLight(const ActorPtr &actor, float percentage);
  void SetPercentageRunningSign(const ActorPtr &actor, float percentage);
  void SetPercentageIgnoreVehicles(const ActorPtr &actor, float percentage);
  void SetPercentageIgnoreWalkers(const ActorPtr &actor, float percentage);
  void SetKeepRightPercentage(const ActorPtr &actor, float percentage);
  void SetDesiredSpeed(const ActorPtr &actor, float value);
  void SetLaneOffset(const ActorPtr &actor, float offset);
  void SetAutoLaneChange(const ActorPtr &actor, bool enable);
  void SetForceLaneChange(const ActorPtr &actor, bool direction);
  void SetUpdateVehicleLights(const ActorPtr &actor, bool do_update);
  void SetOSMMode(const bool mode_switch);
  void SetCustomPath(const ActorPtr &actor, const Path path, const bool empty_buffer);
  void SetImportedRoute(const ActorPtr &actor, const Route route, const bool empty_buffer);
  void SetRespawnDormantVehicles(const bool mode_switch);
  void SetBoundariesRespawnDormantVehicles(const float lower_bound, const float upper_bound);
  void SetHybridPhysicsRadius(const float radius);
  void SetGlobalLaneOffset(float const offset);
  void SetCollisionDetection(const ActorPtr &reference_actor, const ActorPtr &other_actor,
                             const bool detect_collision);
  void SetLargeVehicleWideTurn(const ActorPtr &actor, const bool enable);
  void SetGlobalLargeVehicleWideTurn(const bool enable);
  void ShutDown();
  // As ue5-dev: (Void, nullptr) / an empty buffer for a vehicle the Traffic
  // Manager does not drive, or once it is shut down.
  Action GetNextAction(const ActorId &actor_id);
  ActionBuffer GetActionBuffer(const ActorId &actor_id);

 private:
  std::shared_ptr<client::mock::Episode> _episode;
  uint16_t _port;
};

}  // namespace traffic_manager

namespace client {

class Client {
 public:
  explicit Client(const std::string &host, uint16_t port, size_t worker_threads = 0u);
  void SetTimeout(time_duration timeout) { _timeout = timeout; }
  time_duration GetTimeout() { return _timeout; }
  std::string GetClientVersion() const { return carla::version(); }
  std::string GetServerVersion() const;
  World GetWorld() const;
  World ReloadWorld(bool reset_settings = true) const;
  World LoadWorld(std::string map_name, bool reset_settings = true,
                  rpc::MapLayer map_layers = rpc::MapLayer::All) const;
  void ApplyBatch(std::vector<rpc::Command> commands, bool do_tick_cue = false) const;
  traffic_manager::TrafficManager GetInstanceTM(uint16_t port = 8000) const;
  std::string StartRecorder(std::string name, bool additional_data = false,
                            bool stop_replayer = true);
  void StopRecorder();
  std::string ShowRecorderFileInfo(std::string name, bool show_all);
  std::string ShowRecorderCollisions(std::string name, char type1, char type2);
  std::string ShowRecorderActorsBlocked(std::string name, double min_time, double min_distance);
  std::string ReplayFile(std::string name, double start, double duration, uint32_t follow_id,
                         bool replay_sensors, bool replay_weather = false,
                         const geom::Transform &offset = geom::Transform(),
                         std::string map_override = "");
  void StopReplayer(bool keep_actors);
  void SetReplayerTimeFactor(double time_factor);
  void SetReplayerIgnoreHero(bool ignore_hero);
  void SetReplayerIgnoreSpectator(bool ignore_spectator);
  std::vector<std::string> GetAvailableMaps() const;
  // CARLA ue58-dev only.
  std::vector<rpc::ContentPackInfo> GetContentPacks() const;
  rpc::ContentPackInfo MountContentPack(const std::string &path) const;
  bool UnmountContentPack(const std::string &name) const;
  bool SetFilesBaseFolder(const std::string &path);
  std::vector<std::string> GetRequiredFiles(const std::string &folder = "",
                                            const bool download = true) const;
  void RequestFile(const std::string &name) const;
  void LoadWorldIfDifferent(std::string map_name, bool reset_settings = true,
                            rpc::MapLayer map_layers = rpc::MapLayer::All) const;
  World GenerateOpenDriveWorld(std::string opendrive,
                               const rpc::OpendriveGenerationParameters &params,
                               bool reset_settings = true) const;
  std::vector<rpc::CommandResponse> ApplyBatchSync(std::vector<rpc::Command> commands,
                                                   bool do_tick_cue = false) const;

 private:
  std::string _endpoint;
  time_duration _timeout = time_duration::milliseconds(5000);
};

}  // namespace client

namespace sensor {

class SensorData : public std::enable_shared_from_this<SensorData> {
 public:
  SensorData(size_t frame, double timestamp, const geom::Transform &transform)
      : _frame(frame), _timestamp(timestamp), _transform(transform) {}
  virtual ~SensorData() = default;
  size_t GetFrame() const { return _frame; }
  double GetTimestamp() const { return _timestamp; }
  const geom::Transform &GetSensorTransform() const { return _transform; }

 private:
  size_t _frame;
  double _timestamp;
  geom::Transform _transform;
};

namespace data {

struct Color {
  Color() = default;
  Color(uint8_t in_r, uint8_t in_g, uint8_t in_b, uint8_t in_a = 255u)
      : b(in_b), g(in_g), r(in_r), a(in_a) {}
  uint8_t b = 0u;
  uint8_t g = 0u;
  uint8_t r = 0u;
  uint8_t a = 0u;
};

// LibCarla: Image = ImageTmpl<Color>, OpticalFlowImage = ImageTmpl<OpticalFlowPixel>.
template <typename PixelT>
class ImageTmpl : public SensorData {
 public:
  using pixel_type = PixelT;
  ImageTmpl(size_t frame, double timestamp, const geom::Transform &t, size_t width, size_t height,
            float fov)
      : SensorData(frame, timestamp, t), _width(width), _height(height), _fov(fov),
        _pixels(width * height) {}
  size_t GetWidth() const { return _width; }
  size_t GetHeight() const { return _height; }
  float GetFOVAngle() const { return _fov; }
  const PixelT *data() const { return _pixels.data(); }
  PixelT *data() { return _pixels.data(); }
  size_t size() const { return _pixels.size(); }
  auto begin() const { return _pixels.begin(); }
  auto end() const { return _pixels.end(); }

 private:
  size_t _width, _height;
  float _fov;
  std::vector<PixelT> _pixels;
};

using Image = ImageTmpl<Color>;

struct OpticalFlowPixel {
  OpticalFlowPixel() = default;
  OpticalFlowPixel(float in_x, float in_y) : x(in_x), y(in_y) {}
  float x = 0;
  float y = 0;
};

using OpticalFlowImage = ImageTmpl<OpticalFlowPixel>;

class LidarDetection {
 public:
  geom::Location point;
  float intensity = 0.0f;

  LidarDetection() = default;
  LidarDetection(geom::Location p, float i) : point(p), intensity(i) {}

  void WritePlyHeaderInfo(std::ostream &out) const {
    out << "property float32 x\n"
           "property float32 y\n"
           "property float32 z\n"
           "property float32 I";
  }

  void WriteDetection(std::ostream &out) const {
    out << point.x << ' ' << point.y << ' ' << point.z << ' ' << intensity;
  }
};

class LidarMeasurement : public SensorData {
 public:
  LidarMeasurement(size_t frame, double timestamp, const geom::Transform &t, float angle,
                   std::vector<uint32_t> per_channel, std::vector<LidarDetection> points)
      : SensorData(frame, timestamp, t), _angle(angle), _per_channel(std::move(per_channel)),
        _points(std::move(points)) {}
  float GetHorizontalAngle() const { return _angle; }
  uint32_t GetChannelCount() const { return static_cast<uint32_t>(_per_channel.size()); }
  uint32_t GetPointCount(size_t channel) const { return _per_channel.at(channel); }
  const LidarDetection *data() const { return _points.data(); }
  size_t size() const { return _points.size(); }
  auto begin() const { return _points.begin(); }
  auto end() const { return _points.end(); }

 private:
  float _angle;
  std::vector<uint32_t> _per_channel;
  std::vector<LidarDetection> _points;
};

class GnssMeasurement : public SensorData {
 public:
  GnssMeasurement(size_t frame, double timestamp, const geom::Transform &t, double lat,
                  double lon, double alt)
      : SensorData(frame, timestamp, t), _lat(lat), _lon(lon), _alt(alt) {}
  double GetLatitude() const { return _lat; }
  double GetLongitude() const { return _lon; }
  double GetAltitude() const { return _alt; }

 private:
  double _lat, _lon, _alt;
};

class IMUMeasurement : public SensorData {
 public:
  IMUMeasurement(size_t frame, double timestamp, const geom::Transform &t,
                 const geom::Vector3D &accel, const geom::Vector3D &gyro, float compass)
      : SensorData(frame, timestamp, t), _accel(accel), _gyro(gyro), _compass(compass) {}
  geom::Vector3D GetAccelerometer() const { return _accel; }
  geom::Vector3D GetGyroscope() const { return _gyro; }
  float GetCompass() const { return _compass; }

 private:
  geom::Vector3D _accel, _gyro;
  float _compass;
};

class CollisionEvent : public SensorData {
 public:
  CollisionEvent(size_t frame, double timestamp, const geom::Transform &t,
                 SharedPtr<client::Actor> self, SharedPtr<client::Actor> other,
                 const geom::Vector3D &impulse)
      : SensorData(frame, timestamp, t), _self(std::move(self)), _other(std::move(other)),
        _impulse(impulse) {}
  SharedPtr<client::Actor> GetActor() const { return _self; }
  SharedPtr<client::Actor> GetOtherActor() const { return _other; }
  const geom::Vector3D &GetNormalImpulse() const { return _impulse; }

 private:
  SharedPtr<client::Actor> _self, _other;
  geom::Vector3D _impulse;
};

}  // namespace data
}  // namespace sensor
}  // namespace carla

#include "carla/mock/Lights.h"  // issue #21
