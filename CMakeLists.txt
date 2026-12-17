cmake_minimum_required(VERSION 3.27.2)  # CARLA UE5 requires 3.27.2

# The version lives in python/typesafe_carla/__init__.py (single source of truth).
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/python/typesafe_carla/__init__.py" _tsc_version_line
     REGEX "^__version__ = ")
string(REGEX REPLACE "^__version__ = \"([0-9]+\\.[0-9]+\\.[0-9]+)[^\"]*\"$" "\\1"
       TSC_VERSION "${_tsc_version_line}")
project(typesafe_carla VERSION ${TSC_VERSION} LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)  # LibCarla UE5 headers require C++20
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# tools/bindgen parses the shim with these flags (validate, coverage).
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_VISIBILITY_PRESET hidden)
set(CMAKE_VISIBILITY_INLINES_HIDDEN ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
# No fused multiply-add contraction (GCC's default for C++ is
# -ffp-contract=fast): float results bit for bit as the official module's on
# x86-64, whose baseline has no FMA, also where FMA is baseline (aarch64),
# e.g. Transform::GetMatrix's `cy * sp * sr - sy * cr` (issue #90's tests).
# For the shim, the mock and LibCarla alike.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-ffp-contract=off)
endif()
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()

# ---------------------------------------------------------------------------
# Backend selection
#
#   libcarla : LibCarla's client library built from CARLA UE5 sources, fetched
#              at CARLA_GIT_REF (default: ue5-dev) or taken from
#              CARLA_SOURCE_DIR. See cmake/FetchCarla.cmake.
#   mock     : in-memory stand-in for LibCarla (native/mock); for tests and
#              development without a CARLA server. Not a simulator.
#
# The selected backend is reported at runtime by tsc_backend_name() and by
# typesafe_carla.backend().
# ---------------------------------------------------------------------------
if(DEFINED ENV{TSC_BACKEND} AND NOT "$ENV{TSC_BACKEND}" STREQUAL "")
  set(_tsc_backend_default "$ENV{TSC_BACKEND}")
else()
  set(_tsc_backend_default "libcarla")
endif()
set(TSC_BACKEND "${_tsc_backend_default}" CACHE STRING "Native backend: libcarla or mock")
set_property(CACHE TSC_BACKEND PROPERTY STRINGS libcarla mock)
if(NOT TSC_BACKEND MATCHES "^(libcarla|mock)$")
  message(FATAL_ERROR "Unknown TSC_BACKEND '${TSC_BACKEND}' (expected libcarla or mock)")
endif()
message(STATUS "typesafe_carla backend: ${TSC_BACKEND}")

# ---------------------------------------------------------------------------
# Build metadata
# ---------------------------------------------------------------------------
set(TSC_BUILD_COMMIT "unknown")
find_package(Git QUIET)
if(GIT_FOUND AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.git")
  execute_process(
    COMMAND "${GIT_EXECUTABLE}" rev-parse --short=12 HEAD
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    OUTPUT_VARIABLE _commit OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET
    RESULT_VARIABLE _commit_result)
  if(_commit_result EQUAL 0 AND _commit)
    set(TSC_BUILD_COMMIT "${_commit}")
  endif()
endif()

# ---------------------------------------------------------------------------
# The C ABI shim
# ---------------------------------------------------------------------------
add_library(typesafe_carla_ffi SHARED
  native/src/actor.cpp
  native/src/batch.cpp
  native/src/blueprint.cpp
  native/src/client.cpp
  native/src/error.cpp
  native/src/geo.cpp
  native/src/handle.cpp
  native/src/map.cpp
  native/src/queue_signal.cpp
  native/src/sensor.cpp
  native/src/sensor_image.cpp
  native/src/sensor_source.cpp
  native/src/snapshot.cpp
  native/src/traffic_manager.cpp
  native/src/vehicle.cpp
  native/src/walker.cpp
  native/src/world.cpp
  native/src/world_queries.cpp
  native/src/light_manager.cpp
  native/src/shared_types.cpp
  native/src/generated/bindings.cpp
)
target_include_directories(typesafe_carla_ffi
  PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/native/include"
  PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/native/src")
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(typesafe_carla_ffi PRIVATE -Wall -Wextra)
  # Export only the tsc_* C ABI; keep LibCarla, Boost and libstdc++ template
  # instantiations out of the dynamic symbol table.
  target_link_options(typesafe_carla_ffi PRIVATE
    "-Wl,--version-script=${CMAKE_CURRENT_SOURCE_DIR}/native/src/exports.map"
    -Wl,--no-undefined)
  set_property(TARGET typesafe_carla_ffi APPEND PROPERTY LINK_DEPENDS
               "${CMAKE_CURRENT_SOURCE_DIR}/native/src/exports.map")
endif()
# Sensor plugins are loaded with dlopen (ABI 5.3, sensor_source.cpp).
target_link_libraries(typesafe_carla_ffi PRIVATE ${CMAKE_DL_LIBS})
# Dependencies are found next to the library ($ORIGIN), never in /usr/lib.
set_target_properties(typesafe_carla_ffi PROPERTIES
  BUILD_RPATH "$ORIGIN"
  INSTALL_RPATH "$ORIGIN")

if(TSC_BACKEND STREQUAL "mock")
  set(TSC_CARLA_RESOLVED_REF "mock")
  set(TSC_CARLA_COMMIT "mock")
  set(TSC_CARLA_PATCHES "none")
  add_library(carla_mock STATIC native/mock/src/mock.cpp native/mock/src/weather.cpp
              native/mock/src/world_extras.cpp)
  target_include_directories(carla_mock PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/native/mock/include")
  target_link_libraries(typesafe_carla_ffi PRIVATE carla_mock)
else()
  include(cmake/FetchCarla.cmake)
  include(cmake/LibCarlaPrebuilt.cmake)

  # CARLA 0.10.0's carla/client/FileTransfer.h uses uint8_t without including
  # <cstdint>; newer GCC (14, in the manylinux release image) no longer
  # provides it transitively. Force-include it for CARLA and for the shim
  # (which includes that header through Client.h). Harmless for other refs.
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    set(_tsc_include_cstdint "$<$<COMPILE_LANGUAGE:CXX>:SHELL:-include cstdint>")
    add_compile_options("${_tsc_include_cstdint}")
    target_compile_options(typesafe_carla_ffi PRIVATE "${_tsc_include_cstdint}")
  endif()
endif()

if(TSC_BACKEND STREQUAL "libcarla" AND TSC_CARLA_PREBUILT_PREFIX)
  # LibCarla and its dependencies from a prebuilt prefix: nothing to fetch or
  # build (cmake/LibCarlaPrebuilt.cmake).
  tsc_import_libcarla_prebuilt("${TSC_CARLA_PREBUILT_PREFIX}" "${TSC_CARLA_PREBUILT_SHA}")
  target_link_libraries(typesafe_carla_ffi PRIVATE carla-client)
elseif(TSC_BACKEND STREQUAL "libcarla")
  # Client library only: no server, Unreal, Python API, examples or tests.
  # (CARLA sets policy CMP0077, so these normal variables override its options.)
  set(BUILD_CARLA_CLIENT ON)
  set(BUILD_CARLA_SERVER OFF)
  set(BUILD_CARLA_UNREAL OFF)
  set(BUILD_PYTHON_API OFF)
  set(BUILD_EXAMPLES OFF)
  set(BUILD_LIBCARLA_TESTS OFF)
  set(BUILD_OSM_WORLD_RENDERER OFF)
  set(ENABLE_ROS2 OFF)
  set(ENABLE_ROS2_DEMO OFF)
  set(ENABLE_OSM2ODR OFF)
  set(ENABLE_RSS OFF)
  set(ENABLE_PYTORCH OFF)
  set(ENABLE_STREETMAP OFF)
  set(ENABLE_ALL_WARNINGS OFF)
  set(ENABLE_RTTI ON)        # Actor::as_vehicle relies on dynamic_pointer_cast
  set(ENABLE_EXCEPTIONS ON)  # errors are caught and converted at the C ABI

  # CARLA unconditionally downloads SQLite for its server-side tools, but
  # carla-client never links it. Point FetchContent at an empty stand-in so the
  # build does not depend on sqlite.org (override by setting
  # FETCHCONTENT_SOURCE_DIR_SQLITE3 yourself). If a future CARLA makes the
  # client use SQLite, the link fails loudly rather than silently.
  if(NOT FETCHCONTENT_SOURCE_DIR_SQLITE3)
    set(_tsc_sqlite_stub "${CMAKE_BINARY_DIR}/_deps/sqlite3-unused")
    file(MAKE_DIRECTORY "${_tsc_sqlite_stub}")
    foreach(_f sqlite3.h sqlite3.c)
      file(WRITE "${_tsc_sqlite_stub}/${_f}" "/* unused by carla-client */\n")
    endforeach()
    file(WRITE "${_tsc_sqlite_stub}/shell.c" "int main(void) { return 1; }\n")
    set(FETCHCONTENT_SOURCE_DIR_SQLITE3 "${_tsc_sqlite_stub}")
  endif()
  # Boost.Python. CARLA requests it from Boost even with BUILD_PYTHON_API=OFF,
  # which Boost rejects ("library 'python' has been explicitly requested, but
  # BOOST_ENABLE_PYTHON is OFF"), and some refs (0.10.0) link carla-client
  # against Boost::python unconditionally. The client sources only use
  # Boost.Python under LIBCARLA_WITH_PYTHON_SUPPORT, which is never defined
  # here, so: build Boost without it, and satisfy any such link with an empty
  # target (unused on refs that do not link it). No Python headers or
  # libpython are needed (manylinux has no libpython). CARLA requires
  # CMake >= 3.27 (CMP0126 NEW), so the normal variable shadows the cache
  # entry CARLA's Dependencies.cmake writes.
  file(READ "${TSC_CARLA_DIR}/CMake/Dependencies.cmake" _tsc_deps)
  if(_tsc_deps MATCHES "set \\([ \t\r\n]*BOOST_INCLUDED_PROJECTS([^)]*)\\)")
    string(REGEX REPLACE "[ \t\r\n]+" ";" _tsc_boost_libs "${CMAKE_MATCH_1}")
    list(FILTER _tsc_boost_libs EXCLUDE REGEX "^(python|)$")
    set(BOOST_INCLUDE_LIBRARIES "${_tsc_boost_libs}")
    message(STATUS "typesafe_carla: Boost libraries for LibCarla: ${_tsc_boost_libs}")
  else()
    message(WARNING "typesafe_carla: could not read CARLA's Boost library list; "
                    "configuring Boost may fail on BOOST_ENABLE_PYTHON")
  endif()
  if(NOT TARGET Boost::python)
    add_library(Boost::python INTERFACE IMPORTED)
  endif()

  # CMake 4 removed compatibility with cmake_minimum_required < 3.5, which some
  # of CARLA's dependencies (e.g. libpng in 0.10.0) still declare. ue5-dev sets
  # this itself; older refs need it from us.
  if(CMAKE_VERSION VERSION_GREATER_EQUAL "4.0" AND NOT DEFINED CMAKE_POLICY_VERSION_MINIMUM)
    set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
  endif()

  # CARLA sets ZLIB_INCLUDE_DIRS to zlib's source and build directories with
  # `set(ZLIB_INCLUDE_DIRS <src> <build> CACHE INTERNAL "")`, which keeps only
  # the source directory; zlib generates zconf.h in its build directory, so
  # libpng's pnglibconf step then finds zconf.h only if the system has one
  # (zlib1g-dev) and fails otherwise. A normal variable with both shadows the
  # cache entry (CMP0126, NEW from CARLA's minimum CMake 3.27).
  if(FETCHCONTENT_BASE_DIR)
    set(_tsc_fc_base "${FETCHCONTENT_BASE_DIR}")
  else()
    set(_tsc_fc_base "${CMAKE_BINARY_DIR}/_deps")
  endif()
  set(ZLIB_INCLUDE_DIRS "${_tsc_fc_base}/zlib-src;${_tsc_fc_base}/zlib-build")

  # CARLA ue58-dev gave LibCarla's image output jpeg and tiff, each an
  # ExternalProject (libjpeg-turbo, libtiff) that carla-client links. The shim
  # never uses LibCarla's ImageIO -- native/src/sensor_image.cpp writes PNG
  # itself, because LibCarla's build does not export libpng's headers -- and an
  # ExternalProject's sources do not exist at configure time, so their licenses
  # could not be collected into THIRD_PARTY_NOTICES from what was built.
  # Build LibCarla with the formats that need no library of their own instead;
  # the refs before ue58-dev ignore the variable.
  set(LIBCARLA_IMAGE_SUPPORTED_FORMATS "png;bmp;tga;pnm")

  add_subdirectory("${TSC_CARLA_DIR}" "${CMAKE_BINARY_DIR}/carla" EXCLUDE_FROM_ALL SYSTEM)
  if(NOT TARGET carla-client)
    message(FATAL_ERROR "CARLA at ${TSC_CARLA_DIR} did not define the carla-client target")
  endif()
  target_link_libraries(typesafe_carla_ffi PRIVATE carla-client)

  include(cmake/CarlaVersion.cmake)
  tsc_carla_version("${TSC_CARLA_DIR}/CMakeLists.txt" TSC_CARLA_VERSION)
  set(TSC_CARLA_LICENSE_FILE "${TSC_CARLA_DIR}/LICENSE")
  # LibCarla (MIT) is linked statically; the wheel ships its license notice,
  # and the notices of everything else linked in with it (Boost, rpclib,
  # Recast, libpng, zlib, LibCarla's vendored sources), collected from the
  # fetched sources. Configuring fails if any expected license text is missing.
  include(cmake/ThirdPartyNotices.cmake)
  set(TSC_CARLA_NOTICES_COMPONENTS "${CMAKE_BINARY_DIR}/THIRD_PARTY_NOTICES.components")
  tsc_collect_third_party_notices("${TSC_CARLA_NOTICES_COMPONENTS}")
  file(READ "${TSC_CARLA_NOTICES_COMPONENTS}" TSC_CARLA_NOTICES_COMPONENTS_TEXT)

  # `cmake --build <dir> --target libcarla_prebuilt` makes a relocatable
  # prefix of what was just built, for TSC_CARLA_PREBUILT_DIR (CI publishes
  # them; docs/releasing.md, "LibCarla prebuilt").
  set(TSC_CARLA_PREBUILT_OUTPUT "${CMAKE_BINARY_DIR}/libcarla-prebuilt" CACHE PATH
      "Where the libcarla_prebuilt target assembles the LibCarla prebuilt")
  tsc_add_libcarla_prebuilt_target("${TSC_CARLA_PREBUILT_OUTPUT}")
endif()

target_compile_definitions(typesafe_carla_ffi PRIVATE
  TSC_BUILD_COMMIT="${TSC_BUILD_COMMIT}"
  TSC_CARLA_GIT_REF="${TSC_CARLA_RESOLVED_REF}"
  TSC_CARLA_GIT_COMMIT="${TSC_CARLA_COMMIT}")

# ---------------------------------------------------------------------------
# Tests (plain C client of the ABI)
# ---------------------------------------------------------------------------
option(TSC_BUILD_TESTS "Build native tests" ON)
if(TSC_BUILD_TESTS AND NOT SKBUILD)
  enable_testing()
  add_executable(test_ffi tests/native/test_ffi.c)
  target_link_libraries(test_ffi PRIVATE typesafe_carla_ffi)
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_ffi PRIVATE -Wall -Wextra -Werror -std=c99)
  endif()
  find_package(Threads REQUIRED)
  target_link_libraries(test_ffi PRIVATE Threads::Threads)
  add_test(NAME test_ffi COMMAND test_ffi)
  set_tests_properties(test_ffi PROPERTIES LABELS "${TSC_BACKEND}")

  # ffi.h under strict standards (-pedantic-errors): C99, C11 and C++17. The
  # header must not need compiler extensions its users did not ask for.
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    set(_tsc_strict_src "${CMAKE_CURRENT_SOURCE_DIR}/tests/native/test_header_strict.c")
    set(_tsc_strict_inc "-I${CMAKE_CURRENT_SOURCE_DIR}/native/include")
    foreach(_std c99 c11)
      add_test(NAME header_strict_${_std}
               COMMAND ${CMAKE_C_COMPILER} -std=${_std} -pedantic-errors -Wall -Wextra -Werror
                       -fsyntax-only ${_tsc_strict_inc} ${_tsc_strict_src})
      set_tests_properties(header_strict_${_std} PROPERTIES LABELS "${TSC_BACKEND}")
    endforeach()
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      add_test(NAME header_strict_cxx17
               COMMAND ${CMAKE_CXX_COMPILER} -x c++ -std=c++17 -pedantic-errors -Wall -Wextra
                       -Werror -fsyntax-only ${_tsc_strict_inc} ${_tsc_strict_src})
      set_tests_properties(header_strict_cxx17 PROPERTIES LABELS "${TSC_BACKEND}")
    endif()
  endif()

  # Generated with the bindings (tools/bindgen): NULL-handle checks for every
  # generated function.
  # ABI 5.3: sensor sources, and a plugin loaded through get_proc only.
  add_library(test_sensor_plugin MODULE tests/native/test_sensor_plugin.c)
  target_include_directories(test_sensor_plugin PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/native/include")
  add_executable(test_sensor_source tests/native/test_sensor_source.c)
  target_link_libraries(test_sensor_source PRIVATE typesafe_carla_ffi)
  target_compile_definitions(test_sensor_source PRIVATE
    TSC_TEST_PLUGIN_PATH="$<TARGET_FILE:test_sensor_plugin>")
  add_dependencies(test_sensor_source test_sensor_plugin)
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_sensor_source PRIVATE -Wall -Wextra -Werror -std=c99)
    target_compile_options(test_sensor_plugin PRIVATE -Wall -Wextra -Werror -std=c99)
  endif()
  add_test(NAME test_sensor_source COMMAND test_sensor_source)
  set_tests_properties(test_sensor_source PROPERTIES LABELS "${TSC_BACKEND}")

  add_executable(test_generated tests/native/test_generated.c)
  target_link_libraries(test_generated PRIVATE typesafe_carla_ffi)
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_generated PRIVATE -Wall -Wextra -Werror -std=c99)
  endif()
  add_test(NAME test_generated COMMAND test_generated)
  set_tests_properties(test_generated PROPERTIES LABELS "${TSC_BACKEND}")

  # The shim's image converters, bit for bit against LibCarla's ImageConverter
  # (Boost.GIL). Needs real LibCarla headers, so libcarla builds only.
  if(TSC_BACKEND STREQUAL "libcarla")
    add_executable(test_image_converter tests/native/test_image_converter.cpp
                   native/src/sensor_image.cpp)
    target_include_directories(test_image_converter PRIVATE
      "${CMAKE_CURRENT_SOURCE_DIR}/native/include" "${CMAKE_CURRENT_SOURCE_DIR}/native/src")
    target_link_libraries(test_image_converter PRIVATE carla-client)
    add_test(NAME test_image_converter COMMAND test_image_converter)
    set_tests_properties(test_image_converter PROPERTIES LABELS "${TSC_BACKEND}")
  endif()
endif()

# ---------------------------------------------------------------------------
# Wheel layout (scikit-build-core installs only the "typesafe_carla" component,
# so CARLA's own install rules never end up in the wheel)
#
#   typesafe_carla/_native/libtypesafe_carla_ffi.so
#   typesafe_carla/_native/LICENSE.CARLA          (libcarla backend)
#   typesafe_carla/_native/THIRD_PARTY_NOTICES    (libcarla backend)
#   typesafe_carla/_include/typesafe_carla/ffi.h
#
# A release wheel merges one such _native/ per CARLA ref: the default ref's in
# _native/, every other one's in _native/refs/<ref>/
# (tools/merge_native_wheels.py; TYPESAFE_CARLA_CARLA_REF selects one).
# ---------------------------------------------------------------------------
install(TARGETS typesafe_carla_ffi
        LIBRARY DESTINATION typesafe_carla/_native COMPONENT typesafe_carla)
# The C ABI header, for sensor plugins built against an installation (ABI 5.3;
# typesafe_carla.paths.include_dir()).
install(FILES native/include/typesafe_carla/ffi.h DESTINATION typesafe_carla/_include/typesafe_carla
        COMPONENT typesafe_carla)
# What this wheel was built from; read by typesafe_carla.paths.build_info()
# without loading the library.
if(NOT TSC_BACKEND STREQUAL "libcarla")
  set(TSC_CARLA_VERSION "mock")
endif()
file(WRITE "${CMAKE_BINARY_DIR}/BUILD_INFO.json" "{
  \"typesafe_carla\": \"${PROJECT_VERSION}\",
  \"build_commit\": \"${TSC_BUILD_COMMIT}\",
  \"backend\": \"${TSC_BACKEND}\",
  \"carla_version\": \"${TSC_CARLA_VERSION}\",
  \"carla_git_ref\": \"${TSC_CARLA_RESOLVED_REF}\",
  \"carla_git_commit\": \"${TSC_CARLA_COMMIT}\",
  \"carla_patches\": \"${TSC_CARLA_PATCHES}\"
}
")
install(FILES "${CMAKE_BINARY_DIR}/BUILD_INFO.json" DESTINATION typesafe_carla/_native
        COMPONENT typesafe_carla)

if(TSC_BACKEND STREQUAL "libcarla")
  # LibCarla's license and the notices of everything linked with it (see
  # above; from the prebuilt, which collected them when it was built).
  install(FILES "${TSC_CARLA_LICENSE_FILE}" DESTINATION typesafe_carla/_native
          RENAME LICENSE.CARLA COMPONENT typesafe_carla)
  include(cmake/ThirdPartyNotices.cmake)
  tsc_write_third_party_notices("${CMAKE_BINARY_DIR}/THIRD_PARTY_NOTICES"
                                "${TSC_CARLA_NOTICES_COMPONENTS_TEXT}")
  install(FILES "${CMAKE_BINARY_DIR}/THIRD_PARTY_NOTICES" DESTINATION typesafe_carla/_native
          COMPONENT typesafe_carla)
endif()
