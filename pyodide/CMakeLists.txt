# typesafe_carla for Pyodide: LibCarla's client, the C ABI shim and an
# in-process mini-carla, built with Emscripten (wasm32-emscripten) into one
# CPython extension module (a Pyodide side module). docs/pyodide.md.
#
#   emcmake cmake -S pyodide -B build-pyodide -DTSC_CARLA_DIR=... -DTSC_BOOST_DIR=... \
#       -DTSC_RPCLIB_DIR=... -DTSC_RECAST_DIR=... -DTSC_MINI_CARLA_CAPI=.../libmini_carla_capi.a \
#       -DTSC_PYTHON_INCLUDE=<pyodide xbuildenv python include>
#
# LibCarla's sources are those of the libcarla backend (cmake/FetchCarla.cmake,
# the same ref and patches); its dependencies are the versions CARLA pins.
cmake_minimum_required(VERSION 3.20)
project(typesafe_carla_pyodide LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

set(TSC_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")
foreach(_v TSC_CARLA_DIR TSC_BOOST_DIR TSC_RPCLIB_DIR TSC_RECAST_DIR TSC_MINI_CARLA_CAPI TSC_PYTHON_INCLUDE)
  if(NOT ${_v})
    message(FATAL_ERROR "${_v} is required")
  endif()
endforeach()

# Pyodide's flags (pyodide config get cflags / ldflags): wasm exceptions and
# longjmp, PIC.
set(TSC_WASM_FLAGS -fPIC -fwasm-exceptions -sSUPPORT_LONGJMP=wasm)
add_compile_options(${TSC_WASM_FLAGS})

set(LC "${TSC_CARLA_DIR}/LibCarla/source")

# carla/Version.h, as CARLA's own build writes it (CMake/CarlaVersion.cmake:
# the tag at HEAD, else <version>-<commit>), into the build directory.
file(READ "${TSC_CARLA_DIR}/CMakeLists.txt" _carla_cmakelists)
string(REGEX MATCH "CARLA_VERSION_MAJOR ([0-9]+)" _m "${_carla_cmakelists}")
set(_major "${CMAKE_MATCH_1}")
string(REGEX MATCH "CARLA_VERSION_MINOR ([0-9]+)" _m "${_carla_cmakelists}")
set(CARLA_VERSION "${_major}.${CMAKE_MATCH_1}")
set(CARLA_VERSION_GIT_DIR "${TSC_CARLA_DIR}")
set(CARLA_VERSION_SOURCE "${LC}/carla/Version.h.in")
set(CARLA_VERSION_DESTINATION "${CMAKE_BINARY_DIR}/generated/carla/Version.h")
include("${TSC_CARLA_DIR}/CMake/CarlaVersion.cmake")
message(STATUS "typesafe_carla (pyodide): LibCarla version string ${CARLA_VERSION_STRING}")

# --- Boost (headers only: asio, geometry, gil, ... as CARLA's list) ---------
file(GLOB _boost_includes LIST_DIRECTORIES true "${TSC_BOOST_DIR}/libs/*/include" "${TSC_BOOST_DIR}/libs/numeric/*/include")

# --- Recast/Detour (walker navigation) ---------------------------------------
file(GLOB _recast_sources
  "${TSC_RECAST_DIR}/Recast/Source/*.cpp"
  "${TSC_RECAST_DIR}/Detour/Source/*.cpp"
  "${TSC_RECAST_DIR}/DetourCrowd/Source/*.cpp")
add_library(tsc_recast STATIC ${_recast_sources})
target_include_directories(tsc_recast PUBLIC
  "${TSC_RECAST_DIR}/Recast/Include" "${TSC_RECAST_DIR}/Detour/Include" "${TSC_RECAST_DIR}/DetourCrowd/Include"
  "${TSC_RECAST_DIR}")

# --- rpclib: its msgpack and its error types only; no client, no asio ------
add_library(tsc_rpclib STATIC "${TSC_RPCLIB_DIR}/lib/rpc/rpc_error.cc" "${TSC_RPCLIB_DIR}/dependencies/src/format.cc")
target_include_directories(tsc_rpclib PUBLIC "${TSC_RPCLIB_DIR}/include" "${TSC_RPCLIB_DIR}/dependencies/include")
target_compile_definitions(tsc_rpclib PUBLIC RPCLIB_MSGPACK=clmdep_msgpack RPCLIB_ASIO=clmdep_asio RPCLIB_FMT=clmdep_fmt)

# --- LibCarla's client -------------------------------------------------------
file(GLOB _carla_sources
  "${LC}/carla/*.cpp"
  "${LC}/carla/client/*.cpp"
  "${LC}/carla/client/detail/*.cpp"
  "${LC}/carla/geom/*.cpp"
  "${LC}/carla/image/*.cpp"
  "${LC}/carla/nav/*.cpp"
  "${LC}/carla/opendrive/*.cpp"
  "${LC}/carla/opendrive/parser/*.cpp"
  "${LC}/carla/pointcloud/*.cpp"
  "${LC}/carla/road/*.cpp"
  "${LC}/carla/road/element/*.cpp"
  "${LC}/carla/road/general/*.cpp"
  "${LC}/carla/road/object/*.cpp"
  "${LC}/carla/road/signal/*.cpp"
  "${LC}/carla/rpc/*.cpp"
  "${LC}/carla/sensor/*.cpp"
  "${LC}/carla/sensor/data/*.cpp"
  "${LC}/carla/sensor/s11n/*.cpp"
  "${LC}/carla/streaming/detail/*.cpp"
  "${LC}/carla/trafficmanager/*.cpp"
  "${LC}/carla/agents/navigation/*.cpp"
  "${LC}/third-party/odrSpiral/*.cpp"
  "${LC}/third-party/pugixml/*.cpp")
# pugixml is vendored in LibCarla up to CARLA 1.0; ue58-dev fetches it
# (build.sh passes the release it names as TSC_PUGIXML_DIR).
if(TSC_PUGIXML_DIR)
  list(APPEND _carla_sources "${TSC_PUGIXML_DIR}/src/pugixml.cpp")
endif()
# The TCP transports (rpclib's socket, asio stream clients) and the servers
# are what the in-process transport replaces.
list(FILTER _carla_sources EXCLUDE REGEX "/carla/(streaming/detail/tcp|multigpu)/")
add_library(tsc_libcarla STATIC ${_carla_sources} "${CMAKE_CURRENT_SOURCE_DIR}/transport/src/Transport.cpp")
# The transport's headers shadow LibCarla's carla/rpc/Client.h and
# carla/streaming/Client.h: they come first.
target_include_directories(tsc_libcarla BEFORE PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/transport/include")
target_include_directories(tsc_libcarla PUBLIC "${CMAKE_BINARY_DIR}/generated" "${LC}" "${LC}/third-party" ${_boost_includes})
if(TSC_PUGIXML_DIR)
  target_include_directories(tsc_libcarla PUBLIC "${TSC_PUGIXML_DIR}/src")
endif()
target_link_libraries(tsc_libcarla PUBLIC tsc_rpclib tsc_recast)
# LIBCARLA_TM_SINGLE_THREADED: the Traffic Manager without threads or RPC
# (cmake/carla-patches/0004); TSC_INPROCESS: pyodide/carla-patches/0002.
target_compile_definitions(tsc_libcarla PUBLIC
  LIBCARLA_IMAGE_SUPPORT_PNG=0 BOOST_ASIO_DISABLE_THREADS=0 TSC_INPROCESS=1 LIBCARLA_TM_SINGLE_THREADED=1)
target_compile_options(tsc_libcarla PRIVATE -w)

# --- typesafe_carla's C ABI (native/src, unchanged) -------------------------
add_library(tsc_ffi STATIC
  ${TSC_ROOT}/native/src/actor.cpp
  ${TSC_ROOT}/native/src/batch.cpp
  ${TSC_ROOT}/native/src/blueprint.cpp
  ${TSC_ROOT}/native/src/client.cpp
  ${TSC_ROOT}/native/src/error.cpp
  ${TSC_ROOT}/native/src/geo.cpp
  ${TSC_ROOT}/native/src/handle.cpp
  ${TSC_ROOT}/native/src/map.cpp
  ${TSC_ROOT}/native/src/queue_signal.cpp
  ${TSC_ROOT}/native/src/sensor.cpp
  ${TSC_ROOT}/native/src/sensor_image.cpp
  ${TSC_ROOT}/native/src/sensor_source.cpp
  ${TSC_ROOT}/native/src/snapshot.cpp
  ${TSC_ROOT}/native/src/traffic_manager.cpp
  ${TSC_ROOT}/native/src/vehicle.cpp
  ${TSC_ROOT}/native/src/walker.cpp
  ${TSC_ROOT}/native/src/world.cpp
  ${TSC_ROOT}/native/src/world_queries.cpp
  ${TSC_ROOT}/native/src/light_manager.cpp
  ${TSC_ROOT}/native/src/shared_types.cpp
  ${TSC_ROOT}/native/src/generated/bindings.cpp)
target_include_directories(tsc_ffi PUBLIC "${TSC_ROOT}/native/include" PRIVATE "${TSC_ROOT}/native/src")
target_link_libraries(tsc_ffi PUBLIC tsc_libcarla)
target_compile_definitions(tsc_ffi PRIVATE
  TSC_BUILD_COMMIT="pyodide" TSC_CARLA_GIT_REF="${TSC_CARLA_REF}" TSC_CARLA_GIT_COMMIT="${TSC_CARLA_REF}")

# --- The extension module ----------------------------------------------------
set(TSC_EXT_SUFFIX ".cpython-314-wasm32-emscripten.so" CACHE STRING "Extension module suffix")
add_executable(tsc_ext "${CMAKE_CURRENT_SOURCE_DIR}/ext/_native.c")
set_target_properties(tsc_ext PROPERTIES OUTPUT_NAME "_native" SUFFIX "${TSC_EXT_SUFFIX}")
target_include_directories(tsc_ext PRIVATE "${TSC_PYTHON_INCLUDE}" "${TSC_ROOT}/native/include")
target_link_libraries(tsc_ext PRIVATE -Wl,--whole-archive tsc_ffi -Wl,--no-whole-archive tsc_libcarla tsc_rpclib tsc_recast "${TSC_MINI_CARLA_CAPI}")
target_link_options(tsc_ext PRIVATE ${TSC_WASM_FLAGS} -sSIDE_MODULE=1)
