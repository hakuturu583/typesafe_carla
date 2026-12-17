#!/usr/bin/env bash
# Builds typesafe_carla for Pyodide: LibCarla's client + the C ABI shim +
# mini-carla in-process, one wasm32-emscripten extension module, packed
# into a wheel. Everything it fetches is what the native build fetches:
# CARLA at the resolved ref with cmake/carla-patches (plus the wasm32
# patches in pyodide/carla-patches), and LibCarla's dependencies at the
# versions CARLA's CMake/Options.cmake names.
#
#   pyodide/build.sh [--carla-ref REF] [--carla-commit SHA] [--work DIR] [--out DIR]
#
# --carla-ref names the CARLA ref the library is built as (its LibCarla API,
# and the layout its in-process mini-carla starts its world with; default
# $PYODIDE_CARLA_REF);
# the sources are that ref's commit now, or --carla-commit's (a release passes
# the commit it resolved, so the wheel's sources do not move with the ref).
#
# Needs: git, curl, cmake, ninja, python3, an emsdk at $EMSDK with
# $EMSCRIPTEN_VERSION active, and rustup ($RUST_TOOLCHAIN with the
# wasm32-unknown-emscripten target). Versions: pyodide/versions.env.
set -euo pipefail

here=$(cd "$(dirname "$0")" && pwd)
root=$(cd "$here/.." && pwd)
# shellcheck source=versions.env
source "$here/versions.env"

carla_ref=$PYODIDE_CARLA_REF
carla_commit=
work=${TSC_PYODIDE_WORK:-$root/build-pyodide-work}
out=$root/dist-pyodide
while [[ $# -gt 0 ]]; do
  case $1 in
    --carla-ref) carla_ref=$2; shift 2 ;;
    --carla-commit) carla_commit=$2; shift 2 ;;
    --work) work=$2; shift 2 ;;
    --out) out=$2; shift 2 ;;
    *) echo "unknown argument $1" >&2; exit 2 ;;
  esac
done
mkdir -p "$work"
work=$(cd "$work" && pwd)

: "${EMSDK:?activate emsdk $EMSCRIPTEN_VERSION first (source emsdk_env.sh)}"
have=$(emcc --version | head -1 | sed -E 's/.* ([0-9]+\.[0-9]+\.[0-9]+) .*/\1/')
if [[ "$have" != "$EMSCRIPTEN_VERSION" ]]; then
  echo "emcc $have, Pyodide $PYODIDE_VERSION needs $EMSCRIPTEN_VERSION" >&2
  exit 1
fi

# --- CARLA (LibCarla sources only) at the resolved commit ---------------------
sha=$("$root/tools/resolve_carla_ref.sh" "${carla_commit:-$carla_ref}")
carla=$work/carla-$sha
if [[ ! -d $carla/LibCarla ]]; then
  rm -rf "$carla"
  git init -q "$carla"
  git -C "$carla" remote add origin https://github.com/carla-simulator/carla.git
  git -C "$carla" sparse-checkout set --no-cone /LibCarla/ /CMake/ '/*.txt'
  git -C "$carla" fetch -q --depth 1 --filter=blob:none origin "$sha"
  git -C "$carla" checkout -q FETCH_HEAD
  for p in "$root"/cmake/carla-patches/*.patch "$here"/carla-patches/*.patch; do
    if git -C "$carla" apply --check "$p" 2>/dev/null; then
      git -C "$carla" apply "$p"
    elif git -C "$carla" apply -R --check "$p" 2>/dev/null; then
      echo "already in CARLA $carla_ref: $(basename "$p")"
    else
      echo "does not apply to CARLA $carla_ref: $p" >&2
      exit 1
    fi
  done
fi

# --- LibCarla's dependencies, at CARLA's versions ------------------------------
opt() {  # the default of a carla_string_option in CMake/Options.cmake
  awk -v n="$1" '$1==n {getline; getline; gsub(/[ \t]/, ""); print; exit}' "$carla/CMake/Options.cmake"
}
boost_version=$(opt CARLA_BOOST_VERSION)
rpclib_tag=$(opt CARLA_RPCLIB_TAG)
recast_tag=$(opt CARLA_RECAST_TAG)
deps=$work/deps
mkdir -p "$deps"
boost=$deps/boost-$boost_version
if [[ ! -d $boost ]]; then
  curl -fsSL "https://github.com/boostorg/boost/releases/download/boost-$boost_version/boost-$boost_version-cmake.tar.xz" \
    | tar -xJ -C "$deps"
fi
fetch_branch() {  # name, repository, ref
  if [[ ! -d $deps/$1 ]]; then
    git clone -q --depth 1 -b "$3" "$2" "$deps/$1"
  fi
  echo "$1 $(git -C "$deps/$1" rev-parse HEAD)"
}
fetch_branch rpclib https://github.com/carla-simulator/rpclib.git "$rpclib_tag"
fetch_branch recastnavigation https://github.com/carla-simulator/recastnavigation.git "$recast_tag"

# pugixml: vendored in LibCarla up to CARLA 1.0; ue58-dev fetches it (the
# release archive and SHA-256 its CMake/Dependencies.cmake names).
pugixml_args=()
if [[ ! -f $carla/LibCarla/source/third-party/pugixml/pugixml.hpp ]]; then
  pugi_url=$(grep -o 'https://github.com/zeux/pugixml/archive/refs/tags/v[0-9.]*\.tar\.gz' "$carla/CMake/Dependencies.cmake" | head -1)
  pugi_sha=$(awk '/==== PUGIXML ====/{p=1} p && /URL_HASH SHA256=/{sub(/.*SHA256=/, ""); print; exit}' "$carla/CMake/Dependencies.cmake")
  pugi_tag=${pugi_url##*/}; pugi_tag=${pugi_tag%.tar.gz}
  pugixml=$deps/pugixml-${pugi_tag#v}
  if [[ ! -f $pugixml/src/pugixml.hpp ]]; then
    if curl -fsSL -o "$deps/pugixml.tar.gz" "$pugi_url"; then
      echo "$pugi_sha  $deps/pugixml.tar.gz" | sha256sum -c - >/dev/null
      tar -xzf "$deps/pugixml.tar.gz" -C "$deps"
      rm "$deps/pugixml.tar.gz"
    else
      # Where archive downloads are blocked (cmake's PREFER_CLONE): the tag.
      git clone -q --depth 1 -b "$pugi_tag" https://github.com/zeux/pugixml.git "$pugixml"
    fi
  fi
  echo "pugixml $pugi_tag"
  pugixml_args=(-DTSC_PUGIXML_DIR="$pugixml")
fi

# --- mini-carla in-process (Rust, wasm32-unknown-emscripten, PIC) -------------
rs_target=$work/target-rs
# MINI_CARLA_INPROC_REF: the ref a server started without one lays out its
# world for (the one the client below speaks).
CARGO_TARGET_DIR=$rs_target RUSTFLAGS="-C relocation-model=pic -C panic=abort" \
  MINI_CARLA_INPROC_REF=$carla_ref \
  cargo "+$RUST_TOOLCHAIN" build --manifest-path "$root/simulator/Cargo.toml" \
  -p mini-carla-capi --target wasm32-unknown-emscripten --release
capi=$rs_target/wasm32-unknown-emscripten/release/libmini_carla_capi.a

# --- CPython headers of Pyodide's Python ---------------------------------------
pyinc=$work/python-include
if [[ ! -f $pyinc/Python.h ]]; then
  xb=$work/xbuildenv.tar.bz2
  curl -fsSL -o "$xb" "https://github.com/pyodide/pyodide/releases/download/$PYODIDE_VERSION/xbuildenv-$PYODIDE_VERSION.tar.bz2"
  mkdir -p "$work/xbuildenv"
  tar -xjf "$xb" -C "$work/xbuildenv"
  src=$(find "$work/xbuildenv" -path "*/include/python$PYODIDE_PYTHON/Python.h" | head -1)
  mkdir -p "$pyinc"
  cp -r "$(dirname "$src")"/. "$pyinc"/
fi

# --- LibCarla + shim + transport + extension -----------------------------------
build=$work/build-$carla_ref
emcmake cmake -G Ninja -S "$here" -B "$build" -DCMAKE_BUILD_TYPE=Release \
  -DTSC_CARLA_DIR="$carla" -DTSC_CARLA_REF="$carla_ref" -DTSC_BOOST_DIR="$boost" \
  -DTSC_RPCLIB_DIR="$deps/rpclib" -DTSC_RECAST_DIR="$deps/recastnavigation" \
  -DTSC_MINI_CARLA_CAPI="$capi" -DTSC_PYTHON_INCLUDE="$pyinc" "${pugixml_args[@]}" \
  -DTSC_EXT_SUFFIX=".cpython-${PYODIDE_PYTHON/./}-wasm32-emscripten.so"
cmake --build "$build"
python3 "$here/build_wheel.py" "$build" "$out"
