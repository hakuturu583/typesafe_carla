#!/usr/bin/env bash
# Design section 44 success criteria, checked in a clean container:
#
#   uv sync && uv run ty check main.py && uv run python main.py
#
# with no system CARLA Python package and no LibCarla installation. The
# container gets only uv and a directory of wheels (typesafe-carla) standing in
# for PyPI (typing_extensions and ty come from PyPI). The static rejection
# reuses tests/typecheck/fail/control_with_transform.py.
#
# usage: tests/distribution/clean_env.sh WHEEL_DIR [CARLA_PORT] [IMAGE]
# The CARLA server must listen on localhost:CARLA_PORT (host network).
set -euo pipefail
wheels=$(realpath "${1:?usage: clean_env.sh WHEEL_DIR [CARLA_PORT] [IMAGE]}")
port=${2:-2000}
image=${3:-ubuntu:24.04}
tests=$(cd "$(dirname "$0")/.." && pwd)
version=$(sed -n 's/^__version__ = "\(.*\)"/\1/p' "$tests/../python/typesafe_carla/__init__.py")
: "${version:?could not read __version__}"
uv_bin=$(command -v uv)

docker run --rm --net=host \
  -v "$wheels":/wheels:ro -v "$tests":/src:ro -v "$uv_bin":/usr/local/bin/uv:ro \
  -e TSC_CARLA_PORT="$port" -e TSC_VERSION="$version" "$image" bash -euo pipefail -c '
    export DEBIAN_FRONTEND=noninteractive
    apt-get update -qq >/dev/null && apt-get install -y -qq ca-certificates >/dev/null

    mkdir /app && cd /app
    cp /src/distribution/main.py .
    cp /src/typecheck/fail/control_with_transform.py bad.py
    cat > pyproject.toml <<TOML
[project]
name = "my-carla-project"
version = "0.1.0"
requires-python = ">=3.10"
dependencies = ["typesafe-carla==${TSC_VERSION}"]

[dependency-groups]
dev = ["ty==1.3.0"]

# typesafe-carla only from the wheels under test, never a published release.
[[tool.uv.index]]
name = "wheels"
url = "/wheels"
format = "flat"
explicit = true

[tool.uv.sources]
typesafe-carla = { index = "wheels" }

[tool.ty.rules]
deprecated = "error"
TOML
    echo "== uv sync"
    uv sync 2>&1 | tail -3
    if uv run python -c "import carla" 2>/dev/null; then echo "a CARLA Python package is installed"; exit 1; fi
    echo "no CARLA Python package"
    uv run python -c "from typesafe_carla import paths; print(paths.native_info())"

    echo "== static rejection"
    if uv run ty check bad.py >err.txt 2>&1; then
      echo "bad.py type-checked but must not"; exit 1
    fi
    grep -F "invalid-argument-type" err.txt | head -1

    echo "== ty check main.py && python main.py"
    uv run ty check main.py
    uv run python main.py
  '
