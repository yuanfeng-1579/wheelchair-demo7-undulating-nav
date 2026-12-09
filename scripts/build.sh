#!/usr/bin/env bash
set -eo pipefail
LIDAR3D_BUILD_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
exec "$LIDAR3D_BUILD_WS/scripts/env.sh" colcon build --base-paths src   --build-base build --install-base install --executor sequential   --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DPython3_EXECUTABLE=/usr/bin/python3 "$@"
