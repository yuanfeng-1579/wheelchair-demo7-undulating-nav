#!/usr/bin/env bash
# Execute in a clean environment: never source any original workspace.
set -eo pipefail
LIDAR3D_WS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
LIDAR3D_RUNTIME_HOME="$LIDAR3D_WS/.runtime_home"
mkdir -p "$LIDAR3D_RUNTIME_HOME" "$LIDAR3D_WS/log/ros" "$LIDAR3D_WS/log/gazebo" "$LIDAR3D_WS/.cache" "$LIDAR3D_WS/tmp"
cd "$LIDAR3D_WS"
exec /usr/bin/env -i HOME="$LIDAR3D_RUNTIME_HOME" USER="${USER:-ros}" LOGNAME="${LOGNAME:-ros}"   PATH=/usr/bin:/bin:/usr/sbin:/sbin LANG=C.UTF-8   DISPLAY="${DISPLAY:-}" XAUTHORITY="${XAUTHORITY:-}"   XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-}" DBUS_SESSION_BUS_ADDRESS="${DBUS_SESSION_BUS_ADDRESS:-}"   XDG_CACHE_HOME="$LIDAR3D_WS/.cache" XDG_CONFIG_HOME="$LIDAR3D_WS/.cache/config" TMPDIR="$LIDAR3D_WS/tmp"   PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1   ROS_DOMAIN_ID="${LIDAR3D_ROS_DOMAIN_ID:-63}" ROS_LOCALHOST_ONLY=1 ROS2CLI_NO_DAEMON=1   RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI="file://$LIDAR3D_WS/config/cyclonedds_lidar.xml"   ROS_LOG_DIR="$LIDAR3D_WS/log/ros"   GAZEBO_MASTER_URI="${LIDAR3D_GAZEBO_MASTER_URI:-http://127.0.0.1:22631}"   GAZEBO_MODEL_DATABASE_URI='' GAZEBO_LOG_PATH="$LIDAR3D_WS/log/gazebo"   LIBGL_ALWAYS_SOFTWARE=1 LIDAR3D_WS="$LIDAR3D_WS"   /bin/bash --noprofile --norc -c '
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    if [[ -r /usr/share/gazebo/setup.sh ]]; then source /usr/share/gazebo/setup.sh; fi
    export GAZEBO_MODEL_DATABASE_URI=""
    export GAZEBO_IP=127.0.0.1
    if [[ -r "$LIDAR3D_WS/install/local_setup.bash" ]]; then source "$LIDAR3D_WS/install/local_setup.bash"; fi
    exec "$@"
  ' lidar3d-clean "$@"
