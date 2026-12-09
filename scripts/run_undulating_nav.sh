#!/usr/bin/env bash
set -euo pipefail
workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
export LIDAR3D_ROS_DOMAIN_ID="${LIDAR3D_ROS_DOMAIN_ID:-85}"
export LIDAR3D_GAZEBO_MASTER_URI="${LIDAR3D_GAZEBO_MASTER_URI:-http://127.0.0.1:22653}"
case "$LIDAR3D_ROS_DOMAIN_ID,$LIDAR3D_GAZEBO_MASTER_URI" in
    85,http://127.0.0.1:22653|87,http://127.0.0.1:22655) ;;
    *) echo 'Use the isolated navigation domain and port pair.' >&2; exit 64 ;;
esac
command=("$workspace/scripts/env.sh" ros2 launch lidar3d_bringup undulating_nav.launch.py "$@")
for arg in "$@"; do
    case "$arg" in -s|--show-args|-h|--help) exec "${command[@]}" ;; esac
done
mkdir -p "$workspace/tmp"
exec 9>>"$workspace/tmp/undulating_sim.lock"
if ! flock -n 9; then
    echo '此工作空间已有一个受保护的起伏道路实例。' >&2
    exit 75
fi
available_kib=$(awk '$1=="MemAvailable:" {print $2; exit}' /proc/meminfo)
available_mib=$((available_kib / 1024))
reserve_mib=2048
min_budget_mib=5632
max_budget_mib=7168
budget_mib=$((available_mib - reserve_mib))
if (( budget_mib < min_budget_mib )); then
    min_required_kib=$(((min_budget_mib + reserve_mib) * 1024))
    printf '起伏道路未启动：当前可用 %s KiB，需要至少 %s KiB。\n' "$available_kib" "$min_required_kib" >&2
    exit 69
fi
if (( budget_mib > max_budget_mib )); then budget_mib=$max_budget_mib; fi
high_mib=$((budget_mib - 256))
scope="lidar3d-undulating-nav-$$"
printf 'UNDULATING_NAV_SCOPE %s.scope %s MiB (high %s MiB)\n' "$scope" "$budget_mib" "$high_mib"
systemd-run --user --scope --quiet --collect --unit="$scope" -p MemoryAccounting=yes \
    -p "MemoryHigh=${high_mib}M" -p "MemoryMax=${budget_mib}M" -p MemorySwapMax=0 \
    -p TimeoutStopSec=12s -p KillSignal=SIGINT "${command[@]}" 9>&- &
runner=$!
stop_scope() {
    trap '' INT TERM HUP
    systemctl --user stop "$scope.scope" >/dev/null 2>&1 || kill -TERM "$runner" 2>/dev/null || true
    wait "$runner" || true
    exit "$1"
}
trap 'stop_scope 130' INT
trap 'stop_scope 143' TERM HUP
status=0
wait "$runner" || status=$?
systemctl --user stop "$scope.scope" >/dev/null 2>&1 || true
exit "$status"
